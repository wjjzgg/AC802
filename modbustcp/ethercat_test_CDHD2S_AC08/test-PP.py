import os
import time
from pymodbus.client import ModbusTcpClient
from ac802_common import (
    Ac802IO, ADDR_NMODEREQ, ADDR_POSSET, ADDR_BENABLE,
    ADDR_PROFVEL, ADDR_PROFDEC, ADDR_PROFACC,
    MODE_PP, STS_TARGET_REACHED, report, overshoot_of,
)

client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))
io = Ac802IO(client)

# 参数：单次位移 / 到位窗口 / 稳定次数 / 采样间隔 / 建环延时 / 采样上限 / 轮廓速度·加速度·减速度
DELTA, WIN, STABLE_N = 3600000, 2000, 3
INTERVAL, WARMUP, MAX_N = 0.1, 1.0, 200
VEL, ACC, DEC = 360000, 360000, 360000

if client.connect():
    ok, verdict = True, "OK"
    try:
        ok &= report(io.write_mode(MODE_PP), "nModeReq=1(PP)")
        ok &= report(io.write_dint(ADDR_PROFVEL, VEL), f"6081h轮廓速度={VEL}")
        ok &= report(io.write_dint(ADDR_PROFACC, ACC), f"6083h加速度={ACC}")
        ok &= report(io.write_dint(ADDR_PROFDEC, DEC), f"6084h减速度={DEC}")
        start = io.read_act_pos()
        # 使能前零偏差建环：目标跟随实际位置，避免上使能瞬间飞车
        ok &= report(io.write_dint(ADDR_POSSET, start), f"使能前diPosSet=实际位置 {start}")

        print("回读:", io.read_coil_u16(ADDR_NMODEREQ), io.read_pos_set(), io.read_coil(ADDR_BENABLE))
        time.sleep(WARMUP)

        # 关键：使能后再写目标位置，触发 PP 定位
        # （使能前写会被 PLC 锁存为位置基准，使能后无新指令则电机不运行）
        target = start + DELTA
        ok &= report(io.write_dint(ADDR_POSSET, target), f"diPosSet={target}")
        time.sleep(1)
        print(f"  回读 diPosSet={io.read_pos_set()}(应为 {target})")
        ok &= report(io.enable(True), "bEnable=1")
        # 到位判据：位置进窗口 + 状态字 bit10=1，连续 3 次稳定
        stable, samples, sts = 0, [], 0
        for _ in range(MAX_N):
            pos = io.read_act_pos()
            samples.append(pos)
            sts = io.read_status_word()
            stable = stable + 1 if (abs(target - pos) <= WIN and (sts & STS_TARGET_REACHED)) else 0
            if stable >= STABLE_N:
                break
            time.sleep(INTERVAL)

        arrived = stable >= STABLE_N
        over = overshoot_of(samples, start, target)
        print(f"{'到位' if arrived else '未到位'}: 实际={samples[-1]} 偏差={abs(target - samples[-1])} 过冲={over} 状态字=0x{sts:04X}")
        if not (ok and arrived):
            verdict = "NG"
        print(f"脚本运行 {verdict}")
    finally:
        report(io.enable(False), "断使能")
        client.close()
else:
    print("连接失败：检查 PLC 电源/IP/网线/ModbusTCP 从站")
