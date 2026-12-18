import os
import time
from pymodbus.client import ModbusTcpClient
from ac802_common import (
    Ac802IO, ADDR_NMODEREQ, ADDR_POSSET, ADDR_STEP, ADDR_BENABLE,
    MODE_CSP, report, overshoot_of,
)

client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"),
                         port=int(os.getenv("PLC_PORT", "502")))
io = Ac802IO(client)

# 参数：固定步长 / 单次位移 / 到位窗口 / 采样上限（diStep 全程恒为 STEP=100）
STEP, DELTA = 100, 3600000
WIN, MAX_N = 5000, 2000

if client.connect():
    ok, verdict = True, "OK"
    try:
        reset=io.reset(True)
        time.sleep(1)
        reset=io.resetoff(False)
        time.sleep(1)
        ok &= report(io.write_mode(MODE_CSP), "nModeReq=8")
        ok &= report(io.write_dint(ADDR_STEP, STEP), f"diStep={STEP}")
        start = io.read_act_pos()
        target = start + DELTA
        time.sleep(1)
        ok &= report(io.write_dint(ADDR_POSSET, target), f"diPosSet={target}")
        time.sleep(1)
        ok &= report(io.enable(True), "bEnable=1")
        print("回读:", io.read_coil_u16(ADDR_NMODEREQ), io.read_coil_u32(ADDR_STEP), io.read_coil(ADDR_BENABLE))
        time.sleep(1)  # 建环

        print(f"起始 {start} → 目标 {target}")

        stable, samples = 0, []
        for _ in range(MAX_N):
            pos = io.read_act_pos()
            samples.append(pos)
            # diStep 全程保持 100 不变，仅按位置判断到位
            stable = stable + 1 if abs(target - pos) <= WIN else 0
            if stable >= 3:
                break
            time.sleep(0.05)

        arrived = stable >= 3
        over = overshoot_of(samples, samples[0], target)
        print(f"{'到位' if arrived else '未到位'}：实际={samples[-1]}，偏差={abs(target - samples[-1])}，过冲={over}")
        if not (ok and arrived):
            verdict = "NG"
        print(f"脚本运行 {verdict}")
    finally:
        report(io.enable(False), "断使能")
        client.close()
else:
    print("连接失败：检查 PLC 电源/IP/网线/ModbusTCP 从站")
