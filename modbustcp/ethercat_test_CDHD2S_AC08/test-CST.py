"""CST（周期同步转矩）模式运行测试脚本（无函数定义，顺序执行版）。

流程：nModeReq=10 -> 零矩建环 -> 上使能 -> 正/反向各测一次 6077h 实际转矩
      -> 判定 -> 卸矩并断开使能。
底层 Modbus 读写统一通过 ac802_common.Ac802IO 完成；连接由本脚本管理。
"""
import os
import time

from pymodbus.client import ModbusTcpClient
from ac802_common import (
    Ac802IO,
    ADDR_NMODEREQ, ADDR_TORSET, ADDR_BENABLE,
    MODE_CST, report,
)

TARGET_TOR     = 60             # 目标实际转矩（带符号；正 +，负 -）；单位/标定按驱动器手册改
TOLERANCE_ABS  = 10             # 固定余量
TOLERANCE_PCT  = 0.15           # 相对余量，与固定余量取较大者
WARMUP         = 1.0            # 每次给定后等待转矩稳定的时间（秒）
DURATION       = 60             # 每次测矩持续时间（秒）
INTERVAL       = 0.1            # 采样间隔（秒）
TOLERANCE      = max(TOLERANCE_ABS, abs(TARGET_TOR) * TOLERANCE_PCT)
DIRECTIONS = ((1, "正向"), (-1, "反向"))   # (符号, 标签)；用循环消除正反重复代码

# 建立连接（Ac802IO 只封装读写，连接生命周期仍由本脚本管理）
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"),
                         port=int(os.getenv("PLC_PORT", "502")))
io = Ac802IO(client)

if client.connect():
    verdict = "NG"
    ok_write = True
    try:
        # 1、写入CST参数：nModeReq=10（CST模式）
        result = io.write_mode(MODE_CST)
        ok_write &= report(result, "nModeReq=10（CST模式）")

        # 2、使能前先把 6071h 转矩给定清 0，零矩建环
        result = io.write_int(ADDR_TORSET, 0)
        ok_write &= report(result, "使能前 diTorSet=0（零矩建环）")

        # 3、写入CST参数：bEnable=1，上使能
        result = io.enable(True)
        ok_write &= report(result, "bEnable=1（上使能）")

        # 回读确认
        print("回读 nModeReq =", io.read_coil_u16(ADDR_NMODEREQ))
        print("回读 bEnable  =", io.read_coil(ADDR_BENABLE))

        # 4、正/反向测矩：给 ±TARGET_TOR，持续采样 6077h 实际转矩判达标
        results = {}
        for sign, label in DIRECTIONS:
            target = sign * TARGET_TOR

            result = io.write_int(ADDR_TORSET, target)
            ok_write &= report(result, f"写 diTorSet={target:+d}（{label}）")
            print(f"  回读 diTorSet = {io.read_tor_set()}（应为 {target}）")

            time.sleep(WARMUP)
            print(f"\n[{label}] 开始测矩，持续 {DURATION:g} 秒，允许偏差 ±{TOLERANCE:g} ...")
            t0 = time.monotonic()
            samples = []
            errors = 0
            next_report = 0.0
            while time.monotonic() - t0 < DURATION:
                try:
                    samples.append(io.read_act_tor())
                except Exception as exc:
                    errors += 1
                    print(f"  读取异常: {exc}")
                elapsed = time.monotonic() - t0
                if elapsed >= next_report:            # 每秒打印一次，避免刷屏
                    last = samples[-1] if samples else "N/A"
                    print(f"  [{label}] [{elapsed:5.1f}s] 实际转矩 = {last}")
                    next_report = elapsed + 1.0
                time.sleep(INTERVAL)

            if not samples or errors:
                ok = False
                max_dev = None
            else:
                max_dev = max(abs(v - target) for v in samples)
                ok = max_dev <= TOLERANCE
            results[label] = (ok, samples, errors, max_dev)

            if ok:
                print(f"[{label}] 达标：实际转矩均在 {target:+d}±{TOLERANCE:g}，"
                      f"最大偏差 {max_dev:g}")
            else:
                print(f"[{label}] 未达标：最大偏差 {max_dev}，异常 {errors} 次，"
                      f"采样 {len(samples)} 次")

        # 5、综合判定
        fwd_ok, fwd_samples, fwd_err, fwd_dev = results["正向"]
        rev_ok, rev_samples, rev_err, rev_dev = results["反向"]
        if not ok_write:
            print("脚本运行 NG：参数写入失败")
        elif not fwd_ok:
            print(f"脚本运行 NG：正向转矩未达标（目标 +{TARGET_TOR}）")
        elif not rev_ok:
            print(f"脚本运行 NG：反向转矩未达标（目标 -{TARGET_TOR}）")
        else:
            verdict = "OK"
            print(f"脚本运行 OK：CST 正反双向转矩均达标 —— "
                  f"正向 +{TARGET_TOR}（最大偏差 {fwd_dev:g}），"
                  f"反向 -{TARGET_TOR}（最大偏差 {rev_dev:g}），"
                  f"均在 ±{TOLERANCE:g} 范围内")
    finally:
        # 卸矩：先把转矩给定清 0，再断开使能（NG 时同样断开确保安全）
        result = io.write_int(ADDR_TORSET, 0)
        report(result, "卸矩：diTorSet=0")
        result = io.enable(False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            print("回读 bEnable =", io.read_coil(ADDR_BENABLE), "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
