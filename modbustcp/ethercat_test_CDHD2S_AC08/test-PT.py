import os
import time

from pymodbus.client import ModbusTcpClient

# 公共 Modbus 读写库：地址映射、线圈/寄存器读写、数据转换、结果上报
from ac802_common import (
    Ac802IO,
    ADDR_NMODEREQ, ADDR_TORSET, ADDR_BENABLE, ADDR_ACTTOR,
    MODE_PT, report,
)

# 建立连接（Ac802IO 只封装读写，连接生命周期仍由本脚本管理）
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))
io = Ac802IO(client)

# 写入参数（PT 轮廓转矩模式，仿照 test-CSV.py / test-PV.py 逻辑）
# 1、切换模式令 nModeReq=4（PT）；
# 2、给定 diTorSet 转矩值（带符号）；
# 3、使能令 bEnable=1；
# 4、正反双向测矩：先给 +TARGET_TOR，再给 -TARGET_TOR，
#    分别读 6077h 实际转矩判断反馈是否达到目标（带余量）；
# 地址常量、模式值、转换函数均已从 ac802_common 导入（见文件头部）

# ---- PT 运行参数（按驱动器额定转矩 / 标定调整）----
TARGET_TOR     = 70            # 目标实际转矩（带符号；正 +，负 -）；单位/标定按驱动器手册改
TOLERANCE_ABS  = 20            # 固定余量（±50）
TOLERANCE_PCT  = 0.15          # 相对余量（±5%），与固定余量取较大者
WARMUP         = 1.0           # 每次给定后等待转矩稳定的时间（秒）
DURATION       = 6.0           # 每次测矩持续时间（秒）
INTERVAL       = 0.5           # 采样间隔（秒）
TOLERANCE      = max(TOLERANCE_ABS, abs(TARGET_TOR) * TOLERANCE_PCT)


def measure_torque(target, label):
    """给定转矩后持续采样，判断实际转矩是否稳定在 target±TOLERANCE。

    返回：(是否达标, 采样值列表, 异常次数, 最大偏差)
    """
    time.sleep(WARMUP)
    print(f"\n[{label}] 开始测矩，持续 {DURATION:.0f} 秒，允许偏差 ±{TOLERANCE:.0f} ...")
    t0 = time.monotonic()
    samples = []
    errors = 0
    next_report = 0.0
    while True:
        elapsed = time.monotonic() - t0
        if elapsed >= DURATION:
            break
        try:
            samples.append(io.read_act_tor())
        except Exception as exc:
            errors += 1
            print(f"  读取异常: {exc}")
        if elapsed >= next_report:
            last = samples[-1] if samples else "N/A"
            print(f"  [{label}] [{elapsed:5.1f}s] 实际转矩 = {last}")
            next_report = elapsed + 1.0
        time.sleep(INTERVAL)
    if not samples or errors:
        return False, samples, errors, None
    max_dev = max(abs(v - target) for v in samples)
    return max_dev <= TOLERANCE, samples, errors, max_dev


if client.connect():
    verdict = "NG"
    ok_write = True
    try:
        # 1、写入PT参数：nModeReq=4（PT模式）
        result = io.write_mode(MODE_PT)
        ok_write &= report(result, "nModeReq=4（PT模式）")

        # 2、使能前先把 6071h 转矩给定清 0，零矩建环
        result = io.write_int(ADDR_TORSET, 0)
        ok_write &= report(result, "使能前 diTorSet=0（零矩建环）")

        # 3、写入PT参数：bEnable=1，上使能
        result = io.enable(True)
        ok_write &= report(result, "bEnable=1（上使能）")

        # 回读确认
        print("回读 nModeReq =", io.read_coil_u16(ADDR_NMODEREQ))
        print("回读 bEnable  =", io.read_coil(ADDR_BENABLE))

        # 4、正向测矩：+TARGET_TOR
        result = io.write_int(ADDR_TORSET, TARGET_TOR)
        ok_write &= report(result, f"写 diTorSet=+{TARGET_TOR}（正向）")
        print(f"  回读 diTorSet = {io.read_tor_set()}（应为 {TARGET_TOR}）")
        ok_fwd, fwd_samples, fwd_err, fwd_dev = measure_torque(TARGET_TOR, "正向")
        if ok_fwd:
            print(f"[正向] 达标：实际转矩均在 +{TARGET_TOR}±{TOLERANCE:.0f}，"
                  f"最大偏差 {fwd_dev:.0f}")
        else:
            print(f"[正向] 未达标：最大偏差 {fwd_dev}，异常 {fwd_err} 次，"
                  f"采样 {len(fwd_samples)} 次")

        # 5、反向测矩：-TARGET_TOR
        result = io.write_int(ADDR_TORSET, -TARGET_TOR)
        ok_write &= report(result, f"写 diTorSet=-{TARGET_TOR}（反向）")
        print(f"  回读 diTorSet = {io.read_tor_set()}（应为 {-TARGET_TOR}）")
        ok_rev, rev_samples, rev_err, rev_dev = measure_torque(-TARGET_TOR, "反向")
        if ok_rev:
            print(f"[反向] 达标：实际转矩均在 -{TARGET_TOR}±{TOLERANCE:.0f}，"
                  f"最大偏差 {rev_dev:.0f}")
        else:
            print(f"[反向] 未达标：最大偏差 {rev_dev}，异常 {rev_err} 次，"
                  f"采样 {len(rev_samples)} 次")

        # 6、综合判定
        if not ok_write:
            print("脚本运行 NG：参数写入失败")
        elif not ok_fwd:
            print(f"脚本运行 NG：正向转矩未达标（目标 +{TARGET_TOR}）")
        elif not ok_rev:
            print(f"脚本运行 NG：反向转矩未达标（目标 -{TARGET_TOR}）")
        else:
            verdict = "OK"
            print(f"脚本运行 OK：PT 正反双向转矩均达标 —— "
                  f"正向 +{TARGET_TOR}（最大偏差 {fwd_dev:.0f}），"
                  f"反向 -{TARGET_TOR}（最大偏差 {rev_dev:.0f}），"
                  f"均在 ±{TOLERANCE:.0f} 范围内")
    finally:
        # 卸矩：先把转矩给定清 0，再断开使能
        io.write_int(ADDR_TORSET, 0)
        result = io.enable(False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            print("回读 bEnable =", io.read_coil(ADDR_BENABLE), "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
