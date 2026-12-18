import os
import time

from pymodbus.client import ModbusTcpClient

# 公共 Modbus 读写库：地址映射、线圈/寄存器读写、数据转换、结果上报
from ac802_common import (
    Ac802IO,
    ADDR_NMODEREQ, ADDR_VELSET, ADDR_BENABLE, ADDR_PROFDEC, ADDR_PROFACC, ADDR_ACTVEL,
    MODE_PV, report,
)

# 建立连接（Ac802IO 只封装读写，连接生命周期仍由本脚本管理）
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))
io = Ac802IO(client)

# 写入参数（PV 轮廓速度模式，仿照 test-CSV.py 逻辑）
# 1、切换模式令 nModeReq=3（PV）；
# 2、给定 diVelSet 速度值；
# 3、使能令 bEnable=1；
# 4、正反双向测速：先给 +TARGET_VEL，再给 -TARGET_VEL，
#    分别读 606Bh 实际速度判断反馈是否达到目标（带余量）；
# 地址常量、模式值、转换函数均已从 ac802_common 导入（见文件头部）
# ---- PV 运行参数（按现场电子齿轮比 / 额定转速调整）----
TARGET_VEL     = 360000        # 目标实际速度（带符号；正转 +，反转 -）；360000≈60rpm
TOLERANCE_ABS  = 36000         # 固定余量（±3600，约 1%）
TOLERANCE_PCT  = 0.1          # 相对余量（±1%），与固定余量取较大者
WARMUP         = 2.0           # 每次给定后等待电机加速到稳态的时间（秒）
DURATION       = 10.0          # 每次测速持续时间（秒）
INTERVAL       = 0.5           # 采样间隔（秒）
TOLERANCE      = max(TOLERANCE_ABS, abs(TARGET_VEL) * TOLERANCE_PCT)
# PV 轮廓加减速参数（UDINT，按驱动器手册与现场工艺调整；影响速度升降斜坡）
PROFILE_ACC    = 360000        # 6083h 轮廓加速度（脉冲/秒²），写入 %QD2（线圈64）
PROFILE_DEC    = 360000        # 6084h 轮廓减速度（脉冲/秒²），写入 %QD1（线圈32）


def measure_speed(target, label):
    """给定速度后持续采样，判断实际速度是否稳定在 target±TOLERANCE。

    返回：(是否达标, 采样值列表, 异常次数, 最大偏差)
    """
    time.sleep(WARMUP)
    print(f"\n[{label}] 开始测速，持续 {DURATION:.0f} 秒，允许偏差 ±{TOLERANCE:.0f} ...")
    t0 = time.monotonic()
    samples = []
    errors = 0
    next_report = 0.0
    while True:
        elapsed = time.monotonic() - t0
        if elapsed >= DURATION:
            break
        try:
            samples.append(io.read_act_vel())
        except Exception as exc:
            errors += 1
            print(f"  读取异常: {exc}")
        if elapsed >= next_report:
            last = samples[-1] if samples else "N/A"
            print(f"  [{label}] [{elapsed:5.1f}s] 实际速度 = {last}")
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
        # 1、写入PV参数：nModeReq=3（PV模式）
        result = io.write_mode(MODE_PV)
        ok_write &= report(result, "nModeReq=3（PV模式）")

        # 2、写入PV轮廓加减速参数（6083/6084，均 UDINT 32 位）
        result = io.write_dint(ADDR_PROFDEC, PROFILE_DEC)
        ok_write &= report(result, f"diProfDec={PROFILE_DEC}（6084h 轮廓减速度，%QD1）")
        result = io.write_dint(ADDR_PROFACC, PROFILE_ACC)
        ok_write &= report(result, f"diProfAcc={PROFILE_ACC}（6083h 轮廓加速度，%QD2）")

        # 3、使能前先把 60FFh 速度给定清 0，零速建环
        result = io.write_dint(ADDR_VELSET, 0)
        ok_write &= report(result, "使能前 diVelSet=0（零速建环）")

        # 4、写入PV参数：bEnable=1，上使能
        result = io.enable(True)
        ok_write &= report(result, "bEnable=1（上使能）")

        # 回读确认
        print("回读 nModeReq  =", io.read_coil_u16(ADDR_NMODEREQ))
        print("回读 diProfDec =", io.read_coil_u32(ADDR_PROFDEC), "（6084h 轮廓减速度）")
        print("回读 diProfAcc =", io.read_coil_u32(ADDR_PROFACC), "（6083h 轮廓加速度）")
        print("回读 bEnable   =", io.read_coil(ADDR_BENABLE))

        # 5、正向测速：+TARGET_VEL
        result = io.write_dint(ADDR_VELSET, TARGET_VEL)
        ok_write &= report(result, f"写 diVelSet=+{TARGET_VEL}（正向）")
        print(f"  回读 diVelSet = {io.read_vel_set()}（应为 {TARGET_VEL}）")
        ok_fwd, fwd_samples, fwd_err, fwd_dev = measure_speed(TARGET_VEL, "正向")
        if ok_fwd:
            print(f"[正向] 达标：实际速度均在 +{TARGET_VEL}±{TOLERANCE:.0f}，"
                  f"最大偏差 {fwd_dev:.0f}")
        else:
            print(f"[正向] 未达标：最大偏差 {fwd_dev}，异常 {fwd_err} 次，"
                  f"采样 {len(fwd_samples)} 次")

        # 6、反向测速：-TARGET_VEL
        result = io.write_dint(ADDR_VELSET, -TARGET_VEL)
        ok_write &= report(result, f"写 diVelSet=-{TARGET_VEL}（反向）")
        print(f"  回读 diVelSet = {io.read_vel_set()}（应为 {-TARGET_VEL}）")
        ok_rev, rev_samples, rev_err, rev_dev = measure_speed(-TARGET_VEL, "反向")
        if ok_rev:
            print(f"[反向] 达标：实际速度均在 -{TARGET_VEL}±{TOLERANCE:.0f}，"
                  f"最大偏差 {rev_dev:.0f}")
        else:
            print(f"[反向] 未达标：最大偏差 {rev_dev}，异常 {rev_err} 次，"
                  f"采样 {len(rev_samples)} 次")

        # 7、综合判定
        if not ok_write:
            print("脚本运行 NG：参数写入失败")
        elif not ok_fwd:
            print(f"脚本运行 NG：正向速度未达标（目标 +{TARGET_VEL}）")
        elif not ok_rev:
            print(f"脚本运行 NG：反向速度未达标（目标 -{TARGET_VEL}）")
        else:
            verdict = "OK"
            print(f"脚本运行 OK：PV 正反双向速度均达标 —— "
                  f"正向 +{TARGET_VEL}（最大偏差 {fwd_dev:.0f}），"
                  f"反向 -{TARGET_VEL}（最大偏差 {rev_dev:.0f}），"
                  f"均在 ±{TOLERANCE:.0f} 范围内")
    finally:
        # 停机：先把速度给定清 0，再断开使能
        io.write_dint(ADDR_VELSET, 0)
        result = io.enable(False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            print("回读 bEnable =", io.read_coil(ADDR_BENABLE), "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
