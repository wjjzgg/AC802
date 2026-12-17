import os
import time

from pymodbus.client import ModbusTcpClient

# 建立连接
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))

# 写入参数（PV 轮廓速度模式，仿照 test-CSV.py 逻辑）
# 1、切换模式令 nModeReq=3（PV）；
# 2、给定 diVelSet 速度值；
# 3、使能令 bEnable=1；
# 4、正反双向测速：先给 +TARGET_VEL，再给 -TARGET_VEL，
#    分别读 606Bh 实际速度判断反馈是否达到目标（带余量）；
'''
    bMode       AT %QB20 : SINT;   // Modes of Oper.  6060h  %QB20 SINT【地址已按新PDO更新】
    diTarPos    AT %QD6  : DINT;   // Target Position 607Ah  %QD6 DINT (PP/CSP)【地址已按新PDO更新】
    diTarVel    AT %QD4  : DINT;   // Target Velocity 60FFh  %QD4 DINT (PV/CSV)【地址已按新PDO更新】
    diTarTor    AT %QW6  : INT;    // Target Torque   6071h  %QW6 INT  (PT/CST)【地址已按新PDO更新】
    //---- PP 轮廓参数：新增 6081/6083/6084（UDINT，地址严格按新 PDO 截图）----
    diProfVel   AT %QD0  : UDINT := 1000;   // 6081h Profile velocity    轮廓速度  【示例值·按实际改】
    diProfDec   AT %QD1  : UDINT := 10000;  // 6084h Profile deceleration 轮廓减速度【示例值·按实际改·注意在%QD1】
    diProfAcc   AT %QD2  : UDINT := 10000;  // 6083h Profile acceleration 轮廓加速度【示例值·按实际改·注意在%QD2】
    nHomMethPdo : INT;     // 6098h 回零方法    —— 【占位·必改】(HM)
	wSts        AT %IW3  : WORD;   // Statusword        6041h  %IW3 UINT(16b)
    diActPos    AT %ID2  : DINT;   // Position Act.Value 6064h %ID2 DINT
    diActVel    AT %ID0  : DINT;   // Velocity Act.Value 606Bh %ID0 DINT  ← PV 速度反馈
    diActTor    AT %IW2  : INT;    // Torque Act.Value   6077h %IW2 INT ← 16位
	bEnable     AT %QX40.0: BOOL;   // 总使能；NOT bEnable 要求 BOOL
    bReset      AT %QX40.1: BOOL;   // 故障复位脉冲
    nModeReq    AT %QD50: INT;    // 模式请求：1=PP 3=PV 4=PT 6=HM 8=CSP 9=CSV 10=CST
    diPosSet    AT %QD60: DINT;   // 位置设定（带符号）
    diVelSet    AT %QD70: DINT;   // 速度设定（带符号）—— PV 下为目标速度
    diTorSet    AT %QD80: INT;    // 转矩设定（带符号）
    nHomMeth    AT %QD90: INT;    // 回零方法（写 6098h，按驱动器手册取值）
    diInPosWin  : DINT;   // CSP 到位窗口
    diStep      AT %QD100: DINT;  // CSP 每周期距离(步长，幅值)
'''

# ---- Q 区地址换算（AM/AC 系列 Modbus 默认映射：Q 区 = 线圈区 FC01/05/15）----
# QX byte.bit -> 线圈地址 byte*8 + bit ; QDn -> 线圈起始地址 n*32（一个 QD 占 32 位）
ADDR_NMODEREQ = 50 * 32       # 1600 : nModeReq AT %QD50 (INT，占低 16 位)
ADDR_DIVELSET = 70 * 32       # 2240 : diVelSet AT %QD70 (DINT，占 32 位)
ADDR_BENABLE  = 40 * 8 + 0    # 320  : bEnable  AT %QX40.0 (BOOL)
# PV 轮廓加减速参数（UDINT，地址严格按新 PDO 截图；注意 QD1 是减速度、QD2 是加速度）
ADDR_PROFDEC  = 1 * 32        # 32 : diProfDec AT %QD1 (UDINT) == 6084h 轮廓减速度【注意不是加速度】
ADDR_PROFACC  = 2 * 32        # 64 : diProfAcc AT %QD2 (UDINT) == 6083h 轮廓加速度【注意不是减速度】
# I 区按位映射：%IDn -> n*32
ADDR_ACTVEL   = 0 * 32        # 0    : diActVel AT %ID0 (DINT, 32 位) == 606Bh 实际速度

# ---- PV 运行参数（按现场电子齿轮比 / 额定转速调整）----
MODE_PV        = 3             # PV 模式请求值（nModeReq）
TARGET_VEL     = 360000        # 目标实际速度（带符号；正转 +，反转 -）；360000≈60rpm
TOLERANCE_ABS  = 3600          # 固定余量（±3600，约 1%）
TOLERANCE_PCT  = 0.01          # 相对余量（±1%），与固定余量取较大者
WARMUP         = 2.0           # 每次给定后等待电机加速到稳态的时间（秒）
DURATION       = 10.0          # 每次测速持续时间（秒）
INTERVAL       = 0.5           # 采样间隔（秒）
TOLERANCE      = max(TOLERANCE_ABS, abs(TARGET_VEL) * TOLERANCE_PCT)
# PV 轮廓加减速参数（UDINT，按驱动器手册与现场工艺调整；影响速度升降斜坡）
PROFILE_ACC     = 360000      # 6083h 轮廓加速度（脉冲/秒²），写入 %QD2（线圈64）
PROFILE_DEC     = 360000     # 6084h 轮廓减速度（脉冲/秒²），写入 %QD1（线圈32）


def u32_to_coil_bits(value):
    """32 位整数 -> 32 个线圈位（bit0 在前，低字在前）。负数按 32 位补码展开。"""
    return [bool((value >> i) & 1) for i in range(32)]


def coil_bits_to_u32(bits):
    """线圈位列表 -> 32 位整数。"""
    return sum((1 << i) for i, b in enumerate(bits[:32]) if b)


def to_int32(value):
    """无符号 32 位 -> 有符号 DINT（负速度需要）。"""
    return value - 0x100000000 if value & 0x80000000 else value


def read_dint_from_di(address, wordorder='little'):
    """从离散输入读一个 32 位 DINT（汇川默认低字在前 CDAB）。

    用于读 606Bh 实际速度：diActVel AT %ID0 -> 离散输入起始位地址 0。
    """
    result = client.read_discrete_inputs(address, count=32)
    if result is None or result.isError():
        raise RuntimeError(f"离散输入读取失败: {result}")
    bits = list(result.bits[:32])
    low = sum(int(b) << i for i, b in enumerate(bits[:16]))
    high = sum(int(b) << i for i, b in enumerate(bits[16:]))
    value = low | (high << 16) if wordorder == 'little' else high | (low << 16)
    return to_int32(value)


def report(result, name):
    if result is None or result.isError():
        print(f"[失败] {name}: {result}")
        return False
    print(f"[成功] {name}")
    return True


def write_dint(address, value):
    """写一个 32 位 DINT 到 QD 线圈区（低字在前，bit0 在前）。"""
    return client.write_coils(address, u32_to_coil_bits(value))


def read_vel_set():
    """回读 diVelSet（带符号速度设定）。"""
    r = client.read_coils(ADDR_DIVELSET, count=32)
    return to_int32(coil_bits_to_u32(r.bits[:32]))


def read_act_vel():
    """读 606Bh 当前实际速度（diActVel AT %ID0，带符号 DINT）。"""
    return read_dint_from_di(ADDR_ACTVEL)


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
            samples.append(read_act_vel())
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
        result = client.write_coils(ADDR_NMODEREQ, u32_to_coil_bits(MODE_PV))
        ok_write &= report(result, "nModeReq=3（PV模式）")

        # 2、写入PV轮廓加减速参数（6083/6084，均 UDINT 32 位）
        #    diProfDec AT %QD1 -> 线圈 32 : 6084h 轮廓减速度【注意在 %QD1】
        #    diProfAcc AT %QD2 -> 线圈 64 : 6083h 轮廓加速度【注意在 %QD2】
        result = client.write_coils(ADDR_PROFDEC, u32_to_coil_bits(PROFILE_DEC))
        ok_write &= report(result, f"diProfDec={PROFILE_DEC}（6084h 轮廓减速度，%QD1）")
        result = client.write_coils(ADDR_PROFACC, u32_to_coil_bits(PROFILE_ACC))
        ok_write &= report(result, f"diProfAcc={PROFILE_ACC}（6083h 轮廓加速度，%QD2）")

        # 3、使能前先把 60FFh 速度给定清 0，零速建环
        result = write_dint(ADDR_DIVELSET, 0)
        ok_write &= report(result, "使能前 diVelSet=0（零速建环）")

        # 4、写入PV参数：bEnable=1，上使能
        result = client.write_coil(ADDR_BENABLE, True)
        ok_write &= report(result, "bEnable=1（上使能）")

        # 回读确认
        r = client.read_coils(ADDR_NMODEREQ, count=16)
        print("回读 nModeReq  =", coil_bits_to_u32(r.bits[:16]))
        r = client.read_coils(ADDR_PROFDEC, count=32)
        print("回读 diProfDec =", coil_bits_to_u32(r.bits[:32]), "（6084h 轮廓减速度）")
        r = client.read_coils(ADDR_PROFACC, count=32)
        print("回读 diProfAcc =", coil_bits_to_u32(r.bits[:32]), "（6083h 轮廓加速度）")
        r = client.read_coils(ADDR_BENABLE, count=1)
        print("回读 bEnable   =", r.bits[0])

        # 5、正向测速：+TARGET_VEL
        result = write_dint(ADDR_DIVELSET, TARGET_VEL)
        ok_write &= report(result, f"写 diVelSet=+{TARGET_VEL}（正向）")
        print(f"  回读 diVelSet = {read_vel_set()}（应为 {TARGET_VEL}）")
        ok_fwd, fwd_samples, fwd_err, fwd_dev = measure_speed(TARGET_VEL, "正向")
        if ok_fwd:
            print(f"[正向] 达标：实际速度均在 +{TARGET_VEL}±{TOLERANCE:.0f}，"
                  f"最大偏差 {fwd_dev:.0f}")
        else:
            print(f"[正向] 未达标：最大偏差 {fwd_dev}，异常 {fwd_err} 次，"
                  f"采样 {len(fwd_samples)} 次")

        # 6、反向测速：-TARGET_VEL
        result = write_dint(ADDR_DIVELSET, -TARGET_VEL)
        ok_write &= report(result, f"写 diVelSet=-{TARGET_VEL}（反向）")
        print(f"  回读 diVelSet = {read_vel_set()}（应为 {-TARGET_VEL}）")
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
        write_dint(ADDR_DIVELSET, 0)
        result = client.write_coil(ADDR_BENABLE, False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            r = client.read_coils(ADDR_BENABLE, count=1)
            print("回读 bEnable =", r.bits[0], "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
