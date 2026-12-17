import os
import time

from pymodbus.client import ModbusTcpClient

# 建立连接
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))

# 写入参数（CST 周期同步转矩模式，仿照 test-CSV.py / PT.py 逻辑）
# 1、切换模式令 nModeReq=10（CST）；
# 2、给定 diTorSet 转矩值（带符号）；
# 3、使能令 bEnable=1；
# 4、正反双向测矩：先给 +TARGET_TOR，再给 -TARGET_TOR，
#    分别读 6077h 实际转矩判断反馈是否达到目标（带余量）；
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
    diActVel    AT %ID0  : DINT;   // Velocity Act.Value 606Bh %ID0 DINT
    diActTor    AT %IW2  : INT;    // Torque Act.Value   6077h %IW2 INT ← 16位  ← CST 转矩反馈
	bEnable     AT %QX40.0: BOOL;   // 总使能；NOT bEnable 要求 BOOL
    bReset      AT %QX40.1: BOOL;   // 故障复位脉冲
    nModeReq    AT %QD50: INT;    // 模式请求：1=PP 3=PV 4=PT 6=HM 8=CSP 9=CSV 10=CST
    diPosSet    AT %QD60: DINT;   // 位置设定（带符号）
    diVelSet    AT %QD70: DINT;   // 速度设定（带符号）
    diTorSet    AT %QD80: INT;    // 转矩设定（带符号）—— CST 下为目标转矩
    nHomMeth    AT %QD90: INT;    // 回零方法（写 6098h，按驱动器手册取值）
    diInPosWin  : DINT;   // CSP 到位窗口
    diStep      AT %QD100: DINT;  // CSP 每周期距离(步长，幅值)
'''

# ---- Q 区地址换算（AM/AC 系列 Modbus 默认映射：Q 区 = 线圈区 FC01/05/15）----
# QX byte.bit -> 线圈地址 byte*8 + bit ; QDn -> 线圈起始地址 n*32（一个 QD 占 32 位）
ADDR_NMODEREQ = 50 * 32       # 1600 : nModeReq AT %QD50 (INT，占低 16 位)
ADDR_TORSET   = 80 * 32       # 2560 : diTorSet AT %QD80 (INT，占低 16 位，带符号目标转矩)
ADDR_BENABLE  = 40 * 8 + 0    # 320  : bEnable  AT %QX40.0 (BOOL)
# I 区按位映射：%IDn -> n*32，%IWn -> n*16
ADDR_ACTTOR   = 2 * 16        # 32   : diActTor AT %IW2 (INT, 16 位) == 6077h 实际转矩

# ---- CST 运行参数（按驱动器额定转矩 / 标定调整）----
MODE_CST       = 10            # CST 模式请求值（nModeReq）
TARGET_TOR     = 80         # 目标实际转矩（带符号；正 +，负 -）；单位/标定按驱动器手册改
TOLERANCE_ABS  = 0.1            # 固定余量（±50）
TOLERANCE_PCT  = 0.05          # 相对余量（±5%），与固定余量取较大者
WARMUP         = 1.0           # 每次给定后等待转矩稳定的时间（秒）
DURATION       = 6.0           # 每次测矩持续时间（秒）
INTERVAL       = 0.5           # 采样间隔（秒）
TOLERANCE      = max(TOLERANCE_ABS, abs(TARGET_TOR) * TOLERANCE_PCT)


def u32_to_coil_bits(value):
    """32 位整数 -> 32 个线圈位（bit0 在前，低字在前）。负数按 32 位补码展开。"""
    return [bool((value >> i) & 1) for i in range(32)]


def coil_bits_to_u32(bits):
    """线圈位列表 -> 32 位整数。"""
    return sum((1 << i) for i, b in enumerate(bits[:32]) if b)


def to_int16(value):
    """无符号 16 位 -> 有符号 INT（负转矩需要）。"""
    value &= 0xFFFF
    return value - 0x10000 if value & 0x8000 else value


def read_int_from_di(address):
    """从离散输入读一个 16 位有符号 INT（6077h 实际转矩）。"""
    result = client.read_discrete_inputs(address, count=16)
    if result is None or result.isError():
        raise RuntimeError(f"离散输入读取失败: {result}")
    value = sum(int(b) << i for i, b in enumerate(result.bits[:16]))
    return to_int16(value)


def report(result, name):
    if result is None or result.isError():
        print(f"[失败] {name}: {result}")
        return False
    print(f"[成功] {name}")
    return True


def write_int_to_coils(address, value):
    """写一个 16 位 INT 到 QD 线圈区（写 32 位，低 16 位为值，高 16 位补符号）。"""
    return client.write_coils(address, u32_to_coil_bits(value))


def read_tor_set():
    """回读 diTorSet（带符号转矩设定，取低 16 位）。"""
    r = client.read_coils(ADDR_TORSET, count=16)
    return to_int16(coil_bits_to_u32(r.bits[:16]))


def read_act_tor():
    """读 6077h 当前实际转矩（diActTor AT %IW2，带符号 16 位 INT）。"""
    return read_int_from_di(ADDR_ACTTOR)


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
            samples.append(read_act_tor())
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
        # 1、写入CST参数：nModeReq=10（CST模式）
        result = client.write_coils(ADDR_NMODEREQ, u32_to_coil_bits(MODE_CST))
        ok_write &= report(result, "nModeReq=10（CST模式）")

        # 2、使能前先把 6071h 转矩给定清 0，零矩建环
        result = write_int_to_coils(ADDR_TORSET, 0)
        ok_write &= report(result, "使能前 diTorSet=0（零矩建环）")

        # 3、写入CST参数：bEnable=1，上使能
        result = client.write_coil(ADDR_BENABLE, True)
        ok_write &= report(result, "bEnable=1（上使能）")

        # 回读确认
        r = client.read_coils(ADDR_NMODEREQ, count=16)
        print("回读 nModeReq =", coil_bits_to_u32(r.bits[:16]))
        r = client.read_coils(ADDR_BENABLE, count=1)
        print("回读 bEnable  =", r.bits[0])

        # 4、正向测矩：+TARGET_TOR
        result = write_int_to_coils(ADDR_TORSET, TARGET_TOR)
        ok_write &= report(result, f"写 diTorSet=+{TARGET_TOR}（正向）")
        print(f"  回读 diTorSet = {read_tor_set()}（应为 {TARGET_TOR}）")
        ok_fwd, fwd_samples, fwd_err, fwd_dev = measure_torque(TARGET_TOR, "正向")
        if ok_fwd:
            print(f"[正向] 达标：实际转矩均在 +{TARGET_TOR}±{TOLERANCE:.0f}，"
                  f"最大偏差 {fwd_dev:.0f}")
        else:
            print(f"[正向] 未达标：最大偏差 {fwd_dev}，异常 {fwd_err} 次，"
                  f"采样 {len(fwd_samples)} 次")

        # 5、反向测矩：-TARGET_TOR
        result = write_int_to_coils(ADDR_TORSET, -TARGET_TOR)
        ok_write &= report(result, f"写 diTorSet=-{TARGET_TOR}（反向）")
        print(f"  回读 diTorSet = {read_tor_set()}（应为 {-TARGET_TOR}）")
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
            print(f"脚本运行 OK：CST 正反双向转矩均达标 —— "
                  f"正向 +{TARGET_TOR}（最大偏差 {fwd_dev:.0f}），"
                  f"反向 -{TARGET_TOR}（最大偏差 {rev_dev:.0f}），"
                  f"均在 ±{TOLERANCE:.0f} 范围内")
    finally:
        # 卸矩：先把转矩给定清 0，再断开使能
        write_int_to_coils(ADDR_TORSET, 0)
        result = client.write_coil(ADDR_BENABLE, False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            r = client.read_coils(ADDR_BENABLE, count=1)
            print("回读 bEnable =", r.bits[0], "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
