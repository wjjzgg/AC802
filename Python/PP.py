import os
import time

from pymodbus.client import ModbusTcpClient

# 建立连接
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))

# 写入参数（PP 轮廓位置模式，仿照 test-CSV.py / CSP.py 逻辑）
# 1、切换模式令 nModeReq=1（PP）；
# 2、给定 diPosSet 目标位置值（带符号）；
# 3、使能令 bEnable=1；
# 4、正反双向定位：先走到 start+POS_DELTA（正向），再走到 start-POS_DELTA（反向），
#    用 6064h 实际位置 + 6041h 状态字 bit10（Target reached）判断是否到位；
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
	wSts        AT %IW3  : WORD;   // Statusword        6041h  %IW3 UINT(16b)  ← bit10=Target reached
    diActPos    AT %ID2  : DINT;   // Position Act.Value 6064h %ID2 DINT  ← PP 定位反馈
    diActVel    AT %ID0  : DINT;   // Velocity Act.Value 606Bh %ID0 DINT
    diActTor    AT %IW2  : INT;    // Torque Act.Value   6077h %IW2 INT ← 16位
	bEnable     AT %QX40.0: BOOL;   // 总使能；NOT bEnable 要求 BOOL
    bReset      AT %QX40.1: BOOL;   // 故障复位脉冲
    nModeReq    AT %QD50: INT;    // 模式请求：1=PP 3=PV 4=PT 6=HM 8=CSP 9=CSV 10=CST
    diPosSet    AT %QD60: DINT;   // 位置设定（带符号）—— PP 下为目标绝对位置
    diVelSet    AT %QD70: DINT;   // 速度设定（带符号）
    diTorSet    AT %QD80: INT;    // 转矩设定（带符号）
    nHomMeth    AT %QD90: INT;    // 回零方法（写 6098h，按驱动器手册取值）
    diInPosWin  : DINT;   // 到位窗口；与 ABS(DINT) 结果比较（Python 用 IN_POS_WINDOW 代替）
    diStep      AT %QD100: DINT;  // CSP 每周期距离(步长，幅值)
'''

# ---- Q 区地址换算（AM/AC 系列 Modbus 默认映射：Q 区 = 线圈区 FC01/05/15）----
# QX byte.bit -> 线圈地址 byte*8 + bit ; QDn -> 线圈起始地址 n*32（一个 QD 占 32 位）
ADDR_NMODEREQ = 50 * 32       # 1600 : nModeReq AT %QD50 (INT，占低 16 位)
ADDR_POSSET   = 60 * 32       # 1920 : diPosSet AT %QD60 (DINT，占 32 位，带符号目标位置)
ADDR_BENABLE  = 40 * 8 + 0    # 320  : bEnable  AT %QX40.0 (BOOL)
# PP 轮廓参数（UDINT，地址严格按新 PDO 截图；注意 QD1 是减速度、QD2 是加速度）
ADDR_PROFVEL  = 0 * 32        # 0   : diProfVel AT %QD0 (UDINT) == 6081h 轮廓速度
ADDR_PROFDEC  = 1 * 32        # 32  : diProfDec AT %QD1 (UDINT) == 6084h 轮廓减速度【注意不是加速度】
ADDR_PROFACC  = 2 * 32        # 64  : diProfAcc AT %QD2 (UDINT) == 6083h 轮廓加速度【注意不是减速度】
# I 区按位映射：%IDn -> n*32，%IWn -> n*16
ADDR_ACTPOS   = 2 * 32        # 64   : diActPos AT %ID2 (DINT, 32 位) == 6064h 实际位置
ADDR_WSTS     = 3 * 16        # 48   : wSts     AT %IW3 (WORD, 16 位) == 6041h 状态字

# ---- PP 运行参数（按现场机械行程 / 电子齿轮比调整）----
MODE_PP         = 1            # PP 模式请求值（nModeReq）
POS_DELTA       = 3600000       # 正/反向定位位移（脉冲）；务必先确认机械限位，避免撞机！
IN_POS_WINDOW   = 2000         # 到位窗口（脉冲）：|实际位置 - 目标位置| <= 该值视为到位
MOVE_TIMEOUT    = 20.0         # 单次定位最长等待时间（秒），超时判 NG
STABLE_COUNT    = 3            # 连续 N 次采样进入窗口，才确认到位（防止瞬时经过窗口误判）
SAMPLE_INTERVAL = 0.1          # 位置轮询间隔（秒）
WARMUP          = 1.0          # 使能后等待驱动器建环的时间（秒）
OVERSHOOT_LIMIT = 20000        # 允许的最大过冲（脉冲）；正向/反向超出该值判 NG
STS_TARGET_REACHED = 0x0400    # 6041h bit10 (Target reached)
# PP 轮廓参数（UDINT，按驱动器手册与现场工艺调整；数值须与 POS_DELTA 匹配，否则定位超时）
PROFILE_VEL     = 360000       # 6081h 轮廓速度（脉冲/秒），默认示例值按实际改
PROFILE_ACC     = 360000      # 6083h 轮廓加速度（脉冲/秒²），写入 %QD2
PROFILE_DEC     = 360000      # 6084h 轮廓减速度（脉冲/秒²），写入 %QD1


def u32_to_coil_bits(value):
    """32 位整数 -> 32 个线圈位（bit0 在前，低字在前）。负数按 32 位补码展开。"""
    return [bool((value >> i) & 1) for i in range(32)]


def coil_bits_to_u32(bits):
    """线圈位列表 -> 32 位整数。"""
    return sum((1 << i) for i, b in enumerate(bits[:32]) if b)


def to_int32(value):
    """无符号 32 位 -> 有符号 DINT（位置/速度为负数时需要）。"""
    return value - 0x100000000 if value & 0x80000000 else value


def read_dint_from_di(address, wordorder='little'):
    """从离散输入读一个 32 位 DINT（汇川默认低字在前 CDAB）。

    用于读 6064h 实际位置：diActPos AT %ID2 -> 离散输入起始位地址 2*32 = 64。
    """
    result = client.read_discrete_inputs(address, count=32)
    if result is None or result.isError():
        raise RuntimeError(f"离散输入读取失败: {result}")
    bits = list(result.bits[:32])
    low = sum(int(b) << i for i, b in enumerate(bits[:16]))
    high = sum(int(b) << i for i, b in enumerate(bits[16:]))
    value = low | (high << 16) if wordorder == 'little' else high | (low << 16)
    return to_int32(value)


def read_word_from_di(address):
    """从离散输入读一个 16 位 WORD（状态字 6041h）。"""
    result = client.read_discrete_inputs(address, count=16)
    if result is None or result.isError():
        raise RuntimeError(f"状态字读取失败: {result}")
    return sum(int(b) << i for i, b in enumerate(result.bits[:16]))


def report(result, name):
    if result is None or result.isError():
        print(f"[失败] {name}: {result}")
        return False
    print(f"[成功] {name}")
    return True


def write_dint(address, value):
    """写一个 32 位 DINT 到 QD 线圈区（低字在前，bit0 在前）。"""
    return client.write_coils(address, u32_to_coil_bits(value))


def read_pos_set():
    """回读 diPosSet（带符号目标位置）。"""
    r = client.read_coils(ADDR_POSSET, count=32)
    return to_int32(coil_bits_to_u32(r.bits[:32]))


def read_act_pos():
    """读 6064h 当前实际位置（diActPos AT %ID2，带符号 DINT）。"""
    return read_dint_from_di(ADDR_ACTPOS)


def wait_for_position(target, timeout=MOVE_TIMEOUT, window=IN_POS_WINDOW):
    """等待实际位置进入 target±window 且状态字 bit10=1，连续 STABLE_COUNT 次稳定。

    返回：(是否到位, 首次进入窗口的秒数, 采样位置列表, 最后一次状态字)
    """
    t0 = time.monotonic()
    samples = []
    stable = 0
    first_hit = None
    last_sts = 0
    while time.monotonic() - t0 < timeout:
        act = read_act_pos()
        last_sts = read_word_from_di(ADDR_WSTS)
        samples.append(act)
        in_window = abs(act - target) <= window
        reached = (last_sts & STS_TARGET_REACHED) != 0
        if in_window and reached:
            stable += 1
            if first_hit is None:
                first_hit = time.monotonic() - t0
            if stable >= STABLE_COUNT:
                return True, first_hit, samples, last_sts
        else:
            stable = 0
        time.sleep(SAMPLE_INTERVAL)
    return False, first_hit, samples, last_sts


def overshoot_of(samples, start, target):
    """计算定位过程相对目标的最大过冲（脉冲）。"""
    if not samples:
        return 0
    if target >= start:  # 正向：关心超过目标多少
        return max(0, max(samples) - target)
    return max(0, target - min(samples))  # 反向：关心低于目标多少


if client.connect():
    verdict = "NG"
    ok_write = True
    try:
        # 1、写入PP参数：nModeReq=1（PP模式）
        result = client.write_coils(ADDR_NMODEREQ, u32_to_coil_bits(MODE_PP))
        ok_write &= report(result, "nModeReq=1（PP模式）")

        # 2、写入PP轮廓参数（6081/6083/6084，均 UDINT 32 位）
        #    diProfVel AT %QD0 -> 线圈 0  : 6081h 轮廓速度
        #    diProfDec AT %QD1 -> 线圈 32 : 6084h 轮廓减速度【注意在 %QD1】
        #    diProfAcc AT %QD2 -> 线圈 64 : 6083h 轮廓加速度【注意在 %QD2】
        result = client.write_coils(ADDR_PROFVEL, u32_to_coil_bits(PROFILE_VEL))
        ok_write &= report(result, f"diProfVel={PROFILE_VEL}（6081h 轮廓速度）")
        result = client.write_coils(ADDR_PROFDEC, u32_to_coil_bits(PROFILE_DEC))
        ok_write &= report(result, f"diProfDec={PROFILE_DEC}（6084h 轮廓减速度，%QD1）")
        result = client.write_coils(ADDR_PROFACC, u32_to_coil_bits(PROFILE_ACC))
        ok_write &= report(result, f"diProfAcc={PROFILE_ACC}（6083h 轮廓加速度，%QD2）")

        # 3、使能前先把 607Ah 目标跟随实际位置，零偏差建环（仿照 PLC 内部逻辑）
        start_pos = read_act_pos()
        result = write_dint(ADDR_POSSET, POS_DELTA)
        ok_write &= report(result, f"使能前 diPosSet=实际位置 {start_pos}（零偏差建环）")

        # 4、写入PP参数：bEnable=1，上使能
        result = client.write_coil(ADDR_BENABLE, True)
        ok_write &= report(result, "bEnable=1（上使能）")

        # 回读确认
        r = client.read_coils(ADDR_NMODEREQ, count=16)
        print("回读 nModeReq  =", coil_bits_to_u32(r.bits[:16]))
        r = client.read_coils(ADDR_PROFVEL, count=32)
        print("回读 diProfVel =", coil_bits_to_u32(r.bits[:32]), "（6081h 轮廓速度）")
        r = client.read_coils(ADDR_PROFDEC, count=32)
        print("回读 diProfDec =", coil_bits_to_u32(r.bits[:32]), "（6084h 轮廓减速度）")
        r = client.read_coils(ADDR_PROFACC, count=32)
        print("回读 diProfAcc =", coil_bits_to_u32(r.bits[:32]), "（6083h 轮廓加速度）")
        r = client.read_coils(ADDR_POSSET, count=32)
        print("回读 diPosSet  =", to_int32(coil_bits_to_u32(r.bits[:32])),
              "（607Ah 目标位置，使能前=实际位置）")
        r = client.read_coils(ADDR_BENABLE, count=1)
        print("回读 bEnable   =", r.bits[0])

        if WARMUP > 0:
            print(f"\n使能后等待 {WARMUP:.0f} 秒，让驱动器建环 ...")
            time.sleep(WARMUP)

        start_pos = read_act_pos()
        print(f"\n起始实际位置 diActPos(6064h) = {start_pos}")

        # 5、正向定位：给 diPosSet 赋值，目标 = 起点 + POS_DELTA
        fwd_target = start_pos + POS_DELTA
        print(f"\n[正向] 目标 diPosSet = {fwd_target}（起点 {start_pos} + {POS_DELTA}）")
        result = write_dint(ADDR_POSSET, fwd_target)
        ok_write &= report(result, f"写 diPosSet={fwd_target}（正向）")
        print(f"  回读 diPosSet = {read_pos_set()}（应为 {fwd_target}）")
        ok_fwd, fwd_hit, fwd_samples, fwd_sts = wait_for_position(fwd_target)
        fwd_act = read_act_pos()
        fwd_overshoot = overshoot_of(fwd_samples, start_pos, fwd_target)
        if ok_fwd:
            print(f"[正向] 到位：实际={fwd_act}，偏差={abs(fwd_act - fwd_target)}"
                  f"（窗口±{IN_POS_WINDOW}），bit10=1，首次用时 {fwd_hit:.2f}s，过冲 {fwd_overshoot}")
        else:
            print(f"[正向] 未到位：实际={fwd_act}，目标={fwd_target}，状态字=0x{fwd_sts:04X}"
                  f"（bit10={'1' if fwd_sts & STS_TARGET_REACHED else '0'}），"
                  f"采样数={len(fwd_samples)}，过冲 {fwd_overshoot}")

        # 6、反向定位：给 diPosSet 赋值，目标 = 起点 - POS_DELTA
        rev_target = start_pos - POS_DELTA
        print(f"\n[反向] 目标 diPosSet = {rev_target}（起点 {start_pos} - {POS_DELTA}，"
              f"即正向终点 {fwd_target} 反向移动 {2 * POS_DELTA}）")
        result = write_dint(ADDR_POSSET, rev_target)
        ok_write &= report(result, f"写 diPosSet={rev_target}（反向）")
        print(f"  回读 diPosSet = {read_pos_set()}（应为 {rev_target}）")
        ok_rev, rev_hit, rev_samples, rev_sts = wait_for_position(rev_target)
        rev_act = read_act_pos()
        rev_overshoot = overshoot_of(rev_samples, fwd_act, rev_target)
        if ok_rev:
            print(f"[反向] 到位：实际={rev_act}，偏差={abs(rev_act - rev_target)}"
                  f"（窗口±{IN_POS_WINDOW}），bit10=1，首次用时 {rev_hit:.2f}s，过冲 {rev_overshoot}")
        else:
            print(f"[反向] 未到位：实际={rev_act}，目标={rev_target}，状态字=0x{rev_sts:04X}"
                  f"（bit10={'1' if rev_sts & STS_TARGET_REACHED else '0'}），"
                  f"采样数={len(rev_samples)}，过冲 {rev_overshoot}")

        # 7、正反向定位准确性综合判定
        direction_ok = (fwd_target > start_pos) and (rev_target < fwd_target)
        overshoot_ok = (fwd_overshoot <= OVERSHOOT_LIMIT) and (rev_overshoot <= OVERSHOOT_LIMIT)

        if not ok_write:
            print("脚本运行 NG：参数写入失败")
        elif not ok_fwd:
            print(f"脚本运行 NG：正向定位未到位（目标 {fwd_target}，实际 {fwd_act}）")
        elif not ok_rev:
            print(f"脚本运行 NG：反向定位未到位（目标 {rev_target}，实际 {rev_act}）")
        elif not direction_ok:
            print("脚本运行 NG：正反向目标方向不符合预期")
        elif not overshoot_ok:
            print(f"脚本运行 NG：过冲过大（正向 {fwd_overshoot}，反向 {rev_overshoot}，"
                  f"上限 {OVERSHOOT_LIMIT}）")
        else:
            verdict = "OK"
            print(f"脚本运行 OK：PP 正反向定位均准确 —— "
                  f"正向 {start_pos}->{fwd_target}（偏差 {abs(fwd_act - fwd_target)}），"
                  f"反向 {fwd_target}->{rev_target}（偏差 {abs(rev_act - rev_target)}），"
                  f"均在 ±{IN_POS_WINDOW} 范围内且 bit10=1")
    finally:
        # 断开使能：OK 为明确要求；NG 出于安全同样断开，避免电机继续运转
        result = client.write_coil(ADDR_BENABLE, False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            r = client.read_coils(ADDR_BENABLE, count=1)
            print("回读 bEnable =", r.bits[0], "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
