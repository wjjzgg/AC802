import os
import time

from pymodbus.client import ModbusTcpClient

# 建立连接
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))

#写入参数
#1、切换模式令nModeReq=9；
#2、给定diVelSet速度值；若pnum=360000，则diVelSet=360000则运行60rpm；
#3、使能令bEnable=1；
'''
    bMode       AT %QB20 : SINT;   // Modes of Oper.  6060h  %QB20 SINT
    diTarPos    AT %QD6  : DINT;   // Target Position 607Ah  %QD6 DINT (PP/CSP)
    diTarVel    AT %QD4  : DINT;   // Target Velocity 60FFh  %QD4 DINT (PV/CSV)
    diTarTor    AT %QW6  : INT;    // Target Torque   6071h  %QW6 INT  (PT/CST)
    //---- PP 轮廓参数：新增 6081/6083/6084
    diProfVel   AT %QD0  : UDINT := 1000;   // 6081h Profile velocity    轮廓速度  【示例值·按实际改】
    diProfDec   AT %QD1  : UDINT := 10000;  // 6084h Profile deceleration 轮廓减速度【示例值·按实际改·注意在%QD1】
    diProfAcc   AT %QD2  : UDINT := 10000;  // 6083h Profile acceleration 轮廓加速度【示例值·按实际改·注意在%QD2】
    nHomMethPdo : INT;     // 6098h 回零方法   
	wSts        AT %IW3  : WORD;   // Statusword        6041h  %IW3 UINT(16b)
    diActPos    AT %ID2  : DINT;   // Position Act.Value 6064h %ID2 DINT
    diActVel    AT %ID0  : DINT;   // Velocity Act.Value 606Bh %ID0 DINT
    diActTor    AT %IW2  : INT;    // Torque Act.Value   6077h %IW2 INT ← 16位
	bEnable     AT %QX40.0: BOOL;   // 总使能；NOT bEnable 要求 BOOL
    bReset      AT %QX40.1: BOOL;   // 故障复位脉冲
    nModeReq    AT %QD50: INT;    // 模式请求：1=PP 3=PV 4=PT 6=HM 8=CSP 9=CSV 10=CST
    diPosSet    AT %QD60: DINT;   // 位置设定（带符号）
    diVelSet    AT %QD70: DINT;   // 速度设定（带符号）
    diTorSet    AT %QD80: INT;    // 转矩设定（带符号）
    nHomMeth    AT %QD90: INT;    // 回零方法（写 6098h，按驱动器手册取值）
    diInPosWin  : DINT;   // CSP 到位窗口；与 ABS(DINT) 结果比较
    diStep      AT %QD100: DINT;   // CSP 每周期距离(步长，幅值)；方向由终点与起点决定
'''

# ---- Q 区地址换算（AM/AC 系列 Modbus 默认映射：Q 区 = 线圈区 FC01/05/15）----
# QX byte.bit -> 线圈地址 byte*8 + bit ; QDn -> 线圈起始地址 n*32（一个 QD 占 32 位）
ADDR_NMODEREQ = 50 * 32       # 1600 : nModeReq  AT %QD50 (INT，占低 16 位)
ADDR_DIVELSET = 70 * 32       # 2240 : diVelSet  AT %QD70 (DINT，占 32 位)
ADDR_BENABLE  = 40 * 8 + 0    # 320  : bEnable   AT %QX40.0 (BOOL)


def u32_to_coil_bits(value):
    """32 位整数 -> 32 个线圈位（bit0 在前，低字在前）。"""
    return [bool((value >> i) & 1) for i in range(32)]


def coil_bits_to_u32(bits):
    """线圈位列表 -> 32 位整数。"""
    return sum((1 << i) for i, b in enumerate(bits[:32]) if b)


def report(result, name):
    if result is None or result.isError():
        print(f"[失败] {name}: {result}")
        return False
    print(f"[成功] {name}")
    return True


def read_dint_from_di(address, wordorder='little'):
    """从离散输入读一个 32 位 DINT（汇川默认低字在前 CDAB）。

    对应 PLC 变量 diActVel AT %ID0 : DINT，即驱动器 606Bh 速度实际值。
    I 区按位映射到 Modbus 离散输入：%ID0 -> 起始位地址 0*32 = 0。
    """
    result = client.read_discrete_inputs(address, count=32)
    if result is None or result.isError():
        raise RuntimeError(f"离散输入读取失败: {result}")
    bits = list(result.bits[:32])
    low = sum(int(b) << i for i, b in enumerate(bits[:16]))
    high = sum(int(b) << i for i, b in enumerate(bits[16:]))
    value = low | (high << 16) if wordorder == 'little' else high | (low << 16)
    return to_int32(value)


def to_int32(value):
    """无符号 32 位 -> 有符号 DINT（负数速度需要）。"""
    return value - 0x100000000 if value & 0x80000000 else value


if client.connect():
    # 1、写入CSV参数：nModeReq=9（CSV模式），设置模式;
    #    nModeReq AT %QD50 : INT → 起始线圈 1600，写低 16 位（高 16 位补 0）
    result = client.write_coils(ADDR_NMODEREQ, u32_to_coil_bits(9))
    report(result, "nModeReq=9（CSV模式）")

    # 2、写入CSV参数：diVelSet=360000，等价于60rpm;
    #    diVelSet AT %QD70 : DINT → 起始线圈 2240，写完整 32 位
    result = client.write_coils(ADDR_DIVELSET, u32_to_coil_bits(360000))
    report(result, "diVelSet=360000（60rpm）")

    # 3、写入CSV参数：bEnable=1，上使能;
    #    bEnable AT %QX40.0 → 线圈 320
    result = client.write_coil(ADDR_BENABLE, True)
    report(result, "bEnable=1（上使能）")

    # 回读确认
    r = client.read_coils(ADDR_NMODEREQ, count=16)
    print("回读 nModeReq =", coil_bits_to_u32(r.bits[:16]))
    r = client.read_coils(ADDR_DIVELSET, count=32)
    print("回读 diVelSet =", coil_bits_to_u32(r.bits[:32]))
    r = client.read_coils(ADDR_BENABLE, count=1)
    print("回读 bEnable =", r.bits[0])

    # 4、使能后持续读取当前电机运行速度（606Bh），判断稳态是否保持目标值
    #    606Bh Velocity Act.Value 在 PLC 内映射为 diActVel AT %ID0 : DINT；
    #    I 区按位映射到 Modbus 离散输入：%ID0 -> 起始位地址 0*32 = 0。
    #    因此 Python 侧读取离散输入 0 起的 32 位，正是 606Bh 的反馈值。
    ADDR_ACTVEL   = 0 * 32       # 0 : diActVel AT %ID0 (DINT, 32 位) == 606Bh
    TARGET_VEL    = 360000       # 目标实际速度（与 diVelSet 一致，60rpm）
    TOLERANCE_ABS = 36000         # 固定余量（±36000，约 10%）
    TOLERANCE_PCT = 0.01         # 相对余量（±1%），与固定余量取较大者
    WARMUP        = 3.0          # 使能后先等待电机加速到稳态的时间（秒）；设 0 则不等待
    DURATION      = 60.0         # 正式采样持续时间（秒）
    INTERVAL      = 0.5          # 采样间隔（秒）
    # 最终允许偏差 = max(固定余量, |目标速度| × 相对余量)
    TOLERANCE     = max(TOLERANCE_ABS, abs(TARGET_VEL) * TOLERANCE_PCT)

    if not r.bits[0]:
        print("警告：bEnable 当前为 False（与注释“上使能”不一致），电机可能未使能；读速校验仅供参考")

    verdict = "NG"
    try:
        if WARMUP > 0:
            print(f"\n使能后等待 {WARMUP:.0f} 秒，让电机加速到目标速度 ...")
            time.sleep(WARMUP)

        print(f"\n开始持续读取电机实际速度（606Bh / %ID0），持续 {DURATION:.0f} 秒，"
              f"允许偏差 ±{TOLERANCE:.0f} ...")
        t0 = time.monotonic()
        samples = []      # 每次采样值
        errors = 0        # 读取异常次数
        next_report = 0.0

        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= DURATION:
                break
            try:
                samples.append(read_dint_from_di(ADDR_ACTVEL))
            except Exception as exc:
                errors += 1
                print(f"  读取异常: {exc}")
            if elapsed >= next_report:      # 每秒打印一次，避免刷屏
                last = samples[-1] if samples else "N/A"
                print(f"  [{elapsed:5.1f}s] 实际速度 = {last}")
                next_report = elapsed + 1.0
            time.sleep(INTERVAL)

        # ---- 速度判定（带余量）----
        if not samples:
            print("脚本运行 NG：未能读取到任何速度值")
        elif errors:
            print(f"脚本运行 NG：读取过程发生 {errors} 次异常")
        else:
            devs = [abs(v - TARGET_VEL) for v in samples]
            max_dev = max(devs)
            if max_dev <= TOLERANCE:
                verdict = "OK"
                print(f"脚本运行 OK：{DURATION:.0f} 秒内 {len(samples)} 次采样，"
                      f"实际速度均在 {TARGET_VEL}±{TOLERANCE:.0f} 范围内"
                      f"（最小={min(samples)}，最大={max(samples)}，最大偏差={max_dev:.0f}）")
            else:
                bad = [(i, v) for i, v in enumerate(samples) if abs(v - TARGET_VEL) > TOLERANCE]
                print(f"脚本运行 NG：{len(bad)} 次采样超出 {TARGET_VEL}±{TOLERANCE:.0f}，"
                      f"最小={min(samples)}，最大={max(samples)}，最大偏差={max_dev:.0f}，前几处={bad[:5]}")
    finally:
        # 断开使能：OK 为明确要求；NG 出于安全同样断开，避免电机继续运转
        result = client.write_coil(ADDR_BENABLE, False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            r = client.read_coils(ADDR_BENABLE, count=1)
            print("回读 bEnable =", r.bits[0], "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
