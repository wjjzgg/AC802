"""AC802 运行测试公共库：Modbus TCP 读写封装 + PDO 地址映射 + 数据转换。

把六个模式脚本（CSV/CST/CSP/PP/PV/PT）中反复出现的线圈/离散输入读写、
DINT/INT/WORD 转换、地址常量集中到本模块，新增模式脚本时直接复用。

设计要点
--------
1. 本模块**不创建** ModbusTcpClient，连接对象由各脚本自行创建后通过
   ``Ac802IO(client)`` 传入。这样 pytest 的 ``--simulate`` 仍能 patch
   ``pymodbus.client.ModbusTcpClient``，把模拟从站注入各脚本。
2. 地址换算遵循汇川 AM/AC 系列默认 PDO->Modbus 映射：
     - QX byte.bit -> 线圈 byte*8 + bit
     - QDn        -> 线圈起始位 n*32（一个 QD 占 32 位）
     - IDn        -> 离散输入起始位 n*32
     - IWn        -> 离散输入起始位 n*16
3. 数值语义与既有脚本完全一致（低字在前 CDAB、bit0 在前、有符号转换）。

典型用法::

    from pymodbus.client import ModbusTcpClient
    from ac802_common import Ac802IO, ADDR_BENABLE, report

    client = ModbusTcpClient("192.168.1.88", port=502)
    io = Ac802IO(client)
    if client.connect():
        report(io.write_coil(ADDR_BENABLE, True), "bEnable=1")
        print("回读 bEnable =", io.read_coil(ADDR_BENABLE))
        client.close()
"""
'''
    bMode       AT %QB20 : SINT;   // Modes of Oper.  6060h  %QB20 SINT
    diTarPos    AT %QD6  : DINT;   // Target Position 607Ah  %QD6 DINT (PP/CSP)
    diTarVel    AT %QD4  : DINT;   // Target Velocity 60FFh  %QD4 DINT (PV/CSV)
    diTarTor    AT %QW6  : INT;    // Target Torque   6071h  %QW6 INT  (PT/CST)
    diProfVel   AT %QD0  : UDINT := 1000;   // 6081h 轮廓速度
    diProfDec   AT %QD1  : UDINT := 10000;  // 6084h 轮廓减速度
    diProfAcc   AT %QD2  : UDINT := 10000;  // 6083h 轮廓加速度
    wSts        AT %IW3  : WORD;   // Statusword 6041h
    diActPos    AT %ID2  : DINT;   // 6064h 实际位置
    diActVel    AT %ID0  : DINT;   // 606Bh 实际速度
    diActTor    AT %IW2  : INT;    // 6077h 实际转矩 ← CST 转矩反馈
    bEnable     AT %QX40.0: BOOL;   // 总使能
    nModeReq    AT %QD50: INT;    // 模式请求
    diTorSet    AT %QD80: INT;    // 转矩设定（带符号）—— CST 下为目标转矩
'''
# ---------------------------------------------------------------------------
# PDO 地址映射（线圈区 / 离散输入区），各模式共用
# ---------------------------------------------------------------------------
# Q 区 = 线圈区（FC01/05/15）；QDn -> n*32，QX byte.bit -> byte*8+bit
ADDR_PROFVEL  = 0 * 32        # 0    : diProfVel AT %QD0 (UDINT) == 6081h 轮廓速度
ADDR_PROFDEC  = 1 * 32        # 32   : diProfDec AT %QD1 (UDINT) == 6084h 轮廓减速度
ADDR_PROFACC  = 2 * 32        # 64   : diProfAcc AT %QD2 (UDINT) == 6083h 轮廓加速度
ADDR_NMODEREQ = 50 * 32       # 1600 : nModeReq  AT %QD50 (INT，占低 16 位)
ADDR_POSSET   = 60 * 32       # 1920 : diPosSet  AT %QD60 (DINT，带符号，607Ah)
ADDR_VELSET   = 70 * 32       # 2240 : diVelSet  AT %QD70 (DINT，带符号，60FFh/1)
ADDR_TORSET   = 80 * 32       # 2560 : diTorSet  AT %QD80 (INT，占低 16 位，6071h)
ADDR_STEP     = 100 * 32      # 3200 : diStep    AT %QD100 (DINT，CSP 每周期步长)
ADDR_BENABLE  = 40 * 8 + 0    # 320  : bEnable   AT %QX40.0 (BOOL)
ADDR_BRESET   = 40 * 8 + 1    # 321  : bReset    AT %QX40.1 (BOOL，故障复位脉冲)

# I 区 = 离散输入区（FC02）；IDn -> n*32，IWn -> n*16
ADDR_ACTVEL   = 0 * 32        # 0    : diActVel  AT %ID0 (DINT, 32 位) == 606Bh
ADDR_ACTPOS   = 2 * 32        # 64   : diActPos  AT %ID2 (DINT, 32 位) == 6064h
ADDR_ACTTOR   = 2 * 16        # 32   : diActTor  AT %IW2 (INT, 16 位) == 6077h
ADDR_WSTS     = 3 * 16        # 48   : wSts      AT %IW3 (WORD, 16 位) == 6041h

# nModeReq 模式请求值
MODE_PP  = 1    # 轮廓位置
MODE_PV  = 3    # 轮廓速度
MODE_PT  = 4    # 轮廓转矩
MODE_HM  = 6    # 回零
MODE_CSP = 8    # 周期同步位置
MODE_CSV = 9    # 周期同步速度
MODE_CST = 10   # 周期同步转矩

STS_TARGET_REACHED = 0x0400   # 6041h bit10 = Target reached


# ---------------------------------------------------------------------------
# 数据类型转换（纯函数，无 client 依赖）
# ---------------------------------------------------------------------------
def u32_to_coil_bits(value):
    """32 位整数 -> 32 个线圈位（bit0 在前，低字在前）。负数按 32 位补码展开。"""
    return [bool((value >> i) & 1) for i in range(32)]


def coil_bits_to_u32(bits):
    """线圈位列表 -> 32 位无符号整数。"""
    return sum((1 << i) for i, b in enumerate(bits[:32]) if b)


def to_int32(value):
    """无符号 32 位 -> 有符号 DINT（位置/速度为负数时）。"""
    value &= 0xFFFFFFFF
    return value - 0x100000000 if value & 0x80000000 else value


def to_int16(value):
    """无符号 16 位 -> 有符号 INT（转矩为负数时）。"""
    value &= 0xFFFF
    return value - 0x10000 if value & 0x8000 else value


def di_bits_to_u32(bits, wordorder='little'):
    """离散输入 32 位 bit 列表 -> 无符号整数（低字在前 CDAB 可切换）。"""
    bits = list(bits[:32])
    low = sum(int(b) << i for i, b in enumerate(bits[:16]))
    high = sum(int(b) << i for i, b in enumerate(bits[16:]))
    return low | (high << 16) if wordorder == 'little' else high | (low << 16)


def di_bits_to_u16(bits):
    """离散输入 16 位 bit 列表 -> 无符号整数。"""
    return sum(int(b) << i for i, b in enumerate(bits[:16]))


def report(result, name):
    """打印一次写操作结果并返回 bool，供 ok_write &= report(...) 使用。"""
    if result is None or result.isError():
        print(f"[失败] {name}: {result}")
        return False
    print(f"[成功] {name}")
    return True


def overshoot_of(samples, start, target):
    """计算定位过程相对目标的最大过冲（脉冲）。"""
    if not samples:
        return 0
    if target >= start:          # 正向：关心超过目标多少
        return max(0, max(samples) - target)
    return max(0, target - min(samples))  # 反向：关心低于目标多少


# ---------------------------------------------------------------------------
# Ac802IO：把 client 作为依赖注入，封装所有常用读写
# ---------------------------------------------------------------------------
class Ac802IO:
    """AC802 常用 Modbus 读写封装。

    所有方法只做一层薄封装：保留 pymodbus Response 对象（供 report 判断），
    或返回转换后的有/无符号数值。连接生命周期由外部脚本管理。
    """

    def __init__(self, client):
        self.client = client

    # ---------- 原始数据读写（返回 Response 对象） ----------
    def read_coils(self, address, count=1):
        return self.client.read_coils(address, count=count)

    def write_coil(self, address, value):
        return self.client.write_coil(address, bool(value))

    def write_coils(self, address, values):
        return self.client.write_coils(address, list(values))

    def read_discrete_inputs(self, address, count=1):
        return self.client.read_discrete_inputs(address, count=count)

    def read_holding_registers(self, address, count=1):
        return self.client.read_holding_registers(address, count=count)

    def read_input_registers(self, address, count=1):
        return self.client.read_input_registers(address, count=count)

    def write_register(self, address, value):
        return self.client.write_register(address, value)

    def write_registers(self, address, values):
        return self.client.write_registers(address, list(values))

    # ---------- 写设定值 ----------
    def write_mode(self, mode):
        """写 nModeReq（INT，低 16 位）。"""
        return self.write_coils(ADDR_NMODEREQ, u32_to_coil_bits(mode))

    def write_dint(self, address, value):
        """写一个 32 位 DINT 到 QD 线圈区。"""
        return self.write_coils(address, u32_to_coil_bits(value))

    def write_int(self, address, value):
        """写一个 16 位 INT 到 QD 线圈区（写 32 位，高 16 位补符号位）。"""
        return self.write_coils(address, u32_to_coil_bits(value))

    def enable(self, on=True):
        """上/下 bEnable 总使能。"""
        return self.write_coil(ADDR_BENABLE, bool(on))

    def reset(self, on=True):
        """故障复位 bReset（%QX40.1，BOOL）；置 True 触发，随后清 False 完成复位脉冲。"""
        return self.write_coil(ADDR_BRESET, bool(on))

    def resetoff(self, off=False):
        """故障复位 bReset（%QX40.1，BOOL）；置 False 触发，随后清 False 完成复位脉冲。"""
        return self.write_coil(ADDR_BRESET, bool(off))

    # ---------- 回读线圈设定值 ----------
    def read_coil_u16(self, address):
        """回读线圈区 16 位无符号值（如 nModeReq）。"""
        r = self.read_coils(address, count=16)
        return coil_bits_to_u32(r.bits[:16])

    def read_coil_u32(self, address):
        """回读线圈区 32 位无符号值。"""
        r = self.read_coils(address, count=32)
        return coil_bits_to_u32(r.bits[:32])

    def read_pos_set(self):
        """回读 diPosSet（带符号目标位置）。"""
        return to_int32(self.read_coil_u32(ADDR_POSSET))

    def read_vel_set(self):
        """回读 diVelSet（带符号目标速度）。"""
        return to_int32(self.read_coil_u32(ADDR_VELSET))

    def read_tor_set(self):
        """回读 diTorSet（带符号目标转矩，取低 16 位）。"""
        r = self.read_coils(ADDR_TORSET, count=16)
        return to_int16(coil_bits_to_u32(r.bits[:16]))

    def read_coil(self, address):
        """回读单个线圈（BOOL），如 bEnable。"""
        r = self.read_coils(address, count=1)
        return bool(r.bits[0])

    # ---------- 读离散输入反馈值 ----------
    def read_dint_from_di(self, address, wordorder='little'):
        """从离散输入读一个 32 位有符号 DINT（6064h 位置 / 606Bh 速度）。"""
        r = self.read_discrete_inputs(address, count=32)
        if r is None or r.isError():
            raise RuntimeError(f"离散输入读取失败: {r}")
        return to_int32(di_bits_to_u32(r.bits, wordorder))

    def read_int_from_di(self, address):
        """从离散输入读一个 16 位有符号 INT（6077h 转矩）。"""
        r = self.read_discrete_inputs(address, count=16)
        if r is None or r.isError():
            raise RuntimeError(f"离散输入读取失败: {r}")
        return to_int16(di_bits_to_u16(r.bits))

    def read_word_from_di(self, address):
        """从离散输入读一个 16 位 WORD（6041h 状态字）。"""
        r = self.read_discrete_inputs(address, count=16)
        if r is None or r.isError():
            raise RuntimeError(f"状态字读取失败: {r}")
        return di_bits_to_u16(r.bits)

    def read_act_pos(self):
        """读 6064h 当前实际位置（带符号 DINT）。"""
        return self.read_dint_from_di(ADDR_ACTPOS)

    def read_act_vel(self):
        """读 606Bh 当前实际速度（带符号 DINT）。"""
        return self.read_dint_from_di(ADDR_ACTVEL)

    def read_act_tor(self):
        """读 6077h 当前实际转矩（带符号 INT）。"""
        return self.read_int_from_di(ADDR_ACTTOR)

    def read_status_word(self):
        """读 6041h 状态字（WORD）。"""
        return self.read_word_from_di(ADDR_WSTS)
