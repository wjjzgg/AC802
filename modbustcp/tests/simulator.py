"""本地 Modbus TCP 模拟从站，供 pytest 在无实机时连续验证六种模式脚本。

模拟从站只履行「PLC <-> Python」这一侧的寄存器/线圈契约，不模拟 PLC 内部状态机：
- 写线圈：模式、设定值、使能、轮廓参数；
- 读离散输入：实际速度/位置/转矩、状态字 6041h(bit10=Target reached)。

注意：pymodbus 3.8.6 的 ModbusSequentialDataBlock 起始地址须为 1，
且 getValues/setValues 的地址参数 = 实际地址 + 1（与 smoke_test.py 的 _START=1 一致）。
"""
import socket
import threading

from pymodbus.server import StartTcpServer
from pymodbus.datastore import (
    ModbusSequentialDataBlock,
    ModbusSlaveContext,
    ModbusServerContext,
)

HOST = "127.0.0.1"

# ---- 与六个脚本一致的线圈地址（0 基）----
ADDR_PROFVEL = 0       # QD0 / 6081h
ADDR_PROFDEC = 32      # QD1 / 6084h
ADDR_PROFACC = 64      # QD2 / 6083h
ADDR_ACTPOS = 64       # ID2 / 6064h（离散输入）
ADDR_WSTS = 48         # IW3 / 6041h（离散输入）
ADDR_ACTVEL = 0        # ID0 / 606Bh（离散输入）
ADDR_ACTTOR = 32       # IW2 / 6077h（离散输入）
ADDR_BENABLE = 320     # QX40.0
ADDR_NMODEREQ = 1600   # QD50
ADDR_POSSET = 1920     # QD60
ADDR_VELSET = 2240     # QD70
ADDR_TORSET = 2560     # QD80
ADDR_STEP = 3200       # QD100

POS_WINDOW = 2000
VEL_TOL = 3600
POS_SPEED = 2_000_000  # 模拟位置跟随速度，保证 720 万脉冲行程在 20s 超时内完成
VEL_RAMP = 7_200_000
TOR_RAMP = 20_000


def _free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind((HOST, 0))
        return s.getsockname()[1]


def _towards(current, target, max_delta):
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + (max_delta if diff > 0 else -max_delta)


class ModeSimulator:
    """六种模式共用的模拟从站；状态在测试用例之间延续，模拟连续运行。"""

    def __init__(self):
        self.host = HOST
        self.port = _free_port()
        self.coils = ModbusSequentialDataBlock(1, [False] * 5000)
        self.discrete = ModbusSequentialDataBlock(1, [False] * 5000)
        slave = ModbusSlaveContext(
            co=self.coils,
            di=self.discrete,
            hr=ModbusSequentialDataBlock(1, [0] * 100),
            ir=ModbusSequentialDataBlock(1, [0] * 100),
        )
        context = ModbusServerContext(slaves=slave, single=True)
        self._thread = threading.Thread(
            target=StartTcpServer,
            kwargs=dict(context=context, address=(self.host, self.port)),
            daemon=True,
        )
        self._thread.start()
        self._wait_ready()
        self.state = {"pos": 0, "vel": 0, "tor": 0}

    def _wait_ready(self):
        import time
        deadline = time.time() + 5
        while time.time() < deadline:
            try:
                with socket.create_connection((self.host, self.port), timeout=0.2):
                    return
            except OSError:
                time.sleep(0.02)
        raise RuntimeError("模拟从站启动失败")

    # ---- 线圈/离散输入读写辅助 ----
    def _u32(self, addr):
        vals = self.coils.getValues(addr + 1, 32)
        return sum((1 << i) for i, b in enumerate(vals) if b)

    def _i32(self, addr):
        v = self._u32(addr)
        return v - 0x1_0000_0000 if v & 0x8000_0000 else v

    def _i16(self, addr):
        vals = self.coils.getValues(addr + 1, 16)
        v = sum((1 << i) for i, b in enumerate(vals) if b)
        return v - 0x1_0000 if v & 0x8000 else v

    def _set_di_u32(self, addr, value):
        self.discrete.setValues(addr + 1, [(value >> i) & 1 for i in range(32)])

    def _set_di_u16(self, addr, value):
        self.discrete.setValues(addr + 1, [(value >> i) & 1 for i in range(16)])

    def advance(self, dt):
        """由 pytest 的假时钟在每个 time.sleep() 调用里推进 dt 秒。"""
        co = self.coils
        enabled = bool(co.getValues(ADDR_BENABLE + 1, 1)[0])
        mode_vals = co.getValues(ADDR_NMODEREQ + 1, 16)
        mode = sum((1 << i) for i, b in enumerate(mode_vals) if b)
        pos_target = self._i32(ADDR_POSSET)
        vel_target = self._i32(ADDR_VELSET)
        tor_target = self._i16(ADDR_TORSET)
        st = self.state

        if not enabled:
            st["vel"] = 0
            st["tor"] = 0
        else:
            if mode in (3, 9):  # PV / CSV
                st["vel"] = _towards(st["vel"], vel_target, int(VEL_RAMP * dt))
            if mode in (1, 8):  # PP / CSP
                old_pos = st["pos"]
                st["pos"] = _towards(st["pos"], pos_target, int(POS_SPEED * dt))
                # 位置模式速度反馈 = 位置实际变化率；到位后位置不变，速度自然归零
                # （必需：否则 CSP 的速度归零判据会读到上一次速度测试的残留值）
                st["vel"] = int((st["pos"] - old_pos) / dt) if dt > 0 else 0
            if mode in (4, 10):  # PT / CST
                st["tor"] = _towards(st["tor"], tor_target, int(TOR_RAMP * dt))

        # 反馈写回离散输入（低字在前，CDAB 顺序）
        self._set_di_u32(ADDR_ACTVEL, st["vel"] & 0xFFFF_FFFF)
        self._set_di_u32(ADDR_ACTPOS, st["pos"] & 0xFFFF_FFFF)
        self._set_di_u16(ADDR_ACTTOR, st["tor"] & 0xFFFF)

        if not enabled:
            reached = False
        elif mode in (1, 8):
            reached = abs(st["pos"] - pos_target) <= POS_WINDOW
        elif mode in (3, 9):
            reached = abs(st["vel"] - vel_target) <= VEL_TOL
        else:
            reached = True
        self._set_di_u16(ADDR_WSTS, 0x0400 if reached else 0x0000)
