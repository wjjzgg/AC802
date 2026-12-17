"""Modbus TCP 客户端封装。

基于 pymodbus 3.x 同步客户端，提供：
  - 线圈 (Coils)                  读 / 写单个 / 写多个
  - 离散量输入 (Discrete Inputs)  读
  - 保持寄存器 (Holding Registers) 读 / 写单个 / 写多个
  - 输入寄存器 (Input Registers)  读
  - 自动重连 + 失败重试 + 跨 3.x 版本的从站参数兼容
"""

from __future__ import annotations

import inspect
import logging
import time
from typing import Callable, Dict, List, Sequence, TypeVar

try:
    from pymodbus.client import ModbusTcpClient
    from pymodbus.exceptions import ConnectionException, ModbusIOException
except ImportError as exc:  # pragma: no cover
    raise ImportError(
        "缺少 pymodbus，请先执行: pip install 'pymodbus>=3.0'"
    ) from exc

from . import config

logger = logging.getLogger(__name__)

T = TypeVar("T")


class ModbusError(RuntimeError):
    """Modbus 操作统一异常。"""


class ModbusTCPClient:
    """同步 Modbus TCP 客户端；非线程安全，多线程请加锁或各线程独立实例。"""

    def __init__(
        self,
        host: str = config.HOST,
        port: int = config.PORT,
        unit_id: int = config.UNIT_ID,
        timeout: float = config.TIMEOUT,
        retries: int = config.RETRIES,
        retry_delay: float = config.RETRY_DELAY,
    ) -> None:
        if not host:
            raise ValueError("host 不能为空")
        if not 0 <= unit_id <= 247:
            raise ValueError("unit_id 必须位于 0~247")
        if retries < 1:
            raise ValueError("retries 必须 >= 1")

        self.host = host
        self.port = port
        self.unit_id = unit_id
        self.timeout = timeout
        self.retries = retries
        self.retry_delay = retry_delay
        self._client = ModbusTcpClient(host=host, port=port, timeout=timeout)
        self._id_kwarg = self._detect_id_kwarg()

    def _detect_id_kwarg(self) -> str:
        """探测当前 pymodbus 版本用于从站地址的关键词名。"""
        params = inspect.signature(
            self._client.read_holding_registers
        ).parameters
        for name in ("device_id", "slave", "unit"):
            if name in params:
                return name
        return "device_id"

    def _unit(self) -> Dict[str, int]:
        """返回 {'device_id': n} 形式的从站参数。"""
        return {self._id_kwarg: self.unit_id}

    # ---------- 生命周期 ----------
    def __enter__(self) -> "ModbusTCPClient":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        self.disconnect()
        return False

    @property
    def connected(self) -> bool:
        """底层 socket 是否打开。"""
        return bool(self._client.is_socket_open())

    def connect(self) -> bool:
        """建立 TCP 连接，返回是否成功。"""
        ok = bool(self._client.connect())
        if ok:
            logger.info("已连接 Modbus 设备 %s:%s", self.host, self.port)
        else:
            logger.warning("无法连接 Modbus 设备 %s:%s", self.host, self.port)
        return ok

    def disconnect(self) -> None:
        """关闭连接。"""
        self._client.close()
        logger.info("已断开 %s:%s", self.host, self.port)

    # ---------- 内部执行 ----------
    def _call(self, fn: Callable[..., T], *args, **kwargs) -> T:
        """执行请求：断线重连 + 失败重试 + 统一异常。"""
        last_exc: BaseException | None = None
        for attempt in range(1, self.retries + 1):
            try:
                if not self.connected and not self.connect():
                    raise ConnectionException(
                        f"无法连接 {self.host}:{self.port}"
                    )

                result = fn(*args, **kwargs)
                if result is None:
                    raise ModbusError("请求返回 None（可能连接已断开）")
                if hasattr(result, "isError") and result.isError():
                    raise ModbusError(f"设备返回异常响应: {result}")
                return result
            except (ModbusIOException, ConnectionException, OSError, ModbusError) as exc:
                last_exc = exc
                logger.warning("第 %d/%d 次请求失败: %s", attempt, self.retries, exc)
                try:
                    self._client.close()
                except Exception:  # noqa: BLE001 - 清理动作不影响主流程
                    pass
                if attempt < self.retries:
                    time.sleep(self.retry_delay)

        raise ModbusError(f"请求失败（已重试 {self.retries} 次）: {last_exc}")

    @staticmethod
    def _check_count(count: int) -> None:
        if count < 1:
            raise ValueError("count 必须 >= 1")

    # ---------- 读操作 ----------
    def read_coils(self, address: int, count: int = 1) -> List[bool]:
        """读线圈 (0x01)。address 从 0 开始。"""
        self._check_count(count)
        result = self._call(
            self._client.read_coils, address, count=count, **self._unit()
        )
        return list(result.bits[:count])

    def read_discrete_inputs(self, address: int, count: int = 1) -> List[bool]:
        """读离散量输入 (0x02)。"""
        self._check_count(count)
        result = self._call(
            self._client.read_discrete_inputs, address, count=count, **self._unit()
        )
        return list(result.bits[:count])

    def read_holding_registers(self, address: int, count: int = 1) -> List[int]:
        """读保持寄存器 (0x03)。"""
        self._check_count(count)
        result = self._call(
            self._client.read_holding_registers, address, count=count, **self._unit()
        )
        return list(result.registers[:count])

    def read_input_registers(self, address: int, count: int = 1) -> List[int]:
        """读输入寄存器 (0x04)。"""
        self._check_count(count)
        result = self._call(
            self._client.read_input_registers, address, count=count, **self._unit()
        )
        return list(result.registers[:count])

    # ---------- 写操作 ----------
    def write_coil(self, address: int, value: bool) -> None:
        """写单个线圈 (0x05)。"""
        self._call(
            self._client.write_coil, address, bool(value), **self._unit()
        )
        logger.info("写线圈 %d = %s", address, bool(value))

    def write_coils(self, address: int, values: Sequence[bool]) -> None:
        """写多个线圈 (0x0F)。"""
        values = list(values)
        if not values:
            raise ValueError("values 不能为空")
        self._call(
            self._client.write_coils, address, values, **self._unit()
        )
        logger.info("写线圈 %d 起共 %d 个点", address, len(values))

    def write_register(self, address: int, value: int) -> None:
        """写单个保持寄存器 (0x06)，value 范围 0~65535。"""
        if not 0 <= value <= 0xFFFF:
            raise ValueError("寄存器值必须位于 0~65535")
        self._call(
            self._client.write_register, address, value, **self._unit()
        )
        logger.info("写寄存器 %d = %d", address, value)

    def write_registers(self, address: int, values: Sequence[int]) -> None:
        """写多个保持寄存器 (0x10)。"""
        values = list(values)
        if not values:
            raise ValueError("values 不能为空")
        if any(not 0 <= v <= 0xFFFF for v in values):
            raise ValueError("寄存器值必须全部位于 0~65535")
        self._call(
            self._client.write_registers, address, values, **self._unit()
        )
        logger.info("写寄存器 %d 起共 %d 个", address, len(values))

    # ---------- Q 区便捷方法（线圈） ----------
    def write_qd(self, dword: int, value: int, wordorder: str = "little") -> None:
        """给 QDn（Q 区双字输出）写一个 32 位整数。

        Q 区在 Modbus 中为线圈区（FC01/05/15），QDn 占 32 个位，
        起始线圈地址 = n*32。本方法用 FC15 一次写入 32 个线圈。
        """
        from .utils import qd_to_coil, uint32_to_coil_bits

        start = qd_to_coil(dword)
        self.write_coils(start, uint32_to_coil_bits(value, wordorder))
        logger.info("写 QD%d（线圈 %d 起 32 位）= %d", dword, start, value)

    def read_qd(self, dword: int, wordorder: str = "little") -> int:
        """读 QDn（Q 区双字输出）的 32 位整数值。"""
        from .utils import qd_to_coil

        start = qd_to_coil(dword)
        bits = self.read_coils(start, 32)
        low = sum(int(b) << i for i, b in enumerate(bits[:16]))
        high = sum(int(b) << i for i, b in enumerate(bits[16:]))
        if wordorder == "little":   # 低字在前（汇川默认 CDAB）
            return low | (high << 16)
        return high | (low << 16)
