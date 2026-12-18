"""寄存器与常见数据类型的转换工具。

Modbus 寄存器为 16 位无符号整数，设备常把 32 位整数 / 浮点数拆成
两个寄存器存放。本模块统一按「高字节在前」解析，并提供字序切换。
"""

from __future__ import annotations

import struct
from typing import List, Sequence


def _validate(registers: Sequence[int], expect: int = 2) -> None:
    if len(registers) != expect:
        raise ValueError(f"需要 {expect} 个寄存器，实际收到 {len(registers)} 个")
    if any(not 0 <= r <= 0xFFFF for r in registers):
        raise ValueError("寄存器值必须位于 0~65535")


def _to_bytes(registers: Sequence[int], wordorder: str) -> bytes:
    regs = list(registers)
    if wordorder not in ("big", "little"):
        raise ValueError("wordorder 只能是 'big' 或 'little'")
    if wordorder == "little":
        regs.reverse()
    return b"".join(struct.pack(">H", r) for r in regs)


def _from_bytes(data: bytes, wordorder: str) -> List[int]:
    regs = list(struct.unpack(f">{len(data) // 2}H", data))
    if wordorder == "little":
        regs.reverse()
    return regs


def registers_to_uint32(registers: Sequence[int], wordorder: str = "big") -> int:
    """两个寄存器 -> 32 位无符号整数。"""
    _validate(registers)
    return struct.unpack(">I", _to_bytes(registers, wordorder))[0]


def registers_to_int32(registers: Sequence[int], wordorder: str = "big") -> int:
    """两个寄存器 -> 32 位有符号整数。"""
    _validate(registers)
    return struct.unpack(">i", _to_bytes(registers, wordorder))[0]


def registers_to_float32(registers: Sequence[int], wordorder: str = "big") -> float:
    """两个寄存器 -> 32 位浮点数 (IEEE-754)。"""
    _validate(registers)
    return struct.unpack(">f", _to_bytes(registers, wordorder))[0]


def uint32_to_registers(value: int, wordorder: str = "big") -> List[int]:
    """32 位无符号整数 -> 两个寄存器。"""
    if not 0 <= value <= 0xFFFFFFFF:
        raise ValueError("uint32 值必须位于 0~4294967295")
    return _from_bytes(struct.pack(">I", value), wordorder)


def float32_to_registers(value: float, wordorder: str = "big") -> List[int]:
    """32 位浮点数 -> 两个寄存器。"""
    return _from_bytes(struct.pack(">f", value), wordorder)


def qx_to_coil(byte: int, bit: int) -> int:
    """QX/IX 的「字节.位」写法 -> Modbus 位地址（0 基）。

    QX0.0 -> 0, QX10.3 -> 83, QX8191.7 -> 65535
    """
    if not 0 <= byte <= 8191:
        raise ValueError("字节编号必须在 0~8191")
    if not 0 <= bit <= 7:
        raise ValueError("位编号必须在 0~7")
    return byte * 8 + bit


def coil_to_qx(address: int) -> tuple[int, int]:
    """Modbus 位地址 -> (字节编号, 位编号)。"""
    if not 0 <= address <= 0xFFFF:
        raise ValueError("位地址必须在 0~65535")
    return divmod(address, 8)


def qd_to_coil(dword: int) -> int:
    """QD（双字输出）编号 -> 起始 Modbus 线圈地址。

    一个 QD 占 4 字节 = 32 位，故起始位地址 = dword * 32。
    QD0  -> 0    (QX0.0 起)
    QD50 -> 1600 (QX200.0 起)
    """
    if dword < 0:
        raise ValueError("QD 编号不能为负")
    start = dword * 32
    if start > 0xFFFF:
        raise ValueError("QD 编号超出线圈地址范围")
    return start


def uint32_to_coil_bits(value: int, wordorder: str = "little") -> List[bool]:
    """32 位整数 -> 32 个线圈位（用于一次写满一个 QD）。

    wordorder 默认 'little'（汇川 AM/AC 默认低字在前，即 CDAB）。
    返回列表长度 32，索引 0 对应起始线圈地址的最低位。
    """
    if not 0 <= value <= 0xFFFFFFFF:
        raise ValueError("值必须位于 0~4294967295")
    regs = _from_bytes(struct.pack(">I", value), wordorder)
    bits: List[bool] = []
    for reg in regs:               # 先低字后高字（wordorder=little）
        for i in range(16):        # 每个字内 bit0 在前
            bits.append(bool((reg >> i) & 1))
    return bits
