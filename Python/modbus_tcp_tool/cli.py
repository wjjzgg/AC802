"""命令行入口。

示例：
  python -m modbus_tcp_tool.cli info
  python -m modbus_tcp_tool.cli read --type holding --address 0 --count 2
  python -m modbus_tcp_tool.cli read --type input --address 0 --count 2 --as float32
  python -m modbus_tcp_tool.cli write --type register --address 0 --value 100
  python -m modbus_tcp_tool.cli write --type coil --address 0 --value 1
  python -m modbus_tcp_tool.cli write --type registers --address 0 --values 1 2 3
  python -m modbus_tcp_tool.cli decode --raw 17104 24576 --as float32
"""

from __future__ import annotations

import argparse
import logging
import sys
from typing import List

from . import config, utils
from .client import ModbusError, ModbusTCPClient


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="modbus_tcp_tool",
        description="基于 pymodbus 的 Modbus TCP 参数读写工具",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--host", default=config.HOST, help=f"设备 IP（默认 {config.HOST}）")
    parser.add_argument("--port", type=int, default=config.PORT, help=f"端口（默认 {config.PORT}）")
    parser.add_argument("--unit", type=int, default=config.UNIT_ID, help=f"从站地址（默认 {config.UNIT_ID}）")
    parser.add_argument("--timeout", type=float, default=config.TIMEOUT, help="超时秒数")
    parser.add_argument("--retries", type=int, default=config.RETRIES, help="重试次数")
    parser.add_argument("-v", "--verbose", action="store_true", help="输出调试日志")

    sub = parser.add_subparsers(dest="command", required=True)

    read = sub.add_parser("read", help="读取数据")
    read.add_argument(
        "--type", dest="data_type", required=True,
        choices=("coils", "discrete", "holding", "input"),
        help="coils=线圈, discrete=离散输入, holding=保持寄存器, input=输入寄存器",
    )
    read.add_argument("--address", type=int, required=True, help="起始地址（0 基）")
    read.add_argument("--count", type=int, default=1, help="读取数量")
    read.add_argument("--as", dest="as_type", default="raw",
                      choices=("raw", "float32", "uint32", "int32"),
                      help="寄存器数据的解析方式（仅对 holding/input 有效）")
    read.add_argument("--wordorder", choices=("big", "little"), default="big",
                      help="32 位数据的字序")

    write = sub.add_parser("write", help="写入数据")
    write.add_argument(
        "--type", dest="data_type", required=True,
        choices=("coil", "register"),
        help="coil=线圈, register=保持寄存器",
    )
    write.add_argument("--address", type=int, required=True, help="起始地址（0 基）")
    write.add_argument("--value", help="单个值：线圈 0/1，寄存器 0~65535，或浮点数（配合 --as float32）")
    write.add_argument("--values", type=int, nargs="+", help="批量写入多个值")
    write.add_argument("--as", dest="as_type", default="raw",
                       choices=("raw", "float32", "uint32"),
                       help="把 --value 解析为 32 位数据并写入两个寄存器")
    write.add_argument("--wordorder", choices=("big", "little"), default="big",
                       help="32 位寄存器值的字序")

    decode = sub.add_parser("decode", help="离线解析寄存器数值，不连接设备")
    decode.add_argument("--raw", type=int, nargs="+", required=True, help="原始寄存器值")
    decode.add_argument("--as", dest="as_type", required=True,
                        choices=("float32", "uint32", "int32"))
    decode.add_argument("--wordorder", choices=("big", "little"), default="big")

    return parser


def _parse_value(text: str, data_type: str) -> int:
    try:
        value = int(text, 0)  # 支持 0x 前缀
    except ValueError as exc:
        raise ValueError(f"非法数值: {text}") from exc
    if data_type == "coil":
        if value not in (0, 1):
            raise ValueError("线圈值只能是 0 或 1")
        return value
    if not 0 <= value <= 0xFFFF:
        raise ValueError("寄存器单值必须位于 0~65535")
    return value


def _decode(registers, as_type, wordorder):
    if as_type == "float32":
        return utils.registers_to_float32(registers, wordorder)
    if as_type == "uint32":
        return utils.registers_to_uint32(registers, wordorder)
    if as_type == "int32":
        return utils.registers_to_int32(registers, wordorder)
    return registers


def _format_registers(registers, as_type, wordorder):
    if as_type == "raw":
        return "\n".join(f"  [{i}] {r} (0x{r:04X})" for i, r in enumerate(registers))
    if len(registers) % 2 != 0:
        raise ValueError(f"--as {as_type} 需要偶数个寄存器，实际 {len(registers)} 个")
    lines = []
    for i in range(0, len(registers), 2):
        pair = registers[i:i + 2]
        lines.append(f"  [{i // 2}] {_decode(pair, as_type, wordorder)}")
    return "\n".join(lines)


def main(argv: List[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
    )

    if args.command == "decode":
        value = _decode(args.raw, args.as_type, args.wordorder)
        print(f"{args.as_type} = {value}")
        return 0

    if args.command == "info":
        print(f"目标设备 : {args.host}:{args.port}  (unit={args.unit})")
        print(f"超时/重试: {args.timeout}s / {args.retries} 次")
        return 0

    with ModbusTCPClient(
        host=args.host,
        port=args.port,
        unit_id=args.unit,
        timeout=args.timeout,
        retries=args.retries,
    ) as client:
        if args.command == "read":
            t = args.data_type
            if t == "coils":
                values = client.read_coils(args.address, args.count)
                print("\n".join(f"  [{i}] {v}" for i, v in enumerate(values)))
            elif t == "discrete":
                values = client.read_discrete_inputs(args.address, args.count)
                print("\n".join(f"  [{i}] {v}" for i, v in enumerate(values)))
            elif t == "holding":
                regs = client.read_holding_registers(args.address, args.count)
                print(_format_registers(regs, args.as_type, args.wordorder))
            else:
                regs = client.read_input_registers(args.address, args.count)
                print(_format_registers(regs, args.as_type, args.wordorder))

        elif args.command == "write":
            if args.value is None and args.values is None:
                raise ValueError("请提供 --value 或 --values")

            if args.data_type == "coil":
                raw = args.values if args.values is not None else [args.value]
                values = [_parse_value(str(v), "coil") for v in raw]
                if len(values) == 1:
                    client.write_coil(args.address, bool(values[0]))
                else:
                    client.write_coils(args.address, [bool(v) for v in values])
            else:
                # 寄存器：raw 写 16 位；float32/uint32 自动拆成两个寄存器
                if args.as_type == "float32":
                    if args.values is not None:
                        raise ValueError("--as float32 仅支持 --value 单个浮点数")
                    regs = utils.float32_to_registers(float(args.value), args.wordorder)
                elif args.as_type == "uint32":
                    if args.values is not None:
                        raise ValueError("--as uint32 仅支持 --value 单个整数")
                    # uint32 不受 16 位上限约束，单独解析
                    try:
                        number = int(str(args.value), 0)
                    except ValueError as exc:
                        raise ValueError(f"非法数值: {args.value}") from exc
                    if not 0 <= number <= 0xFFFFFFFF:
                        raise ValueError("uint32 值必须位于 0~4294967295")
                    regs = utils.uint32_to_registers(number, args.wordorder)
                else:
                    raw = args.values if args.values is not None else [args.value]
                    regs = [_parse_value(str(v), "register") for v in raw]

                if len(regs) == 1:
                    client.write_register(args.address, regs[0])
                else:
                    client.write_registers(args.address, regs)
            print("写入完成")

    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, ModbusError, OSError) as exc:
        print(f"错误: {exc}", file=sys.stderr)
        sys.exit(1)
