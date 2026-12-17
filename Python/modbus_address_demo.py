"""

表中「Modbus 地址」列已经是 0 基协议地址（0x0000~0xFFFF），直接使用：
  QX0.0~QX8191.7  线圈          read_coils / write_coil(s)         FC01/05/15
  IX0.0~IX8191.7  离散量输入    read_discrete_inputs               FC02
  MW0~MW65535     保持寄存器    read_holding_registers / write_*  FC03/06/16

位地址换算：QX字节.位 -> 字节*8 + 位（QX10.3 -> 83）
32 位数据：REAL/DINT 占两个连续 MW，读 2 个寄存器再解码。

运行：
  python modbus_address_demo.py --host 192.168.1.88
  python modbus_address_demo.py --local
"""

from __future__ import annotations

import argparse

from modbus_tcp_tool.client import ModbusError, ModbusTCPClient
from modbus_tcp_tool.utils import (
    coil_to_qx,
    float32_to_registers,
    qx_to_coil,
    registers_to_float32,
)


def main() -> None:
    parser = argparse.ArgumentParser(description="AM/AC 系列 Modbus 地址读写示例")
    parser.add_argument("--host", default="192.168.1.88")
    parser.add_argument("--port", type=int, default=502)
    parser.add_argument("--unit", type=int, default=1)
    parser.add_argument("--local", action="store_true", help="启动本地模拟器自测")
    args = parser.parse_args()

    host, port = args.host, args.port
    if args.local:
        from smoke_test import start_server

        start_server()
        host, port = "127.0.0.1", 5020

    with ModbusTCPClient(host=host, port=port, unit_id=args.unit) as client:
        # 1) 线圈 QX：QX10.3 -> 10*8+3 = 83 (0x0053)
        addr = qx_to_coil(10, 3)
        print(f"[QX] QX10.3 -> Modbus 线圈地址 {addr} (0x{addr:04X})")
        print("  读:", client.read_coils(addr, 1)[0])
        client.write_coil(addr, True)
        print("  写 True 后回读:", client.read_coils(addr, 1)[0])
        print("  批量读 QX0.0~QX0.7:", client.read_coils(0, 8))
        client.write_coils(0, [True, False, True, False, True, False, True, False])
        print("  批量写后回读:", client.read_coils(0, 8))
        print("  反向换算:", coil_to_qx(addr))

        # 1b) QD 双字输出：QD50 = QX200.0 起，起始线圈地址 50*32 = 1600
        #     Q 区在 Modbus 是线圈区，必须用 write_coils（FC15）一次写 32 位
        #     本地模拟器只有 100 个线圈，故 --local 时改用 QD2（地址 64）
        qd_num = 2 if args.local else 50
        qd_start = qd_num * 32
        print(f"[QD] QD{qd_num} -> 起始线圈地址 {qd_start} (0x{qd_start:04X})，共 32 位")
        client.write_qd(qd_num, 1000)      # 封装好的便捷方法
        print(f"  写 QD{qd_num}=1000, 回读:", client.read_qd(qd_num))

        # 2) 离散输入 IX：只读，IX2.5 -> 21
        ix_addr = qx_to_coil(2, 5)
        print(f"[IX] IX2.5 -> Modbus 离散输入地址 {ix_addr}")
        try:
            print("  读 FC02:", client.read_discrete_inputs(ix_addr, 1)[0])
        except ModbusError as exc:
            # 部分厂商把 IX 也映射在线圈区，此时用 FC01 读同一地址
            print(f"  FC02 失败({exc})，改用 FC01:", client.read_coils(ix_addr, 1)[0])

        # 3) 保持寄存器 MW：MW10 -> 地址 10（真实 PLC 可改成任意 MWn）
        client.write_register(10, 1234)
        print("[MW] MW10 =", client.read_holding_registers(10, 1)[0])
        client.write_registers(11, [10, 20, 30])
        print("  MW11~MW13 =", client.read_holding_registers(11, 3))

        # 4) 32 位浮点数占两个 MW：MW20~MW21
        client.write_registers(20, float32_to_registers(36.75))
        print("  MW20~21 按 float32 解析 =",
              registers_to_float32(client.read_holding_registers(20, 2)))


if __name__ == "__main__":
    main()
