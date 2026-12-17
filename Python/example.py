"""编程方式使用示例：连接 192.168.1.88 读写参数。

按设备实际寄存器手册修改下面的地址后运行：
    python example.py
"""

from modbus_tcp_tool import HOST, ModbusTCPClient
from modbus_tcp_tool.utils import (
    registers_to_float32,
    registers_to_uint32,
    uint32_to_registers,
)

# === 按设备手册修改这些地址（均为 0 基）===
ADDR_TEMPERATURE = 0     # 保持寄存器：温度，float32，占 2 个寄存器
ADDR_MODE = 10           # 保持寄存器：运行模式，uint16
ADDR_ENABLE = 0          # 线圈：使能位
ADDR_INPUT_RAW = 0       # 输入寄存器：只读采集值


def main() -> None:
    with ModbusTCPClient(host=HOST, unit_id=1) as client:
        # 读：保持寄存器 -> 浮点数
        raw = client.read_holding_registers(ADDR_TEMPERATURE, 2)
        print("温度:", registers_to_float32(raw))

        # 读：单个寄存器 -> 整数
        mode = client.read_holding_registers(ADDR_MODE, 1)[0]
        print("运行模式:", mode)

        # 读：输入寄存器（只读）
        print("采集值:", client.read_input_registers(ADDR_INPUT_RAW, 2))

        # 写：线圈
        client.write_coil(ADDR_ENABLE, True)

        # 写：单个保持寄存器
        client.write_register(ADDR_MODE, 3)

        # 写：32 位整数自动拆成两个寄存器
        client.write_registers(ADDR_MODE, uint32_to_registers(1000))

        # 回读确认
        print("回读模式:", registers_to_uint32(
            client.read_holding_registers(ADDR_MODE, 2)
        ))


if __name__ == "__main__":
    main()
