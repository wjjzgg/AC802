"""端到端冒烟测试：启动本地 Modbus TCP 从站，验证读写全链路。

运行： python smoke_test.py
"""

from __future__ import annotations

import threading
import time

from pymodbus.datastore import ModbusSequentialDataBlock, ModbusServerContext
from pymodbus.server import StartTcpServer

try:  # pymodbus 3.10+
    from pymodbus.datastore import ModbusDeviceContext as _DeviceContext

    _START = 1
except ImportError:  # pymodbus 3.8/3.9
    from pymodbus.datastore import ModbusSlaveContext as _DeviceContext

    _START = 1

from modbus_tcp_tool import utils
from modbus_tcp_tool.client import ModbusTCPClient

HOST = "127.0.0.1"
PORT = 5020


def start_server() -> None:
    store = _DeviceContext(
        di=ModbusSequentialDataBlock(_START, [0] * 100),
        co=ModbusSequentialDataBlock(_START, [0] * 100),
        ir=ModbusSequentialDataBlock(_START, [7, 8] + [0] * 98),
        hr=ModbusSequentialDataBlock(_START, [100, 2, 0, 0] + [0] * 96),
    )
    context = ModbusServerContext(store, single=True)  # 兼容新旧版本参数名
    threading.Thread(
        target=StartTcpServer,
        kwargs={"context": context, "address": (HOST, PORT)},
        daemon=True,
    ).start()
    time.sleep(1.0)


def main() -> None:
    start_server()
    with ModbusTCPClient(host=HOST, port=PORT, unit_id=1, retries=2) as client:
        assert client.connected, "连接失败"

        hr = client.read_holding_registers(0, 4)
        assert hr == [100, 2, 0, 0], f"保持寄存器读取异常: {hr}"
        print("[OK] 读保持寄存器:", hr)

        ir = client.read_input_registers(0, 2)
        assert ir == [7, 8], f"输入寄存器读取异常: {ir}"
        print("[OK] 读输入寄存器:", ir)

        client.write_register(0, 123)
        assert client.read_holding_registers(0, 1) == [123], "单寄存器写入回读失败"
        print("[OK] 写单个保持寄存器")

        client.write_registers(2, [456, 789])
        assert client.read_holding_registers(2, 2) == [456, 789], "多寄存器写入回读失败"
        print("[OK] 写多个保持寄存器")

        client.write_coil(0, True)
        assert client.read_coils(0, 1) == [True], "线圈写入回读失败"
        client.write_coils(1, [True, False, True])
        assert client.read_coils(1, 3) == [True, False, True], "多线圈写入回读失败"
        print("[OK] 线圈读写")

        regs = utils.float32_to_registers(12.5)
        client.write_registers(10, regs)
        got = utils.registers_to_float32(client.read_holding_registers(10, 2))
        assert abs(got - 12.5) < 1e-6, f"浮点写入回读失败: {got}"
        print("[OK] 浮点数拆寄存器写入回读:", got)

        di = client.read_discrete_inputs(0, 4)
        assert len(di) == 4, "离散输入读取异常"
        print("[OK] 读离散输入:", di)

    print("\n全部冒烟测试通过 ✅")


if __name__ == "__main__":
    main()
