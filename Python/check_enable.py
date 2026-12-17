"""诊断 bEnable 写入是否生效（2 秒后自动断开，确保安全）。

用法：
    .venv\Scripts\python.exe check_enable.py
可通过环境变量改目标：PLC_IP / PLC_PORT
"""
import os
import time

from pymodbus.client import ModbusTcpClient

ADDR_BENABLE = 320   # %QX40.0
ADDR_WSTS = 48       # %IW3 / 6041h 状态字

ip = os.getenv("PLC_IP", "192.168.1.88")
port = int(os.getenv("PLC_PORT", "502"))

client = ModbusTcpClient(ip, port=port)
if not client.connect():
    print(f"连接失败：{ip}:{port}")
    raise SystemExit(1)

try:
    print(f"目标 PLC = {ip}:{port}")

    r = client.read_coils(ADDR_BENABLE, count=1)
    print("使能前 bEnable =", r.bits[0] if r and not r.isError() else f"读取失败 {r}")

    r = client.write_coil(ADDR_BENABLE, True)
    print("写 bEnable=True 返回 =", r if r is not None else "None",
          "" if r is not None and not r.isError() else "（失败）")

    r = client.read_coils(ADDR_BENABLE, count=1)
    print("写入后回读 bEnable =", r.bits[0] if r and not r.isError() else f"读取失败 {r}")

    r = client.read_discrete_inputs(ADDR_WSTS, count=16)
    if r and not r.isError():
        sts = sum(int(b) << i for i, b in enumerate(r.bits[:16]))
        print(f"6041h 状态字 = 0x{sts:04X}")

    time.sleep(2)
finally:
    r = client.write_coil(ADDR_BENABLE, False)
    print("写 bEnable=False 返回 =", r if r is not None else "None")
    r = client.read_coils(ADDR_BENABLE, count=1)
    print("断开后回读 bEnable =", r.bits[0] if r and not r.isError() else f"读取失败 {r}")
    client.close()
