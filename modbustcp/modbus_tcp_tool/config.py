"""默认连接参数。

按需修改，或在运行时通过 CLI / 构造函数参数覆盖。
"""

HOST = "192.168.1.88"   # 目标设备 IP
PORT = 502              # Modbus TCP 默认端口
UNIT_ID = 1             # 从站地址（部分设备称 Slave ID / 站号）
TIMEOUT = 3.0           # 单次通信超时（秒）
RETRIES = 3             # 失败重试次数
RETRY_DELAY = 0.5       # 重试间隔（秒）
