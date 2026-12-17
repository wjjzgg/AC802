from pymodbus.client import ModbusTcpClient

client = ModbusTcpClient('192.168.1.88', port=502)  # 注意：不是 localhost
print(client.connect())  # 设备在线且端口开放才会 True
client.close()

'''
检查pymodbus库是否安装完毕
'''