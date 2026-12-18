import os
import time

from pymodbus.client import ModbusTcpClient
# 公共 Modbus 读写库：地址映射、线圈/寄存器读写、数据转换、结果上报
from ac802_common import (
    Ac802IO,
    ADDR_NMODEREQ, ADDR_VELSET, ADDR_BENABLE, ADDR_ACTVEL,
    MODE_CSV, report,
)

# 建立连接（Ac802IO 只封装读写，连接生命周期仍由本脚本管理）
client = ModbusTcpClient(os.getenv("PLC_IP", "192.168.1.88"), port=int(os.getenv("PLC_PORT", "502")))
io = Ac802IO(client)

#写入参数
#1、切换模式令nModeReq=9；
#2、给定diVelSet速度值；若pnum=360000，则diVelSet=360000则运行60rpm；
#3、使能令bEnable=1；
# 地址常量、模式值、转换函数均已从 ac802_common 导入（见文件头部）
# 606Bh 速度反馈 diActVel AT %ID0 -> 离散输入地址 0（ADDR_ACTVEL）

if client.connect():
    # 4、使能后持续读取当前电机运行速度（606Bh），判断稳态是否保持目标值
    TARGET_VEL = 360000  # 目标实际速度（与 diVelSet 一致，60rpm）
    TOLERANCE_ABS = 36000  # 固定余量（±36000，约 10%）
    TOLERANCE_PCT = 0.1  # 相对余量（±10%），与固定余量取较大者
    WARMUP = 3.0  # 使能后先等待电机加速到稳态的时间（秒）；设 0 则不等待
    DURATION = 60.0  # 正式采样持续时间（秒）
    INTERVAL = 0.1  # 采样间隔（秒）
    # 最终允许偏差 = max(固定余量, |目标速度| × 相对余量)
    TOLERANCE = max(TOLERANCE_ABS, abs(TARGET_VEL) * TOLERANCE_PCT)
    # 1、写入CSV参数：nModeReq=9（CSV模式），设置模式;
    result = io.write_mode(MODE_CSV)
    report(result, "nModeReq=9（CSV模式）")

    # 2、写入CSV参数：diVelSet=360000，等价于60rpm;
    result = io.write_dint(ADDR_VELSET, 360000)
    report(result, "diVelSet=360000（60rpm）")

    # 3、写入CSV参数：bEnable=1，上使能;
    result = io.enable(True)
    report(result, "bEnable=1（上使能）")

    # 回读确认
    print("回读 nModeReq =", io.read_coil_u16(ADDR_NMODEREQ))
    print("回读 diVelSet =", io.read_coil_u32(ADDR_VELSET))
    print("回读 bEnable =", io.read_coil(ADDR_BENABLE))



    if not io.read_coil(ADDR_BENABLE):
        print("警告：bEnable 当前为 False，电机可能未使能；读速校验仅供参考")

    verdict = "NG"
    try:
        if WARMUP > 0:
            print(f"\n使能后等待 {WARMUP:.0f} 秒，让电机加速到目标速度 ...")
            time.sleep(WARMUP)

        print(f"\n开始持续读取电机实际速度（606Bh / %ID0），持续 {DURATION:.0f} 秒，"
              f"允许偏差 ±{TOLERANCE:.0f} ...")
        t0 = time.monotonic()
        samples = []      # 每次采样值
        errors = 0        # 读取异常次数
        next_report = 0.0

        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= DURATION:
                break
            try:
                samples.append(io.read_act_vel())
            except Exception as exc:
                errors += 1
                print(f"  读取异常: {exc}")
            if elapsed >= next_report:      # 每秒打印一次，避免刷屏
                last = samples[-1] if samples else "N/A"
                print(f"  [{elapsed:5.1f}s] 实际速度 = {last}")
                next_report = elapsed + 1.0
            time.sleep(INTERVAL)

        # ---- 速度判定（带余量）----
        if not samples:
            print("脚本运行 NG：未能读取到任何速度值")
        elif errors:
            print(f"脚本运行 NG：读取过程发生 {errors} 次异常")
        else:
            devs = [abs(v - TARGET_VEL) for v in samples]
            max_dev = max(devs)
            if max_dev <= TOLERANCE:
                verdict = "OK"
                print(f"脚本运行 OK：{DURATION:.0f} 秒内 {len(samples)} 次采样，"
                      f"实际速度均在 {TARGET_VEL}±{TOLERANCE:.0f} 范围内"
                      f"（最小={min(samples)}，最大={max(samples)}，最大偏差={max_dev:.0f}）")
            else:
                bad = [(i, v) for i, v in enumerate(samples) if abs(v - TARGET_VEL) > TOLERANCE]
                print(f"脚本运行 NG：{len(bad)} 次采样超出 {TARGET_VEL}±{TOLERANCE:.0f}，"
                      f"最小={min(samples)}，最大={max(samples)}，最大偏差={max_dev:.0f}，前几处={bad[:5]}")
    finally:
        # 断开使能：OK 为明确要求；NG 出于安全同样断开，避免电机继续运转
        result = io.enable(False)
        if report(result, f"判定 {verdict} 后断开 bEnable"):
            print("回读 bEnable =", io.read_coil(ADDR_BENABLE), "（应为 False）")
        client.close()

else:
    print("连接失败：请检查 PLC 电源、IP、网线及 ModbusTCP 从站是否已启用")
