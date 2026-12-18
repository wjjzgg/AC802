"""六种运行模式连续测试：CSV -> CST -> CSP -> PP -> PV -> PT。

运行方式（在项目根目录 modbustcp 下）：
    # 连真机，按参数指定的顺序连续跑
    python -m pytest --plc-ip 192.168.1.88 --plc-port 502

    # 无实机：内置模拟从站 + 假时钟，秒级完成全流程冒烟验证
    python -m pytest --simulate

    # 只跑某几个模式
    python -m pytest -k "PP or CSP" --simulate

每个用例：
1. 前置：读取 bEnable，必须为 False（防止带着使能切模式）；
2. 执行：runpy 跑对应 XXX.py 原脚本，捕获 stdout；
3. 断言：输出包含"脚本运行 OK"且不含"脚本运行 NG"；
4. 后置：再次读取 bEnable，必须为 False。
"""
import pytest

# 按用户指定顺序；pytest 的 parametrize 默认按列表顺序执行，不启用 xdist 即严格串行
# 脚本统一位于 ethercat_test_CDHD2S_AC08/ 子目录；conftest 用 ROOT / script_name 定位
_SCRIPT_DIR = "ethercat_test_CDHD2S_AC08/"
MODES = [
    (_SCRIPT_DIR + "test-CSV.py", "CSV"),
    (_SCRIPT_DIR + "test-CST.py", "CST"),
    (_SCRIPT_DIR + "test-CSP.py", "CSP"),
    (_SCRIPT_DIR + "test-PP.py", "PP"),
    (_SCRIPT_DIR + "test-PV.py", "PV"),
    (_SCRIPT_DIR + "test-PT.py", "PT"),
]


@pytest.mark.parametrize("script_name,mode", MODES, ids=[m for _, m in MODES])
def test_mode_sequential(run_mode, script_name, mode):
    out = run_mode(script_name)
    assert "脚本运行 OK" in out, f"{mode} 模式未通过，脚本输出如下：\n{out}"
    assert "脚本运行 NG" not in out, f"{mode} 模式输出了 NG：\n{out}"
