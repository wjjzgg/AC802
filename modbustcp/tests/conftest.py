"""pytest 公共夹具：真机/模拟双模式、使能安全互锁、假时钟、脚本执行器。"""
import os
import runpy
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

import pymodbus.client as pc  # noqa: E402
from pymodbus.client import ModbusTcpClient  # noqa: E402
from simulator import ADDR_BENABLE, ModeSimulator  # noqa: E402


def pytest_addoption(parser):
    group = parser.getgroup("plc-modes")
    group.addoption("--simulate", action="store_true",
                    help="使用内置 Modbus 模拟从站运行（无需实机，假时钟压缩等待）")
    group.addoption("--plc-ip", default=os.getenv("PLC_IP", "192.168.1.88"),
                    help="真机 PLC IP（默认 192.168.1.88）")
    group.addoption("--plc-port", type=int, default=int(os.getenv("PLC_PORT", "502")),
                    help="真机 Modbus TCP 端口（默认 502）")


@pytest.fixture(scope="session")
def sim(request):
    """--simulate 时启动一个会话级模拟从站；否则返回 None。"""
    if not request.config.getoption("--simulate"):
        return None
    return ModeSimulator()


@pytest.fixture
def plc_endpoint(request, sim):
    if sim is not None:
        return sim.host, sim.port
    return (request.config.getoption("--plc-ip"),
            request.config.getoption("--plc-port"))


@pytest.fixture(autouse=True)
def enable_guard(plc_endpoint):
    """每个模式脚本前后都检查 bEnable，严禁带着使能切换到下一模式。"""
    ip, port = plc_endpoint

    def _read_enable():
        c = ModbusTcpClient(ip, port=port)
        try:
            if not c.connect():
                pytest.fail(f"无法连接 PLC {ip}:{port}，请检查电源/网线/ModbusTCP 从站")
            r = c.read_coils(ADDR_BENABLE, count=1)
            if r is None or r.isError():
                pytest.fail(f"读取 bEnable 失败: {r}")
            return bool(r.bits[0])
        finally:
            c.close()

    if _read_enable():
        pytest.fail("开始前 bEnable 已为 True：上一模式未断开使能，请先确认安全！")
    yield
    assert not _read_enable(), "脚本结束后 bEnable 仍为 True（未安全断开）"


@pytest.fixture
def run_mode(plc_endpoint, sim, monkeypatch, capsys):
    """在子进程隔离之外，以 runpy 执行模式脚本并捕获其打印结果。

    --simulate 下同时 patch ModbusTcpClient 与 time.sleep/monotonic：
    脚本不用改判定逻辑，等待时间由假时钟瞬间推进。
    """
    ip, port = plc_endpoint
    monkeypatch.setenv("PLC_IP", ip)
    monkeypatch.setenv("PLC_PORT", str(port))

    if sim is not None:
        real_client = ModbusTcpClient
        monkeypatch.setattr(pc, "ModbusTcpClient",
                            lambda *a, **k: real_client(sim.host, port=sim.port))
        clock = {"t": 0.0}

        def fake_sleep(dt):
            clock["t"] += dt
            sim.advance(dt)

        monkeypatch.setattr(time, "sleep", fake_sleep)
        monkeypatch.setattr(time, "monotonic", lambda: clock["t"])

    def _run(script_name):
        capsys.readouterr()  # 清空夹具输出
        runpy.run_path(str(ROOT / script_name), run_name="__main__")
        out = capsys.readouterr().out
        print(out)
        return out

    return _run
