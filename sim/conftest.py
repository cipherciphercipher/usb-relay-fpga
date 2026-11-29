import ctypes
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

RESULTS = Path(__file__).resolve().parent.parent / "build" / "results.jsonl"

# Long simulations should not get in the way of whatever else the PC is doing.
if sys.platform == "win32":
    try:
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        k32.SetPriorityClass(k32.GetCurrentProcess(), 0x00004000)   # BELOW_NORMAL
    except Exception:
        pass


def pytest_addoption(parser):
    parser.addoption("--slow", action="store_true", help="also run the long real-timing tests")


def pytest_collection_modifyitems(config, items):
    import pytest
    if config.getoption("--slow"):
        return
    skip = pytest.mark.skip(reason="needs --slow")
    for item in items:
        if "slow" in item.keywords:
            item.add_marker(skip)


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: long simulation with real-world timing")


import pytest


@pytest.fixture
def record(request):
    """Tests hand their measured numbers to record(**values); they end up in
    build/results.jsonl, which the report is written from."""
    t0 = time.time()
    rows = {}

    def rec(**kw):
        rows.update(kw)

    yield rec
    RESULTS.parent.mkdir(exist_ok=True)
    rows["test"] = request.node.name
    rows["wall_s"] = round(time.time() - t0, 1)
    rows["outcome"] = "passed" if not getattr(request.node, "rep_failed", False) else "failed"
    with open(RESULTS, "a") as f:
        f.write(json.dumps(rows) + "\n")


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    if rep.when == "call" and rep.failed:
        item.rep_failed = True
