"""Loads tools/imu.py as a module (it is a uv script, not a package)."""
import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="session")
def imu():
    return _load("imu_tool", ROOT / "tools" / "imu.py")


@pytest.fixture(scope="session")
def golden():
    return ROOT / "tests" / "data" / "golden_log.bin"


@pytest.fixture(scope="session")
def noise():
    return _load("noise_tool", ROOT / "tools" / "noise.py")


@pytest.fixture(scope="session")
def compare():
    return _load("imu_compare_tool", ROOT / "tools" / "imu_compare.py")
