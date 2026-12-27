from pathlib import Path

import pytest

from qddstop import load_scene

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def pendulum():
    return load_scene(ROOT / "examples/pendulum.json")


@pytest.fixture
def arm():
    return load_scene()
