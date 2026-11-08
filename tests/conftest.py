import pytest

from towercatch.config import load_config, resolve_path
from towercatch.mjcf_info import parse_mjcf


@pytest.fixture
def cfg():
    return load_config("configs/baseline.yaml")


@pytest.fixture
def info(cfg):
    return parse_mjcf(resolve_path(cfg.model.mjcf))
