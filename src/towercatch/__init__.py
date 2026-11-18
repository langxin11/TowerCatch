"""TowerCatch: 塔式火箭捕获动力学与柔顺控制仿真平台。"""

from __future__ import annotations

__version__ = "0.3.0"

_LAZY_MODULE_EXPORTS = {
    "SceneAssemblyConfig",
    "compose_sim_spec",
    "make_arena_spec",
    "make_booster_spec",
    "make_quadrotor_spec",
    "make_tower_spec",
}

__all__ = sorted({"__version__", *_LAZY_MODULE_EXPORTS})


def __getattr__(name: str):
    if name in _LAZY_MODULE_EXPORTS:
        from . import modules

        return getattr(modules, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
