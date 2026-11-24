"""YAML 配置加载、命令行覆盖与校验。

约定：所有数值参数放在 YAML（configs/*.yaml），不要写进控制代码。
字段名带单位后缀（_s, _N, _Nm, _m, _rad ...），避免单位混淆。
未知键一律报错，防止 --set 拼写错误被悄悄忽略。
"""

from __future__ import annotations

import copy
import dataclasses
import math
import types
import typing
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml


class ConfigError(ValueError):
    """配置内容非法。"""


@dataclass
class ModelCfg:
    mjcf: str = "simulation/mjcf/towercatch_minimal.xml"
    keyframe: str = "open"
    timestep_s: float | None = None


@dataclass
class ScenarioCfg:
    label: str = "m2_symmetric"
    duration_s: float = 4.0
    rocket_offset_m: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    rocket_init_vel_mps: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    slip_tolerance_m: float = 0.005
    creep_tolerance_mps: float = 0.002


@dataclass
class ContactCfg:
    mu: float | None = None
    solref: list[float] | None = None
    solimp: list[float] | None = None


@dataclass
class HoistCfg:
    enabled: bool = True
    transfer_fraction: float = 0.0
    ready_force_N: float = 40.0
    ready_hold_s: float = 0.2
    transfer_time_s: float = 1.0


@dataclass
class AdmittanceCfg:
    mass_kg: float = 5.0
    damping_Nsm: float = 100.0
    stiffness_Npm: float = 0.0
    delta_max_m: float = 0.08


@dataclass
class ControlledSlipCfg:
    slip_budget_m: float = 0.035
    arrest_vel_thr_mps: float = 0.008
    mu_assumed: float = 0.75
    hold_safety_factor: float = 1.35
    braking_gain_Ns_per_m: float = 28.0
    tangential_ratio_target: float = 0.85
    tangential_gain_N: float = 18.0
    f_min_N: float = 4.0


@dataclass
class SafetyCfg:
    force_trip_N: float = 200.0
    q_min_rad: float = -0.15
    q_max_rad: float = 0.65


@dataclass
class ForceFilterCfg:
    enabled: bool = False
    min_cutoff_hz: float = 8.0
    max_cutoff_hz: float = 60.0
    derivative_cutoff_hz: float = 10.0
    beta: float = 4.0  # Hz / (N/s)
    median3: bool = True


@dataclass
class ControllerCfg:
    type: str = "admittance"
    kp_Nm_per_rad: float = 2000.0
    kd_Nms_per_rad: float = 100.0
    lever_arm_m: float = 1.08
    torque_limit_Nm: float = 120.0
    q_open_rad: float = 0.35
    q_final_rad: float = -0.05
    start_delay_s: float = 0.2
    approach_speed_fast_radps: float = 0.6
    approach_speed_slow_radps: float = 0.1
    q_slow_rad: float = 0.08
    force_target_N: float = 60.0
    force_ramp_s: float = 0.5
    contact_threshold_N: float = 1.0
    admittance: AdmittanceCfg = field(default_factory=AdmittanceCfg)
    controlled_slip: ControlledSlipCfg = field(default_factory=ControlledSlipCfg)
    safety: SafetyCfg = field(default_factory=SafetyCfg)
    force_filter: ForceFilterCfg = field(default_factory=ForceFilterCfg)


@dataclass
class PreflightCfg:
    safety_factor: float = 1.5
    min_clearance_mm: float = 1.0
    min_open_clearance_mm: float = 100.0
    pad_margin_mm: float = 100.0
    min_slip_allowance_m: float = 0.5
    max_impact_speed_mps: float = 0.3


@dataclass
class Config:
    model: ModelCfg = field(default_factory=ModelCfg)
    scenario: ScenarioCfg = field(default_factory=ScenarioCfg)
    contact: ContactCfg = field(default_factory=ContactCfg)
    hoist: HoistCfg = field(default_factory=HoistCfg)
    controller: ControllerCfg = field(default_factory=ControllerCfg)
    preflight: PreflightCfg = field(default_factory=PreflightCfg)

    def to_dict(self) -> dict[str, Any]:
        return dataclasses.asdict(self)


# --------------------------------------------------------------------------- 路径


def project_root() -> Path:
    """向上查找含 pyproject.toml 的目录；找不到则用当前目录。"""
    for parent in Path(__file__).resolve().parents:
        if (parent / "pyproject.toml").exists():
            return parent
    return Path.cwd()


def resolve_path(p: str | Path) -> Path:
    """相对路径优先按当前目录解析，其次按项目根目录解析。"""
    p = Path(p)
    if p.is_absolute() or p.exists():
        return p
    return project_root() / p


# --------------------------------------------------------------------------- 构建


def _coerce(value: Any, hint: Any, path: str) -> Any:
    if dataclasses.is_dataclass(hint):
        if not isinstance(value, dict):
            raise ConfigError(f"{path}: 需要映射(dict)，得到 {type(value).__name__}")
        return _build(hint, value, path)
    origin = typing.get_origin(hint)
    args = typing.get_args(hint)
    if origin in (typing.Union, types.UnionType):
        if value is None and type(None) in args:
            return None
        inner = [a for a in args if a is not type(None)]
        return _coerce(value, inner[0], path)
    if origin is list:
        if not isinstance(value, (list, tuple)):
            raise ConfigError(f"{path}: 需要列表，得到 {value!r}")
        return [_coerce(v, args[0], f"{path}[{i}]") for i, v in enumerate(value)]
    if hint is bool:
        if not isinstance(value, bool):
            raise ConfigError(f"{path}: 需要 true/false，得到 {value!r}")
        return value
    if hint is float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ConfigError(f"{path}: 需要数值，得到 {value!r}")
        return float(value)
    if hint is int:
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigError(f"{path}: 需要整数，得到 {value!r}")
        return value
    if hint is str:
        if not isinstance(value, str):
            raise ConfigError(f"{path}: 需要字符串，得到 {value!r}")
        return value
    return value


def _build(cls: type, data: dict[str, Any], path: str = "") -> Any:
    hints = typing.get_type_hints(cls)
    names = {f.name for f in dataclasses.fields(cls)}
    unknown = set(data) - names
    if unknown:
        where = path or "<root>"
        raise ConfigError(f"{where}: 未知配置项 {sorted(unknown)}；可用项: {sorted(names)}")
    kwargs = {}
    for name, value in data.items():
        sub = f"{path}.{name}" if path else name
        kwargs[name] = _coerce(value, hints[name], sub)
    return cls(**kwargs)


# --------------------------------------------------------------------------- 覆盖


def parse_override(item: str) -> tuple[list[str], Any]:
    """解析 'a.b.c=value'；value 按 YAML 解析（支持数字、列表、null、true）。"""
    if "=" not in item:
        raise ConfigError(f"覆盖项应为 key=value，得到 {item!r}")
    key, _, raw = item.partition("=")
    keys = [k for k in key.strip().split(".") if k]
    if not keys:
        raise ConfigError(f"覆盖项缺少键名: {item!r}")
    try:
        value = yaml.safe_load(raw)
    except yaml.YAMLError as exc:
        raise ConfigError(f"无法解析覆盖值 {raw!r}: {exc}") from exc
    if isinstance(value, str):  # PyYAML 把 1e-3 当字符串，这里补救
        try:
            value = float(value)
        except ValueError:
            pass
    return keys, value


def apply_overrides(raw: dict[str, Any], items: list[str] | tuple[str, ...]) -> dict[str, Any]:
    out = copy.deepcopy(raw)
    for item in items:
        keys, value = parse_override(item)
        node = out
        for k in keys[:-1]:
            nxt = node.get(k)
            if nxt is None:
                nxt = node[k] = {}
            if not isinstance(nxt, dict):
                raise ConfigError(f"覆盖项 {item!r}: {k!r} 不是配置分组")
            node = nxt
        node[keys[-1]] = value
    return out


# --------------------------------------------------------------------------- 校验


def validate(cfg: Config) -> None:
    c, h, s = cfg.controller, cfg.hoist, cfg.scenario
    f = c.force_filter
    if (not all(math.isfinite(v) for v in (f.min_cutoff_hz, f.max_cutoff_hz, f.derivative_cutoff_hz, f.beta))
            or f.min_cutoff_hz <= 0 or f.max_cutoff_hz < f.min_cutoff_hz
            or f.derivative_cutoff_hz <= 0 or f.beta < 0):
        raise ConfigError("controller.force_filter 要求截止频率和 beta 均为有限数，"
                          "0 < min_cutoff_hz <= max_cutoff_hz，derivative_cutoff_hz > 0，beta >= 0")
    if c.type not in ("position", "admittance", "controlled_slip"):
        raise ConfigError(f"controller.type 必须是 position、admittance 或 controlled_slip，得到 {c.type!r}")
    cs = c.controlled_slip
    for name, value in dataclasses.asdict(cs).items():
        if not math.isfinite(value):
            raise ConfigError(f"controller.controlled_slip.{name} 必须为有限数")
    for name in ("slip_budget_m", "arrest_vel_thr_mps", "mu_assumed"):
        if getattr(cs, name) <= 0:
            raise ConfigError(f"controller.controlled_slip.{name} 必须 > 0")
    if cs.hold_safety_factor < 1.0:
        raise ConfigError("controller.controlled_slip.hold_safety_factor 必须 >= 1.0")
    if not 0 < cs.tangential_ratio_target <= 1.0:
        raise ConfigError("controller.controlled_slip.tangential_ratio_target 必须在 (0, 1]")
    for name in ("braking_gain_Ns_per_m", "tangential_gain_N", "f_min_N"):
        if getattr(cs, name) < 0:
            raise ConfigError(f"controller.controlled_slip.{name} 必须 >= 0")
    if s.duration_s <= 0:
        raise ConfigError("scenario.duration_s 必须 > 0")
    for name in ("rocket_offset_m", "rocket_init_vel_mps"):
        if len(getattr(s, name)) != 3:
            raise ConfigError(f"scenario.{name} 需要 3 个分量 [x, y, z]")
    if not 0.0 <= h.transfer_fraction <= 1.0:
        raise ConfigError("hoist.transfer_fraction 必须在 [0, 1]")
    if h.transfer_time_s <= 0 or h.ready_hold_s < 0:
        raise ConfigError("hoist.transfer_time_s 必须 > 0，ready_hold_s 必须 >= 0")
    if c.torque_limit_Nm <= 0 or c.lever_arm_m <= 0:
        raise ConfigError("controller.torque_limit_Nm 与 lever_arm_m 必须 > 0")
    if c.kp_Nm_per_rad < 0 or c.kd_Nms_per_rad < 0:
        raise ConfigError("controller.kp/kd 不能为负")
    if c.force_ramp_s <= 0:
        raise ConfigError("controller.force_ramp_s 必须 > 0")
    if c.admittance.mass_kg <= 0 or c.admittance.damping_Nsm <= 0:
        raise ConfigError("controller.admittance.mass_kg 与 damping_Nsm 必须 > 0")
    if c.safety.q_min_rad >= c.safety.q_max_rad:
        raise ConfigError("controller.safety.q_min_rad 必须小于 q_max_rad")
    if not c.safety.q_min_rad <= c.q_final_rad <= c.q_open_rad <= c.safety.q_max_rad:
        raise ConfigError("需要 safety.q_min <= q_final <= q_open <= safety.q_max")
    if cfg.contact.mu is not None and cfg.contact.mu <= 0:
        raise ConfigError("contact.mu 必须 > 0")
    for name, n in (("solref", 2), ("solimp", 5)):
        v = getattr(cfg.contact, name)
        if v is not None and len(v) != n:
            raise ConfigError(f"contact.{name} 需要 {n} 个数")
    if cfg.model.timestep_s is not None and cfg.model.timestep_s <= 0:
        raise ConfigError("model.timestep_s 必须 > 0")


def config_from_dict(raw: dict[str, Any]) -> Config:
    cfg = _build(Config, raw or {})
    validate(cfg)
    return cfg


def load_config(path: str | Path | None = None, overrides: list[str] | tuple[str, ...] = ()) -> Config:
    p = resolve_path(path or "configs/baseline.yaml")
    if not p.exists():
        raise ConfigError(f"找不到配置文件: {p}")
    with open(p, encoding="utf-8") as f:
        raw = yaml.safe_load(f) or {}
    if not isinstance(raw, dict):
        raise ConfigError(f"{p}: 顶层必须是映射")
    return config_from_dict(apply_overrides(raw, overrides))
