"""仿真前检查（不需要 MuJoCo）：把 docs/legacy_shell_clamp/validation_plan.md 的"阶段 0：几何和单位"
与摩擦承载条件做成可执行检查。

状态：PASS 通过；WARN 可疑但可继续；FAIL 必须先修；INFO 仅供参考。
"""

from __future__ import annotations

from dataclasses import dataclass

from . import physics as ph
from .config import Config, resolve_path
from .mjcf_info import LEFT, RIGHT, MjcfInfo, parse_mjcf

PASS, WARN, FAIL, INFO = "PASS", "WARN", "FAIL", "INFO"


@dataclass(frozen=True)
class Check:
    status: str
    name: str
    detail: str


def effective_mu(info: MjcfInfo, cfg: Config) -> float:
    """pad-火箭接触对的有效摩擦：MuJoCo 取两个 geom 的最大值，运行时覆盖会同时设置两者。"""
    return cfg.contact.mu if cfg.contact.mu is not None else info.geom_friction[0]


def run_preflight(cfg: Config, info: MjcfInfo | None = None) -> list[Check]:
    info = info or parse_mjcf(resolve_path(cfg.model.mjcf))
    pf, ctl, hoist = cfg.preflight, cfg.controller, cfg.hoist
    out: list[Check] = []
    add = lambda s, n, d: out.append(Check(s, n, d))  # noqa: E731

    center = ph.rocket_center_xy(info)
    R = info.rocket_radius
    L_arm, R_arm = info.arms[LEFT], info.arms[RIGHT]
    mu = effective_mu(info, cfg)
    W = info.rocket_weight

    # ---- 1 符号与镜像 ----------------------------------------------------
    sym_ok = (L_arm.axis_z == -R_arm.axis_z
              and abs(L_arm.root[1] + R_arm.root[1]) < 1e-9
              and abs(L_arm.pad_pos[1] + R_arm.pad_pos[1]) < 1e-9
              and abs(L_arm.root[0] - R_arm.root[0]) < 1e-9)
    add(PASS if sym_ok else WARN, "左右臂镜像",
        "关节轴相反、根部与 pad 关于 y=0 对称" if sym_ok else
        "左右臂不对称（轴、根部或 pad 位置不镜像），确认是否有意为之")
    opens = all(ph.pad_gap(a, 0.05, center, R)[0] > ph.pad_gap(a, 0.0, center, R)[0]
                for a in (L_arm, R_arm))
    add(PASS if opens else FAIL, "关节符号：q>0 为张开",
        "两臂 q 增大时间隙增大" if opens else "至少一个臂 q 增大时间隙反而减小，符号约定被破坏")

    # ---- 2 初始间隙 / 穿透 ------------------------------------------------
    for label, q in (("parallel (q=0)", 0.0), ("open", ctl.q_open_rad)):
        gaps = [ph.pad_gap(a, q, center, R)[0] for a in (L_arm, R_arm)]
        g_min = min(gaps) * 1000
        if label == "open":
            if g_min <= 0:
                add(FAIL, "张开姿态下降空间", f"张开姿态已接触/穿透（最小间隙 {g_min:.1f} mm）")
            elif g_min < pf.min_open_clearance_mm:
                add(WARN, "张开姿态下降空间",
                    f"每侧仅 {g_min:.0f} mm，小于期望 {pf.min_open_clearance_mm:.0f} mm")
            else:
                add(PASS, "张开姿态下降空间", f"每侧间隙 {g_min:.0f} mm")
        else:
            if g_min < 0:
                add(
                    FAIL,
                    f"初始穿透 {label}",
                    f"每侧穿透 {-g_min:.1f} mm（违反 docs/legacy_shell_clamp/validation_plan.md 验收条件）",
                )
            elif g_min < pf.min_clearance_mm:
                add(WARN, f"初始间隙 {label}", f"最小间隙仅 {g_min:.2f} mm")
            else:
                add(PASS, f"初始无穿透 {label}", f"每侧间隙 {g_min:.1f} mm")

    # ---- 3 接触角与指令范围 ------------------------------------------------
    q_touch = [ph.touch_angle(a, center, R) for a in (L_arm, R_arm)]
    if any(q is None for q in q_touch):
        add(FAIL, "闭合接触角", "在关节范围内找不到 pad 与圆柱的接触角（臂无法夹到火箭）")
    else:
        qt = max(q_touch)
        add(INFO, "闭合接触角", f"q_touch = {qt:.4f} rad（{qt * 57.2958:.2f}°），关节下限 "
            f"{L_arm.q_range[0]:.3f} rad")
        if ctl.q_final_rad >= qt:
            add(FAIL, "闭合指令越过接触角",
                f"q_final={ctl.q_final_rad:.3f} 未越过 q_touch={qt:.4f}，臂永远夹不到火箭")
        else:
            add(PASS, "闭合指令越过接触角", f"q_final={ctl.q_final_rad:.3f} < q_touch={qt:.4f}")
        if ctl.q_slow_rad <= qt:
            add(WARN, "慢速接近区", f"q_slow={ctl.q_slow_rad:.3f} 不高于接触角，"
                "首次接触将发生在快速接近阶段")

    # ---- 4 接触点是否落在 pad 中部 ----------------------------------------
    for arm, q, name in ((L_arm, q_touch[0], "左"), (R_arm, q_touch[1], "右")):
        if q is None:
            continue
        _, foot = ph.pad_gap(arm, q, center, R)
        x0, x1 = arm.pad_pos[0] - arm.pad_half[0], arm.pad_pos[0] + arm.pad_half[0]
        margin = min(foot - x0, x1 - foot) * 1000
        s = PASS if margin >= pf.pad_margin_mm else WARN
        add(s, f"接触点位于 pad 内（{name}）",
            f"距 pad 较近一端 {margin:.0f} mm（期望 ≥ {pf.pad_margin_mm:.0f} mm 以容纳对中偏差）")

    # ---- 5 pad 高度与火箭 ---------------------------------------------------
    pad_z = L_arm.root[2] + L_arm.pad_pos[2]
    z_lo, z_hi = info.rocket_pos[2] - info.rocket_half_height, info.rocket_pos[2] + info.rocket_half_height
    inside = z_lo + L_arm.pad_half[2] <= pad_z <= z_hi - L_arm.pad_half[2]
    add(PASS if inside else FAIL, "pad 高度在火箭壳体范围内",
        f"pad z={pad_z:.2f} m，火箭 z∈[{z_lo:.2f}, {z_hi:.2f}] m")

    # ---- 6 摩擦承载（docs/legacy_shell_clamp/workflow_and_control.md 的核心物理边界）---
    lever = ph.contact_lever(L_arm, q_touch[0] if q_touch[0] is not None else 0.0, center)
    n_max = ph.max_normal_force_from_torque(ctl.torque_limit_Nm, lever)
    add(INFO, "摩擦承载",
        f"W = m·g = {W:.1f} N，μ = {mu:.2f}；满力矩单侧最大法向力 {n_max:.0f} N → "
        f"摩擦承载上限 {ph.friction_capacity(n_max, mu):.0f} N "
        f"（安全系数 {ph.friction_capacity(n_max, mu) / W:.2f}）")
    rows = []
    for f in (0.25, 0.5, 0.75, 1.0):
        n_req = ph.required_normal_force(W, mu, f, pf.safety_factor)
        rows.append(f"f={f:.2f}: N≥{n_req:.0f} N{'' if n_req <= n_max else ' ✗超出力矩'}")
    add(INFO, f"所需法向力（安全系数 {pf.safety_factor}）", "；".join(rows))

    f_cfg = hoist.transfer_fraction
    n_req = ph.required_normal_force(W, mu, f_cfg, pf.safety_factor)
    if f_cfg == 0.0:
        add(PASS, "配置的载荷转移比例", "transfer_fraction=0：吊绳承担全部重量，不依赖摩擦承载")
    elif n_req > n_max:
        add(FAIL, "配置的载荷转移比例",
            f"transfer_fraction={f_cfg}：需要 N≥{n_req:.1f} N，但电机满力矩只能给 {n_max:.1f} N")
    elif ctl.force_target_N < n_req:
        add(WARN, "配置的载荷转移比例",
            f"transfer_fraction={f_cfg}：需要 N≥{n_req:.1f} N，目标力仅 {ctl.force_target_N:.1f} N，"
            "预期打滑；这些数值在材料试验确认 μ 之前只是占位")
    else:
        add(PASS, "配置的载荷转移比例",
            f"transfer_fraction={f_cfg}：目标力 {ctl.force_target_N:.0f} N ≥ 所需 {n_req:.0f} N")

    # ---- 7 地面托底（防止摩擦承载假阳性）-----------------------------------
    allowance = info.rocket_bottom_z - info.ground_z
    s = WARN if (f_cfg > 0 and allowance < pf.min_slip_allowance_m) else INFO
    add(s, "火箭底部离地",
        f"{allowance:.2f} m：打滑超过该距离后地面会托住火箭"
        + ("，卸载实验会出现摩擦承载假阳性" if s == WARN else "")
        + "；summary.json 中的 ground_contact 会标记此情况")

    # ---- 8 控制器与 MJCF 的一致性 -----------------------------------------
    cr = L_arm.ctrl_range
    if cr is not None:
        s = PASS if ctl.torque_limit_Nm <= min(abs(cr[0]), abs(cr[1])) else FAIL
        add(s, "力矩限幅 ≤ 电机 ctrlrange", f"控制器 {ctl.torque_limit_Nm:.0f} N·m，MJCF ±{cr[1]:.0f} N·m")
    q_lo, q_hi = L_arm.q_range
    s = PASS if (ctl.safety.q_min_rad >= q_lo - 1e-9 and ctl.safety.q_max_rad <= q_hi + 1e-9) else WARN
    add(s, "软限位在关节范围内",
        f"控制器 [{ctl.safety.q_min_rad}, {ctl.safety.q_max_rad}]，MJCF [{q_lo}, {q_hi}]")
    if abs(ctl.lever_arm_m - lever) > 0.05:
        add(WARN, "lever_arm_m 与几何一致", f"配置 {ctl.lever_arm_m:.3f} m，MJCF 几何 {lever:.3f} m")
    else:
        add(PASS, "lever_arm_m 与几何一致", f"配置 {ctl.lever_arm_m:.3f} m，MJCF 几何 {lever:.3f} m")
    key = info.keyframes.get(cfg.model.keyframe)
    if key is None:
        add(WARN, "初始关键帧", f"MJCF 中没有关键帧 {cfg.model.keyframe!r}，将使用 qpos0")
    elif abs(key[0] - ctl.q_open_rad) > 1e-6 and cfg.model.keyframe == "open":
        add(WARN, "初始关键帧与 q_open 一致", f"关键帧 q={key[0]}，控制器 q_open={ctl.q_open_rad}")

    # ---- 目标力可达性 / 吊绳卸载能否触发（参数互相矛盾会让实验静默无效）-----------
    n_cmd = ctl.force_target_N
    if n_cmd * lever > ctl.torque_limit_Nm:
        add(FAIL, "目标力在力矩能力内",
            f"目标 {n_cmd:.0f} N 需要约 {n_cmd * lever:.0f} N·m，超过限幅 {ctl.torque_limit_Nm:.0f} N·m")
    if ctl.type in ("admittance", "controlled_slip"):
        reach = ctl.kp_Nm_per_rad * ctl.admittance.delta_max_m / lever**2
        add(PASS if reach >= n_cmd else FAIL, "导纳位移限幅下目标力可达",
            f"kp·δmax/L² = {reach:.0f} N，目标 {n_cmd:.0f} N"
            + ("" if reach >= n_cmd else "；请增大 delta_max_m 或 kp，否则力永远到不了目标"))
        steady = min(n_cmd, reach)
    else:
        steady = (ctl.kp_Nm_per_rad * (min(q_touch[0], q_touch[1]) - ctl.q_final_rad) / lever
                  if None not in q_touch else 0.0)
        add(INFO, "位置闭合的稳态夹持力估计",
            f"≈ kp·(q_touch - q_final)/L = {steady:.0f} N（假设接触刚度远大于 kp/L²）")
    if hoist.enabled and hoist.transfer_fraction > 0:
        if steady < hoist.ready_force_N:
            add(FAIL, "吊绳卸载能否触发",
                f"稳态夹持力约 {steady:.0f} N < ready_force_N={hoist.ready_force_N:.0f} N，"
                "吊绳永远不会开始卸载")
        else:
            add(PASS, "吊绳卸载能否触发",
                f"稳态夹持力约 {steady:.0f} N ≥ ready_force_N={hoist.ready_force_N:.0f} N")

    v_imp = ctl.approach_speed_slow_radps * lever
    add(PASS if v_imp <= pf.max_impact_speed_mps else WARN, "慢速接近的 pad 线速度",
        f"{v_imp:.3f} m/s（上限 {pf.max_impact_speed_mps} m/s）")

    # ---- 9 数值设置 --------------------------------------------------------
    dt = cfg.model.timestep_s or info.timestep
    solref = cfg.contact.solref or list(info.geom_solref)
    if solref[0] > 0:
        s = PASS if solref[0] >= 2 * dt else WARN
        add(s, "solref 时间常数 ≥ 2·timestep",
            f"timeconst={solref[0]} s，timestep={dt} s（MuJoCo 建议至少 2 倍，否则接触会被钳位）")

    ixx = info.rocket_mass * (3 * R**2 + (2 * info.rocket_half_height) ** 2) / 12
    izz = info.rocket_mass * R**2 / 2
    ok = abs(info.rocket_inertia[0] - ixx) / ixx < 0.03 and abs(info.rocket_inertia[2] - izz) / izz < 0.03
    add(PASS if ok else WARN, "火箭转动惯量与实心圆柱一致",
        f"MJCF {info.rocket_inertia[0]:.3f}/{info.rocket_inertia[2]:.3f}，"
        f"实心圆柱 {ixx:.3f}/{izz:.3f} kg·m²（若有意设置空心壳体可忽略）")
    return out


def format_report(checks: list[Check]) -> str:
    width = max(len(c.name) for c in checks)
    lines = [f"[{c.status:4}] {c.name:<{width}}  {c.detail}" for c in checks]
    n = {s: sum(c.status == s for c in checks) for s in (PASS, WARN, FAIL)}
    lines.append(f"\n合计: {n[PASS]} PASS, {n[WARN]} WARN, {n[FAIL]} FAIL")
    return "\n".join(lines)


def has_failures(checks: list[Check]) -> bool:
    return any(c.status == FAIL for c in checks)
