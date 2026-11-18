"""Standalone free-flight quadrotor benchmark suite supporting bare-drone and booster payloads."""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np
import pandas as pd

from .._maniplot import DEFAULT_PRESET
from .controller import DisturbanceCompensator, FlightControllerSpec, desired_attitude_and_control
from .dynamics import (
    BOOSTER_MASS,
    DRONE_MASS,
    ROTOR_DRAG_COEFF,
    apply_rotor_drag,
    booster_dof_adr,
    craft_kinematics_params,
    make_free_flight_model,
)
from .plot import ACTUAL_MASS_MISMATCH_LOAD_N, plot_drone_benchmarks, plot_payload_comparison
from .trajectories import lemniscate_3d, min_snap

APPROACH_START = np.array([1.65, 0.22, 4.3875])
APPROACH_GOAL = np.array([0.0, 0.0, 2.4075])
BARE_MISMATCH_LOAD_N = -0.15 * DRONE_MASS * 9.81

__all__ = [
    "APPROACH_GOAL",
    "APPROACH_START",
    "BARE_MISMATCH_LOAD_N",
    "DRONE_BENCHMARKS",
    "build_drone_benchmarks",
    "run_drone_benchmarks",
    "run_flight_case",
    "wind_wrench",
]


def build_drone_benchmarks(payload_mode: str = "with-booster") -> list[dict]:
    """Return the 7-case benchmark suite for 'with-booster' (16 kg) or 'bare-drone' (4 kg)."""
    if payload_mode not in ("with-booster", "bare-drone"):
        raise ValueError(f"Unsupported payload_mode: {payload_mode!r}")
    with_booster = payload_mode == "with-booster"
    tag = "携箭组合体" if with_booster else "裸四旋翼(无箭体)"
    actual_b = BOOSTER_MASS
    dist_b = 13.8 if with_booster else BOOSTER_MASS
    actual_d = DRONE_MASS
    dist_d = round(1.15 * DRONE_MASS, 4) if not with_booster else DRONE_MASS
    dist_note = "阵风+质量+15%"
    assumed_b = BOOSTER_MASS if with_booster else None
    assumed_d = DRONE_MASS if not with_booster else None

    def make_spec(
        *,
        use_attitude_ff: bool = True,
        drag_ff_coeff: float = ROTOR_DRAG_COEFF,
        compensator: str = "none",
        disturbed: bool = False,
    ) -> FlightControllerSpec:
        return FlightControllerSpec(
            use_attitude_ff=use_attitude_ff,
            drag_ff_coeff=drag_ff_coeff,
            assumed_booster_mass=assumed_b if disturbed else None,
            compensator=compensator,
            with_booster=with_booster,
            assumed_drone_mass=assumed_d if disturbed else None,
        )

    return [
        {
            "id": "Case_1_Nominal_QuasiStatic",
            "group": "nominal",
            "payload_mode": payload_mode,
            "with_booster": with_booster,
            "desc": f"{tag}名义三维 8 字：准静态 SE(3) 基线 (无微分平坦与阻力前馈)",
            "traj_kind": "lemniscate",
            "duration_s": 15.0,
            "start_pos": (0.0, 0.0, 2.5),
            "actual_booster_mass_kg": actual_b,
            "actual_drone_mass_kg": actual_d,
            "wind": False,
            "spec": make_spec(use_attitude_ff=False, drag_ff_coeff=0.0),
        },
        {
            "id": "Case_2_Nominal_FlatSE3",
            "group": "nominal",
            "payload_mode": payload_mode,
            "with_booster": with_booster,
            "desc": f"{tag}名义三维 8 字：无阻平坦 SE(3) (开启微分平坦前馈，关闭阻力补偿)",
            "traj_kind": "lemniscate",
            "duration_s": 15.0,
            "start_pos": (0.0, 0.0, 2.5),
            "actual_booster_mass_kg": actual_b,
            "actual_drone_mass_kg": actual_d,
            "wind": False,
            "spec": make_spec(use_attitude_ff=True, drag_ff_coeff=0.0),
        },
        {
            "id": "Case_3_Nominal_DragFlatSE3",
            "group": "nominal",
            "payload_mode": payload_mode,
            "with_booster": with_booster,
            "desc": f"{tag}名义三维 8 字：计阻平坦 SE(3) (计及旋翼阻力的微分平坦 SE(3))",
            "traj_kind": "lemniscate",
            "duration_s": 15.0,
            "start_pos": (0.0, 0.0, 2.5),
            "actual_booster_mass_kg": actual_b,
            "actual_drone_mass_kg": actual_d,
            "wind": False,
            "spec": make_spec(use_attitude_ff=True, drag_ff_coeff=ROTOR_DRAG_COEFF),
        },
        {
            "id": "Case_4_Nominal_ApproachHover",
            "group": "nominal",
            "payload_mode": payload_mode,
            "with_booster": with_booster,
            "desc": f"{tag}名义斜向进近急停悬停 (5.6 s Minimum-Snap + 2.4 s 悬停保位)",
            "traj_kind": "approach",
            "duration_s": 8.0,
            "start_pos": tuple(APPROACH_START.tolist()),
            "actual_booster_mass_kg": actual_b,
            "actual_drone_mass_kg": actual_d,
            "wind": False,
            "spec": make_spec(use_attitude_ff=True, drag_ff_coeff=ROTOR_DRAG_COEFF),
        },
        {
            "id": "Case_5_Disturbed_DragFlatSE3",
            "group": "disturbed",
            "payload_mode": payload_mode,
            "with_booster": with_booster,
            "desc": f"{tag}受扰三维 8 字 ({dist_note})：名义计阻平坦 SE(3) (无抗扰补偿)",
            "traj_kind": "lemniscate",
            "duration_s": 15.0,
            "start_pos": (0.0, 0.0, 2.5),
            "actual_booster_mass_kg": dist_b,
            "actual_drone_mass_kg": dist_d,
            "wind": True,
            "spec": make_spec(compensator="none", disturbed=True),
        },
        {
            "id": "Case_6_Disturbed_AdaptiveSE3",
            "group": "disturbed",
            "payload_mode": payload_mode,
            "with_booster": with_booster,
            "desc": f"{tag}受扰三维 8 字 ({dist_note})：几何自适应 SE(3) (Goodarzi 2015)",
            "traj_kind": "lemniscate",
            "duration_s": 15.0,
            "start_pos": (0.0, 0.0, 2.5),
            "actual_booster_mass_kg": dist_b,
            "actual_drone_mass_kg": dist_d,
            "wind": True,
            "spec": make_spec(compensator="adaptive", disturbed=True),
        },
        {
            "id": "Case_7_Disturbed_DOB_SE3",
            "group": "disturbed",
            "payload_mode": payload_mode,
            "with_booster": with_booster,
            "desc": f"{tag}受扰三维 8 字 ({dist_note})：动量扰动观测 SE(3) (Momentum DOB)",
            "traj_kind": "lemniscate",
            "duration_s": 15.0,
            "start_pos": (0.0, 0.0, 2.5),
            "actual_booster_mass_kg": dist_b,
            "actual_drone_mass_kg": dist_d,
            "wind": True,
            "spec": make_spec(compensator="dob", disturbed=True),
        },
    ]


DRONE_BENCHMARKS: list[dict] = build_drone_benchmarks("with-booster")


def _case_reference(
    case: dict, t: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    if case["traj_kind"] == "lemniscate":
        return lemniscate_3d(t, duration=case["duration_s"], center=case["start_pos"])
    profile = min_snap(t, 5.6)[:, None] * (APPROACH_GOAL - APPROACH_START)
    return (
        APPROACH_START + profile[0],
        profile[1],
        profile[2],
        profile[3],
        profile[4],
    )


def wind_wrench(t: float) -> tuple[np.ndarray, np.ndarray]:
    """Return time-varying lateral crosswind force and aerodynamic pitch/roll torque."""
    force = np.array([-3.0 - 1.5 * np.sin(1.4 * t), 2.0 + 1.2 * np.cos(1.0 * t), 0.0])
    torque = np.array([0.6 * np.sin(1.2 * t), -0.9 * np.cos(0.8 * t), 0.0])
    return force, torque


def run_flight_case(case: dict, out_dir: Path, dt: float = 0.001) -> tuple[pd.DataFrame, dict]:
    """Run one free-flight benchmark case and export trajectory CSV + summary JSON."""
    case_dir = Path(out_dir) / case["id"]
    case_dir.mkdir(parents=True, exist_ok=True)
    with_booster = bool(case.get("with_booster", True))
    actual_booster_mass = float(case.get("actual_booster_mass_kg", BOOSTER_MASS))
    actual_drone_mass = float(case.get("actual_drone_mass_kg", DRONE_MASS))
    xml = make_free_flight_model(
        dt=dt,
        booster_mass=actual_booster_mass,
        start_pos=case["start_pos"],
        with_booster=with_booster,
        drone_mass=actual_drone_mass,
    )
    xml_path = case_dir / "flight.xml"
    xml_path.write_text(xml, encoding="utf-8")
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    root_id, has_booster, mass, inertia, offset = craft_kinematics_params(model)
    dof = booster_dof_adr(model, root_id)
    spec: FlightControllerSpec = case["spec"]
    compensator = DisturbanceCompensator(spec.compensator)

    rows = []
    steps = round(case["duration_s"] / dt)
    for step in range(steps + 1):
        t = step * dt
        data.qfrc_applied[:] = 0.0
        mujoco.mj_forward(model, data)
        rot = data.xmat[root_id].reshape(3, 3)
        com_pos = data.xpos[root_id] + rot @ offset - offset
        com_vel = data.qvel[dof : dof + 3] + rot @ np.cross(data.qvel[dof + 3 : dof + 6], offset)
        extra_f, extra_tau = wind_wrench(t) if case["wind"] else (None, None)
        apply_rotor_drag(
            model,
            data,
            root_id,
            mass,
            com_vel,
            ROTOR_DRAG_COEFF,
            extra_force=extra_f,
            extra_torque=extra_tau,
        )
        target, vel_ref, acc_ref, jerk_ref, snap_ref = _case_reference(case, t)
        thrusts, desired_rot = desired_attitude_and_control(
            data,
            root_id,
            mass,
            inertia,
            target,
            vel_ref,
            acc_ref,
            jerk_ref,
            snap_ref,
            model=model,
            spec=spec,
            dt=0.0 if step == 0 else dt,
            compensator=compensator,
        )
        data.ctrl[:] = thrusts
        mujoco.mj_forward(model, data)

        pos_err_mm = float(np.linalg.norm(com_pos - target) * 1000.0)
        rot_trace = float(np.clip(0.5 * (np.trace(desired_rot.T @ rot) - 1.0), -1.0, 1.0))
        att_err_deg = float(np.rad2deg(np.arccos(rot_trace)))
        tilt_deg = float(np.rad2deg(np.arccos(np.clip(rot[2, 2], -1.0, 1.0))))
        rows.append(
            [
                t,
                *data.xpos[root_id],
                *data.xquat[root_id],
                *com_pos,
                *target,
                pos_err_mm,
                att_err_deg,
                tilt_deg,
                float(np.sum(thrusts)),
                float(np.max(thrusts)),
                *thrusts,
                *compensator.force_hat,
            ]
        )
        if step < steps:
            mujoco.mj_step(model, data)

    columns = (
        "t rocket_x rocket_y rocket_z rocket_qw rocket_qx rocket_qy rocket_qz "
        "com_x com_y com_z ref_x ref_y ref_z pos_error_mm att_error_deg tilt_deg "
        "total_thrust_N max_rotor_N rotor_1_N rotor_2_N rotor_3_N rotor_4_N "
        "est_df_x_N est_df_y_N est_df_z_N"
    ).split()
    df = pd.DataFrame(rows, columns=columns)
    df.to_csv(case_dir / "trajectory.csv", index=False)

    if has_booster:
        assumed_b = (
            spec.assumed_booster_mass
            if spec.assumed_booster_mass is not None
            else actual_booster_mass
        )
    else:
        assumed_b = 0.0
    assumed_d = spec.assumed_drone_mass if spec.assumed_drone_mass is not None else actual_drone_mass
    payload_mode = case.get("payload_mode", "with-booster" if has_booster else "bare-drone")
    tail = df["pos_error_mm"].iloc[len(df) // 5 :]
    summary = {
        "id": case["id"],
        "group": case["group"],
        "payload_mode": payload_mode,
        "with_booster": has_booster,
        "desc": case["desc"],
        "traj_kind": case["traj_kind"],
        "duration_s": float(case["duration_s"]),
        "dt_s": float(dt),
        "actual_mass_kg": float(mass),
        "assumed_booster_mass_kg": float(assumed_b),
        "assumed_drone_mass_kg": float(assumed_d),
        "use_attitude_ff": spec.use_attitude_ff,
        "drag_ff_coeff_inv_s": float(spec.drag_ff_coeff),
        "compensator": spec.compensator,
        "wind_enabled": bool(case["wind"]),
        "pos_rmse_mm": float(np.sqrt(np.mean(df["pos_error_mm"] ** 2))),
        "tail_pos_rmse_mm": float(np.sqrt(np.mean(tail**2))),
        "max_pos_error_mm": float(df["pos_error_mm"].max()),
        "terminal_pos_error_mm": float(df["pos_error_mm"].iloc[-1]),
        "att_rmse_deg": float(np.sqrt(np.mean(df["att_error_deg"] ** 2))),
        "max_att_error_deg": float(df["att_error_deg"].max()),
        "max_tilt_deg": float(df["tilt_deg"].max()),
        "peak_rotor_thrust_N": float(df["max_rotor_N"].max()),
        "saturated": bool(df["max_rotor_N"].max() >= 64.99),
        "final_est_df_z_N": float(df["est_df_z_N"].iloc[-1]),
    }
    (case_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return df, summary


def _to_markdown_table(rows: list[dict]) -> str:
    table = pd.DataFrame(rows)
    headers = list(table.columns)
    lines = [
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join(["---"] * len(headers)) + " |",
    ]
    for _, row in table.iterrows():
        lines.append("| " + " | ".join(str(row[h]) for h in headers) + " |")
    return "\n".join(lines)


def _format_rows(summaries: list[dict]) -> list[dict]:
    return [
        {
            "构型": "携箭 16 kg" if s["with_booster"] else "裸机 4 kg",
            "工况": s["id"],
            "说明": s["desc"],
            "位置RMSE [mm]": round(s["pos_rmse_mm"], 2),
            "稳态RMSE [mm]": round(s["tail_pos_rmse_mm"], 2),
            "最大位置误差 [mm]": round(s["max_pos_error_mm"], 2),
            "终值误差 [mm]": round(s["terminal_pos_error_mm"], 2),
            "最大姿态误差 [°]": round(s["max_att_error_deg"], 3),
            "最大体倾角 [°]": round(s["max_tilt_deg"], 2),
            "峰值单桨推力 [N]": round(s["peak_rotor_thrust_N"], 2),
        }
        for s in summaries
    ]


def _run_single_payload_suite(
    payload_mode: str,
    out_dir: Path,
    dt: float,
    *,
    make_plot: bool,
    preset: str,
    render_scenes: bool,
    glb: Path | None,
    font: str | None,
) -> tuple[dict[str, pd.DataFrame], list[dict], pd.DataFrame, list[Path]]:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    case_frames: dict[str, pd.DataFrame] = {}
    summaries: list[dict] = []
    for case in build_drone_benchmarks(payload_mode):
        df, summary = run_flight_case(case, out_dir, dt=dt)
        case_frames[case["id"]] = df
        summaries.append(summary)

    raw_df = pd.DataFrame(summaries)
    raw_df.to_csv(out_dir / "summary.csv", index=False)
    (out_dir / "summary.json").write_text(json.dumps(summaries, indent=2), encoding="utf-8")

    with_booster = payload_mode == "with-booster"
    title = "携一级箭体（16.0 kg）" if with_booster else "不带一级箭体 / 裸四旋翼（4.0 kg）"
    dist_title = (
        "时变横风 + 箭体质量 +15% 失配（-17.7 N）"
        if with_booster
        else "时变横风 + 机体质量 +15% 失配（-5.9 N）"
    )
    nominal = [s for s in summaries if s["group"] == "nominal"]
    disturbed = [s for s in summaries if s["group"] == "disturbed"]
    md_text = (
        f"# TowerCatch 无塔架四旋翼飞控评测报告（{title}）\n\n"
        "## 1. 名义无扰环境消融评测\n\n"
        + _to_markdown_table(_format_rows(nominal))
        + f"\n\n## 2. 受扰失配环境（{dist_title}）鲁棒对比\n\n"
        + _to_markdown_table(_format_rows(disturbed))
        + "\n"
    )
    (out_dir / "summary.md").write_text(md_text, encoding="utf-8")

    saved: list[Path] = []
    mismatch_n = ACTUAL_MASS_MISMATCH_LOAD_N if with_booster else BARE_MISMATCH_LOAD_N
    if make_plot:
        saved.extend(
            plot_drone_benchmarks(
                case_frames,
                out_dir,
                preset=preset,
                mismatch_load_n=mismatch_n,
                with_booster=with_booster,
            )
        )
    if render_scenes:
        from .render import render_flight_scenes

        saved.extend(render_flight_scenes(out_dir, glb=glb, font=font))
    return case_frames, summaries, raw_df, saved


def run_drone_benchmarks(
    out_dir: Path,
    dt: float = 0.001,
    *,
    payload: str = "with-booster",
    make_plot: bool = True,
    preset: str = DEFAULT_PRESET,
    render_scenes: bool = False,
    glb: Path | None = None,
    font: str | None = None,
) -> tuple[pd.DataFrame, list[Path]]:
    """Run bare-drone and/or booster-carrying benchmarks and export reports, plots, and scenes."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    if payload in ("with-booster", "bare-drone"):
        _, _, raw_df, saved = _run_single_payload_suite(
            payload,
            out_dir,
            dt,
            make_plot=make_plot,
            preset=preset,
            render_scenes=render_scenes,
            glb=glb,
            font=font,
        )
        return raw_df, saved
    if payload != "both":
        raise ValueError(f"Unsupported payload mode: {payload!r}")

    bare_frames, bare_sum, _, bare_saved = _run_single_payload_suite(
        "bare-drone",
        out_dir / "bare_drone",
        dt,
        make_plot=make_plot,
        preset=preset,
        render_scenes=render_scenes,
        glb=glb,
        font=font,
    )
    booster_frames, booster_sum, _, booster_saved = _run_single_payload_suite(
        "with-booster",
        out_dir / "with_booster",
        dt,
        make_plot=make_plot,
        preset=preset,
        render_scenes=render_scenes,
        glb=glb,
        font=font,
    )

    all_summaries = bare_sum + booster_sum
    raw_df = pd.DataFrame(all_summaries)
    raw_df.to_csv(out_dir / "summary.csv", index=False)
    (out_dir / "summary.json").write_text(json.dumps(all_summaries, indent=2), encoding="utf-8")

    md_text = (
        "# TowerCatch 无塔架四旋翼双构型飞控评测汇总\n\n"
        "## 1. 不带一级箭体：裸四旋翼（4.0 kg，受扰质量 +15% = -5.9 N）\n\n"
        + _to_markdown_table(_format_rows(bare_sum))
        + "\n\n## 2. 带一级箭体：携箭组合体（16.0 kg，受扰质量 +15% = -17.7 N）\n\n"
        + _to_markdown_table(_format_rows(booster_sum))
        + "\n"
    )
    (out_dir / "summary.md").write_text(md_text, encoding="utf-8")

    saved: list[Path] = [*bare_saved, *booster_saved]
    if make_plot:
        saved.extend(
            plot_payload_comparison(
                bare_frames,
                booster_frames,
                out_dir / "payload_comparison.png",
                preset=preset,
            )
        )
    if render_scenes:
        from .render import render_payload_scene_comparison

        saved.append(
            render_payload_scene_comparison(
                out_dir,
                out_dir / "payload_scene_comparison.png",
                glb=glb,
                font=font,
            )
        )
    return raw_df, saved
