"""Standalone free-flight quadrotor benchmark suite: nominal ablation and disturbed robustness."""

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
    DRONE_Z,
    ROTOR_DRAG_COEFF,
    apply_rotor_drag,
    booster_dof_adr,
    composite_inertia,
    make_free_flight_model,
)
from .plot import plot_drone_benchmarks
from .trajectories import lemniscate_3d, min_snap

APPROACH_START = np.array([1.65, 0.22, 4.3875])
APPROACH_GOAL = np.array([0.0, 0.0, 2.4075])

DRONE_BENCHMARKS: list[dict] = [
    {
        "id": "Case_1_Nominal_QuasiStatic",
        "group": "nominal",
        "desc": "名义三维 8 字：准静态 SE(3) 基线 (无微分平坦与阻力前馈)",
        "traj_kind": "lemniscate",
        "duration_s": 15.0,
        "start_pos": (0.0, 0.0, 2.5),
        "actual_booster_mass_kg": BOOSTER_MASS,
        "wind": False,
        "spec": FlightControllerSpec(use_attitude_ff=False, drag_ff_coeff=0.0, compensator="none"),
    },
    {
        "id": "Case_2_Nominal_FlatSE3",
        "group": "nominal",
        "desc": "名义三维 8 字：无阻平坦 SE(3) (开启微分平坦前馈，关闭阻力补偿)",
        "traj_kind": "lemniscate",
        "duration_s": 15.0,
        "start_pos": (0.0, 0.0, 2.5),
        "actual_booster_mass_kg": BOOSTER_MASS,
        "wind": False,
        "spec": FlightControllerSpec(use_attitude_ff=True, drag_ff_coeff=0.0, compensator="none"),
    },
    {
        "id": "Case_3_Nominal_DragFlatSE3",
        "group": "nominal",
        "desc": "名义三维 8 字：计阻平坦 SE(3) (计及旋翼阻力的微分平坦 SE(3))",
        "traj_kind": "lemniscate",
        "duration_s": 15.0,
        "start_pos": (0.0, 0.0, 2.5),
        "actual_booster_mass_kg": BOOSTER_MASS,
        "wind": False,
        "spec": FlightControllerSpec(
            use_attitude_ff=True, drag_ff_coeff=ROTOR_DRAG_COEFF, compensator="none"
        ),
    },
    {
        "id": "Case_4_Nominal_ApproachHover",
        "group": "nominal",
        "desc": "名义斜向进近急停悬停 (5.6 s Minimum-Snap + 2.4 s 悬停保位)",
        "traj_kind": "approach",
        "duration_s": 8.0,
        "start_pos": tuple(APPROACH_START.tolist()),
        "actual_booster_mass_kg": BOOSTER_MASS,
        "wind": False,
        "spec": FlightControllerSpec(
            use_attitude_ff=True, drag_ff_coeff=ROTOR_DRAG_COEFF, compensator="none"
        ),
    },
    {
        "id": "Case_5_Disturbed_DragFlatSE3",
        "group": "disturbed",
        "desc": "受扰三维 8 字 (阵风+质量+15%)：名义计阻平坦 SE(3) (无抗扰补偿)",
        "traj_kind": "lemniscate",
        "duration_s": 15.0,
        "start_pos": (0.0, 0.0, 2.5),
        "actual_booster_mass_kg": 13.8,
        "wind": True,
        "spec": FlightControllerSpec(
            use_attitude_ff=True,
            drag_ff_coeff=ROTOR_DRAG_COEFF,
            assumed_booster_mass=BOOSTER_MASS,
            compensator="none",
        ),
    },
    {
        "id": "Case_6_Disturbed_AdaptiveSE3",
        "group": "disturbed",
        "desc": "受扰三维 8 字 (阵风+质量+15%)：几何自适应 SE(3) (Goodarzi 2015)",
        "traj_kind": "lemniscate",
        "duration_s": 15.0,
        "start_pos": (0.0, 0.0, 2.5),
        "actual_booster_mass_kg": 13.8,
        "wind": True,
        "spec": FlightControllerSpec(
            use_attitude_ff=True,
            drag_ff_coeff=ROTOR_DRAG_COEFF,
            assumed_booster_mass=BOOSTER_MASS,
            compensator="adaptive",
        ),
    },
    {
        "id": "Case_7_Disturbed_DOB_SE3",
        "group": "disturbed",
        "desc": "受扰三维 8 字 (阵风+质量+15%)：动量扰动观测 SE(3) (Momentum DOB)",
        "traj_kind": "lemniscate",
        "duration_s": 15.0,
        "start_pos": (0.0, 0.0, 2.5),
        "actual_booster_mass_kg": 13.8,
        "wind": True,
        "spec": FlightControllerSpec(
            use_attitude_ff=True,
            drag_ff_coeff=ROTOR_DRAG_COEFF,
            assumed_booster_mass=BOOSTER_MASS,
            compensator="dob",
        ),
    },
]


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


def _wind_wrench(t: float) -> tuple[np.ndarray, np.ndarray]:
    force = np.array([-3.0 - 1.5 * np.sin(1.4 * t), 2.0 + 1.2 * np.cos(1.0 * t), 0.0])
    torque = np.array([0.6 * np.sin(1.2 * t), -0.9 * np.cos(0.8 * t), 0.0])
    return force, torque


def run_flight_case(case: dict, out_dir: Path, dt: float = 0.001) -> tuple[pd.DataFrame, dict]:
    """Run one free-flight benchmark case and export trajectory CSV + summary JSON."""
    case_dir = Path(out_dir) / case["id"]
    case_dir.mkdir(parents=True, exist_ok=True)
    xml = make_free_flight_model(
        dt=dt,
        booster_mass=case["actual_booster_mass_kg"],
        start_pos=case["start_pos"],
    )
    xml_path = case_dir / "flight.xml"
    xml_path.write_text(xml, encoding="utf-8")
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    booster = model.body("booster").id
    drone = model.body("drone").id
    dof = booster_dof_adr(model, booster)
    mass = float(model.body_subtreemass[booster])
    inertia = composite_inertia(model, booster, drone)
    offset = np.array([0.0, 0.0, DRONE_Z * DRONE_MASS / mass])
    spec: FlightControllerSpec = case["spec"]
    compensator = DisturbanceCompensator(spec.compensator)

    rows = []
    steps = round(case["duration_s"] / dt)
    for step in range(steps + 1):
        t = step * dt
        data.qfrc_applied[:] = 0.0
        mujoco.mj_forward(model, data)
        rot = data.xmat[booster].reshape(3, 3)
        com_pos = data.xpos[booster] + rot @ offset - offset
        com_vel = data.qvel[dof : dof + 3] + rot @ np.cross(data.qvel[dof + 3 : dof + 6], offset)
        extra_f, extra_tau = _wind_wrench(t) if case["wind"] else (None, None)
        apply_rotor_drag(
            model,
            data,
            booster,
            mass,
            com_vel,
            ROTOR_DRAG_COEFF,
            extra_force=extra_f,
            extra_torque=extra_tau,
        )
        target, vel_ref, acc_ref, jerk_ref, snap_ref = _case_reference(case, t)
        thrusts, desired_rot = desired_attitude_and_control(
            data,
            booster,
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
        rows.append(
            [
                t,
                *com_pos,
                *target,
                pos_err_mm,
                att_err_deg,
                float(np.sum(thrusts)),
                float(np.max(thrusts)),
                *thrusts,
                *compensator.force_hat,
            ]
        )
        if step < steps:
            mujoco.mj_step(model, data)

    columns = (
        "t com_x com_y com_z ref_x ref_y ref_z pos_error_mm att_error_deg "
        "total_thrust_N max_rotor_N rotor_1_N rotor_2_N rotor_3_N rotor_4_N "
        "est_df_x_N est_df_y_N est_df_z_N"
    ).split()
    df = pd.DataFrame(rows, columns=columns)
    df.to_csv(case_dir / "trajectory.csv", index=False)

    assumed_mass = (
        spec.assumed_booster_mass
        if spec.assumed_booster_mass is not None
        else case["actual_booster_mass_kg"]
    )
    tail = df["pos_error_mm"].iloc[len(df) // 5 :]
    summary = {
        "id": case["id"],
        "group": case["group"],
        "desc": case["desc"],
        "traj_kind": case["traj_kind"],
        "duration_s": float(case["duration_s"]),
        "dt_s": float(dt),
        "actual_mass_kg": float(mass),
        "assumed_booster_mass_kg": float(assumed_mass),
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
            "工况": s["id"],
            "说明": s["desc"],
            "位置RMSE [mm]": round(s["pos_rmse_mm"], 2),
            "稳态RMSE [mm]": round(s["tail_pos_rmse_mm"], 2),
            "最大位置误差 [mm]": round(s["max_pos_error_mm"], 2),
            "终值误差 [mm]": round(s["terminal_pos_error_mm"], 2),
            "最大姿态误差 [°]": round(s["max_att_error_deg"], 3),
            "峰值单桨推力 [N]": round(s["peak_rotor_thrust_N"], 2),
        }
        for s in summaries
    ]


def run_drone_benchmarks(
    out_dir: Path,
    dt: float = 0.001,
    *,
    make_plot: bool = True,
    preset: str = DEFAULT_PRESET,
) -> tuple[pd.DataFrame, list[Path]]:
    """Run nominal ablation + disturbed robustness benchmarks and export reports/plots."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    case_frames: dict[str, pd.DataFrame] = {}
    summaries: list[dict] = []
    for case in DRONE_BENCHMARKS:
        df, summary = run_flight_case(case, out_dir, dt=dt)
        case_frames[case["id"]] = df
        summaries.append(summary)

    raw_df = pd.DataFrame(summaries)
    raw_df.to_csv(out_dir / "summary.csv", index=False)
    (out_dir / "summary.json").write_text(json.dumps(summaries, indent=2), encoding="utf-8")

    nominal = [s for s in summaries if s["group"] == "nominal"]
    disturbed = [s for s in summaries if s["group"] == "disturbed"]
    md_text = (
        "# TowerCatch 无塔架四旋翼飞控评测报告\n\n"
        "## 1. 名义无扰环境消融评测\n\n"
        + _to_markdown_table(_format_rows(nominal))
        + "\n\n## 2. 受扰失配环境（时变横风 + 箭体质量 +15% 失配）鲁棒对比\n\n"
        + _to_markdown_table(_format_rows(disturbed))
        + "\n"
    )
    (out_dir / "summary.md").write_text(md_text, encoding="utf-8")

    saved: list[Path] = []
    if make_plot:
        saved = plot_drone_benchmarks(case_frames, out_dir, preset=preset)
    return raw_df, saved
