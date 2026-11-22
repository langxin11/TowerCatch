import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pandas as pd
import pytest

from towercatch.cli import main


VIEW_MODEL_PATH = Path(__file__).resolve().parents[1] / "scripts" / "view_model.py"


def test_view_model_builds_studio_and_classic_commands():
    spec = importlib.util.spec_from_file_location("view_model", VIEW_MODEL_PATH)
    assert spec is not None and spec.loader is not None
    view_model = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(view_model)

    xml_path = Path("demo.xml")
    studio = view_model.build_viewer_command(xml_path, backend="studio", gfx="web", port=8080)
    assert studio[-7:] == ["demo.xml", "--gfx", "web", "--port", "8080", "--hot_reload", "model"]
    launcher = studio[:-7]
    assert launcher == ["uv", "run", "mujoco-studio"] or (
        len(launcher) == 1 and Path(launcher[0]).stem == "mujoco-studio"
    )
    assert view_model.build_viewer_command(xml_path, backend="classic") == [
        sys.executable, "-m", "mujoco.viewer", "--mjcf", "demo.xml"
    ]
    assert view_model.build_viewer_command(xml_path, hot_reload="") == [*launcher, "demo.xml"]


def test_view_model_help():
    result = subprocess.run(
        [sys.executable, str(VIEW_MODEL_PATH), "--help"], capture_output=True, text=True, check=True
    )
    assert "--backend" in result.stdout
    assert "--gfx" in result.stdout
    assert "--port" in result.stdout
    assert "--hot-reload" in result.stdout


def test_offscreen_scenes_keep_headlights_active():
    mujoco = pytest.importorskip("mujoco")

    from towercatch.flight.render import _FREE_FLIGHT_SCENE_XML
    from towercatch.rail.replay import PRESENTATION_SCENE, concrete_texture

    assets = {"concrete.png": concrete_texture()}
    for scene in (PRESENTATION_SCENE, _FREE_FLIGHT_SCENE_XML):
        model = mujoco.MjModel.from_xml_string(scene, assets=assets)
        assert int(model.vis.headlight.active) == 1


def test_preflight_command_returns_zero_on_baseline(capsys):
    assert main(["preflight"]) == 0
    assert "合计" in capsys.readouterr().out


def test_preflight_command_returns_nonzero_on_failure():
    assert main(["preflight", "--set", "controller.q_final_rad=0.0"]) == 1


def test_bad_override_returns_config_error(capsys):
    assert main(["preflight", "--set", "controller.nope=1"]) == 2
    assert "配置错误" in capsys.readouterr().err


@pytest.mark.parametrize(
    "options",
    [
        ["--motor-tau", "-0.01"],
        pytest.param(["--planner", "convex", "--keepout-x", "1.30"], marks=pytest.mark.solver),
    ],
)
def test_drone_sim_reports_parameter_and_planning_errors(options, tmp_path, capsys):
    if "convex" in options:
        pytest.importorskip("cvxpy")
        pytest.importorskip("clarabel")
    assert main(["drone-sim", *options, "--out", str(tmp_path)]) == 2
    stderr = capsys.readouterr().err
    assert "运行或参数错误:" in stderr
    assert "Traceback" not in stderr
    assert not list(tmp_path.iterdir())


def test_run_is_blocked_by_preflight_failure(tmp_path, capsys):
    rc = main(["run", "--plant", "toy", "--out", str(tmp_path), "--no-plot",
               "--set", "controller.q_final_rad=0.0"])
    assert rc == 2 and not list(tmp_path.iterdir())


def test_run_toy_end_to_end(tmp_path, capsys):
    rc = main(["run", "--plant", "toy", "--out", str(tmp_path), "--no-plot"])
    assert rc == 0 and "held_at_end" in capsys.readouterr().out
    run_dir = next(tmp_path.iterdir())
    assert json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))["held_at_end"] is True


def test_replot_from_run_dir(tmp_path):
    main(["run", "--plant", "toy", "--out", str(tmp_path), "--no-plot"])
    run_dir = next(tmp_path.iterdir())
    assert not (run_dir / "plot.png").exists()
    assert main(["plot", str(run_dir)]) == 0
    assert (run_dir / "plot.png").exists() and (run_dir / "plot.pdf").exists()


@pytest.mark.parametrize(
    "subcmd",
    [
        "cad-sim",
        "drone-sim",
        "drone-bench",
        "cad-plot",
        "drone-plot",
        "record-cad",
        "record-drone",
        "record-flight",
    ],
)
def test_rail_subcommands_help(subcmd, capsys):
    with pytest.raises(SystemExit) as exc:
        main([subcmd, "--help"])
    assert exc.value.code == 0
    assert subcmd in capsys.readouterr().out


def test_cad_sim_forwards_capture_options(monkeypatch, tmp_path):
    from towercatch.rail import hoist_catch

    calls = []
    monkeypatch.setattr(
        hoist_catch, "run_hoist_catch", lambda *args, **kwargs: calls.append((args, kwargs)) or True,
    )
    assert main([
        "cad-sim", "--out", str(tmp_path), "--dt", "0.002", "--rail-compliance",
        "--descent-speed", "0.35", "--roll-offset-deg", "1.5",
    ]) == 0
    assert calls == [((tmp_path, 0.002), {
        "rail_compliance": True, "descent_speed_mps": 0.35, "roll_offset_deg": 1.5, "prebrake": False,
    })]


@pytest.mark.parametrize("compensator", ["none", "adaptive", "dob"])
def test_drone_sim_forwards_flight_options(monkeypatch, tmp_path, compensator):
    from towercatch.rail import drone_catch

    calls = []
    monkeypatch.setattr(
        drone_catch, "run_drone_catch", lambda *args, **kwargs: calls.append((args, kwargs)) or True,
    )
    assert main([
        "drone-sim", "--out", str(tmp_path), "--dt", "0.0005", "--rail-compliance",
        "--compensator", compensator, "--disturbed", "--motor-tau", "0.05",
        "--planner", "convex", "--max-tilt-deg", "10", "--keepout-x", "1.2",
    ]) == 0
    assert calls == [((tmp_path, 0.0005), {
        "planner": "convex", "max_tilt_deg": 10.0, "keepout_x_m": 1.2,
        "rail_compliance": True, "compensator": compensator, "disturbed": True, "motor_tau_s": 0.05,
    })]


def test_cad_plot_cli(tmp_path):
    csv_path = tmp_path / "trajectory.csv"
    out_png = tmp_path / "forces.png"
    pd.DataFrame(
        {
            "t": [0.0, 0.05, 0.10, 0.15, 0.20],
            "support_l_N": [0.0, 60.0, 58.0, 58.8, 58.8],
            "support_r_N": [0.0, 60.0, 58.0, 58.9, 58.9],
            "filtered_support_l_N": [0.0, 45.0, 57.0, 58.8, 58.8],
            "filtered_support_r_N": [0.0, 45.0, 57.0, 58.9, 58.9],
            "hoist_T": [117.72, 90.0, 40.0, 0.0, 0.0],
            "phase": ["approach", "seating", "transfer", "hold", "hold"],
        }
    ).to_csv(csv_path, index=False)
    rc = main(["cad-plot", "--csv", str(csv_path), "--output", str(out_png)])
    assert rc == 0 and out_png.exists() and out_png.with_suffix(".pdf").exists()


def test_drone_plot_cli(tmp_path):
    csv_path = tmp_path / "drone_trajectory.csv"
    out_png = tmp_path / "flight_and_forces.png"
    pd.DataFrame(
        {
            "t": [0.0, 1.0, 2.0, 3.0, 4.0],
            "ref_x": [1.26] * 5,
            "ref_y": [0.0] * 5,
            "ref_z": [4.0, 2.4, 2.4, 2.0, 1.9875],
            "rocket_x": [2.8, 1.27, 1.26, 1.26, 1.26],
            "rocket_y": [0.2, 0.01, 0.0, 0.0, 0.0],
            "rocket_z": [4.0, 2.4, 2.4, 2.0, 1.9875],
            "rotor_1_N": [40.0, 39.0, 39.0, 20.0, 0.0],
            "rotor_2_N": [39.0, 39.0, 39.0, 20.0, 0.0],
            "rotor_3_N": [40.0, 39.5, 39.5, 20.0, 0.0],
            "rotor_4_N": [38.0, 39.5, 39.5, 20.0, 0.0],
            "drone_thrust_N": [157.0, 157.0, 157.0, 80.0, 0.0],
            "support_l_N": [0.0, 0.0, 0.0, 39.0, 78.5],
            "support_r_N": [0.0, 0.0, 0.0, 39.0, 78.5],
            "phase": ["approach", "hover", "descent", "transfer", "hold"],
        }
    ).to_csv(csv_path, index=False)
    rc = main(["drone-plot", "--csv", str(csv_path), "--output", str(out_png)])
    assert rc == 0 and out_png.exists() and out_png.with_suffix(".pdf").exists()
