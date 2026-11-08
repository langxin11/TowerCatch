import json

from towercatch.cli import main


def test_preflight_command_returns_zero_on_baseline(capsys):
    assert main(["preflight"]) == 0
    assert "合计" in capsys.readouterr().out


def test_preflight_command_returns_nonzero_on_failure():
    assert main(["preflight", "--set", "controller.q_final_rad=0.0"]) == 1


def test_bad_override_returns_config_error(capsys):
    assert main(["preflight", "--set", "controller.nope=1"]) == 2
    assert "配置错误" in capsys.readouterr().err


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
    assert main(["plot", str(run_dir)]) == 0 and (run_dir / "plot.png").exists()
