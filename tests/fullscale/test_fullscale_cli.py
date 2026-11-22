"""CLI and lazy-import tests for full-scale 6-DOF subcommands."""

from __future__ import annotations

import subprocess
import sys

import pytest

from towercatch.cli import main


@pytest.mark.fullscale
@pytest.mark.parametrize(
    "subcmd",
    [
        "fullscale-6dof",
        "fullscale-plot",
        "record-fullscale",
        "build-fullscale-assets",
    ],
)
def test_fullscale_subcommands_help(subcmd, capsys):
    with pytest.raises(SystemExit) as exc:
        main([subcmd, "--help"])
    assert exc.value.code == 0
    assert subcmd in capsys.readouterr().out


@pytest.mark.fullscale
def test_fullscale_package_import_stays_lazy():
    code = (
        "import sys; import towercatch.fullscale; "
        "assert 'cvxpy' not in sys.modules; "
        "assert 'imageio' not in sys.modules"
    )
    res = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


@pytest.mark.fullscale
def test_missing_solver_dependency_returns_exit_code_2(monkeypatch, capsys, tmp_path):
    from towercatch.fullscale import guidance

    def _missing_cvxpy():
        raise ModuleNotFoundError("No module named 'cvxpy'", name="cvxpy")

    monkeypatch.setattr(guidance, "_require_cvxpy", _missing_cvxpy)
    rc = main(["fullscale-6dof", "--out", str(tmp_path)])
    assert rc == 2
    assert "uv sync --extra fullscale" in capsys.readouterr().err
