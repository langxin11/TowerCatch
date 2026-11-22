"""Tests for cross-platform offscreen rendering, GIF export, and graceful degradation."""

from __future__ import annotations

import pytest

from towercatch.fullscale import render as fs_render


@pytest.mark.fullscale
@pytest.mark.solver
@pytest.mark.render
@pytest.mark.slow
def test_render_run_artifacts_generates_storyboard_and_gif(fullscale_catch_run, tmp_path):
    pytest.importorskip("imageio")

    _, _, _, _, run_dir = fullscale_catch_run
    out_dir = tmp_path / "rendered"
    res = fs_render.render_run_artifacts(
        run_dir,
        out_dir,
        width=480,
        height=270,
        require_render=True,
        make_gif=True,
    )
    assert res["render_status"] == "ok"
    assert res["storyboard_path"] is not None
    assert res["gif_path"] is not None
    assert (out_dir / "mujoco_6dof_catch_storyboard.png").stat().st_size > 5_000
    assert (out_dir / "mujoco_6dof_catch_animation.gif").stat().st_size > 5_000
    assert res["gif_frame_count"] > 5


@pytest.mark.fullscale
@pytest.mark.solver
def test_render_degrades_or_fails_explicitly_when_renderer_unavailable(
    fullscale_catch_run, tmp_path, monkeypatch
):
    _, _, _, _, run_dir = fullscale_catch_run

    def _boom(*_args, **_kwargs):
        raise RuntimeError("simulated headless GL error")

    monkeypatch.setattr(fs_render.mujoco, "Renderer", _boom)

    res = fs_render.render_run_artifacts(
        run_dir,
        tmp_path / "soft",
        require_render=False,
        make_gif=False,
    )
    assert res["render_status"] == "unavailable"
    assert "simulated headless GL error" in (res["render_error"] or "")

    with pytest.raises(RuntimeError, match="simulated headless GL error"):
        fs_render.render_run_artifacts(
            run_dir,
            tmp_path / "strict",
            require_render=True,
            make_gif=False,
        )
