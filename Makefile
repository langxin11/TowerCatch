.PHONY: sync sync-full preflight test lint verify verify-full docs-check run run-toy fullscale-6dof fullscale-plot record-fullscale build-fullscale-assets clean

sync:
	uv sync

sync-full:
	uv sync --locked --extra fullscale --extra media

preflight:
	uv run towercatch preflight

test:
	uv run pytest -q

lint:
	uv run ruff check src tests scripts cad

verify:
	uv run python scripts/verify_all.py

verify-full:
	uv run --locked --extra fullscale --extra media python scripts/verify_all.py --profile full --render required --strict

docs-check:
	uv run python scripts/check_docs.py
	uv run python scripts/check_migration.py

run:
	uv run towercatch run

run-toy:
	uv run towercatch run --plant toy

fullscale-6dof:
	uv run --locked --extra fullscale towercatch fullscale-6dof

fullscale-plot:
	uv run --locked --extra fullscale towercatch fullscale-plot --preset both

record-fullscale:
	uv run --locked --extra fullscale --extra media towercatch record-fullscale --require-render

build-fullscale-assets:
	uv run towercatch build-fullscale-assets

clean:
	uv run python -c "import shutil; [shutil.rmtree(p, ignore_errors=True) for p in ('.pytest_cache', '.ruff_cache', 'dist', 'build')]"
