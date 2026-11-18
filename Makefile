.PHONY: sync preflight test lint verify run run-toy clean

sync:
	uv sync

preflight:
	uv run towercatch preflight

test:
	uv run pytest -q

lint:
	uv run ruff check src tests scripts cad

verify:
	uv run python scripts/verify_all.py

run:
	uv run towercatch run

run-toy:
	uv run towercatch run --plant toy

clean:
	uv run python -c "import shutil; [shutil.rmtree(p, ignore_errors=True) for p in ('.pytest_cache', '.ruff_cache')]"
