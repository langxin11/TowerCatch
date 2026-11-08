.PHONY: sync preflight test lint run run-toy clean

sync:
	uv sync

preflight:
	uv run towercatch preflight

test:
	uv run pytest -q

lint:
	uv run ruff check src tests

run:
	uv run towercatch run

run-toy:
	uv run towercatch run --plant toy

clean:
	rm -rf .pytest_cache .ruff_cache
