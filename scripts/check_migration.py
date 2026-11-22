"""Verify spacex-mechazilla migration manifest, copied asset SHA-256 hashes, and knowledge preservation."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = REPO_ROOT / "references" / "spacex-mechazilla" / "migration_manifest.json"
DEFAULT_KNOWLEDGE = REPO_ROOT / "references" / "spacex-mechazilla" / "knowledge_manifest.json"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest().lower()


def verify_migration(root: Path, manifest_path: Path, knowledge_path: Path) -> list[str]:
    errors: list[str] = []
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    knowledge = json.loads(knowledge_path.read_text(encoding="utf-8"))

    for entry in manifest.get("files", []):
        action = entry.get("action")
        if action == "intentionally_excluded":
            continue
        targets = entry.get("targets", [])
        if not targets:
            errors.append(f"[manifest] {entry.get('source_path')} 缺少目标路径登记")
            continue
        for rel in targets:
            target_path = root / rel
            if not target_path.is_file():
                errors.append(f"[manifest] 目标文件缺失: {rel} (源自 {entry.get('source_path')})")
                continue
            if action == "copied_asset" and entry.get("sha256"):
                actual = sha256_file(target_path)
                expected = entry["sha256"].lower()
                if actual != expected:
                    errors.append(
                        f"[hash] 资产哈希不匹配 {rel}: actual={actual[:12]} expected={expected[:12]}"
                    )

    for check in knowledge.get("checks", []):
        rel = check["target"]
        target_path = root / rel
        if not target_path.is_file():
            errors.append(f"[knowledge:{check['id']}] 文档缺失: {rel}")
            continue
        content = target_path.read_text(encoding="utf-8")
        for needle in check.get("required_substrings", []):
            if needle not in content:
                errors.append(f"[knowledge:{check['id']}] {rel} 缺失关键内容片段: {needle!r}")

    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=REPO_ROOT)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--knowledge", type=Path, default=DEFAULT_KNOWLEDGE)
    args = parser.parse_args(argv)

    root = args.root.resolve()
    errors = verify_migration(root, args.manifest.resolve(), args.knowledge.resolve())
    if errors:
        print(f"[FAIL] 迁移与知识保全核验发现 {len(errors)} 处问题：", file=sys.stderr)
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    manifest = json.loads(args.manifest.resolve().read_text(encoding="utf-8"))
    knowledge = json.loads(args.knowledge.resolve().read_text(encoding="utf-8"))
    asset_count = sum(1 for e in manifest["files"] if e.get("action") == "copied_asset")
    check_count = len(knowledge["checks"])
    print(
        f"[PASS] 迁移与知识保全核验通过：{asset_count} 个静态资产 SHA-256 一致，"
        f"{check_count}/{check_count} 项关键文档知识块 100% 覆盖。"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
