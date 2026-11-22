"""Case-sensitive local Markdown link, HTML image, and anchor validator for TowerCatch."""

from __future__ import annotations

import argparse
from pathlib import Path
import re
import sys
from urllib.parse import unquote

REPO_ROOT = Path(__file__).resolve().parents[1]

PROTECTED_ANCHORS: tuple[tuple[str, str], ...] = (
    ("README.md", "本地生成总装"),
    ("README.md", "组会演示无人机携一级火箭下降接载"),
    ("docs/02_cad_assembly.md", "本地生成总装"),
    ("docs/03_rail_and_drone_dynamics.md", "左右轨的力坐标系"),
    ("docs/03_rail_and_drone_dynamics.md", "数学模型与控制方程"),
    ("references/SOURCES.md", "四旋翼飞控负载携行与空中物理交互"),
)

_MD_LINK_RE = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
_HTML_SRC_RE = re.compile(r"<img\b[^>]*\bsrc=[\"']([^\"']+)[\"']", re.IGNORECASE)
_HEADING_RE = re.compile(r"^(#{1,6})\s+(.+?)\s*#*\s*$")
_FENCE_RE = re.compile(r"^\s*(```|~~~)")


def github_slug(text: str) -> str:
    """Compute a GitHub-compatible Markdown heading anchor slug (supports CJK)."""
    cleaned = re.sub(r"`([^`]*)`", r"\1", text)
    cleaned = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", cleaned)
    cleaned = re.sub(r"<[^>]+>", "", cleaned)
    cleaned = cleaned.strip().lower()
    out: list[str] = []
    for ch in cleaned:
        if ch.isalnum() or ch in ("_", "-") or ("\u4e00" <= ch <= "\u9fff"):
            out.append(ch)
        elif ch.isspace():
            out.append("-")
    return "".join(out)


def collect_headings(md_path: Path) -> set[str]:
    slugs: set[str] = set()
    counts: dict[str, int] = {}
    in_fence = False
    for line in md_path.read_text(encoding="utf-8").splitlines():
        if _FENCE_RE.match(line):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        m = _HEADING_RE.match(line)
        if not m:
            continue
        base = github_slug(m.group(2))
        if not base:
            continue
        n = counts.get(base, 0)
        slug = base if n == 0 else f"{base}-{n}"
        counts[base] = n + 1
        slugs.add(slug)
    return slugs


def exists_case_sensitive(path: Path, root: Path) -> bool:
    """Verify every path component exists with exact case (catches Linux-only broken links on Windows)."""
    try:
        rel = path.resolve().relative_to(root.resolve())
    except ValueError:
        return path.exists()

    cur = root.resolve()
    for part in rel.parts:
        if not cur.is_dir():
            return False
        names = {child.name for child in cur.iterdir()}
        if part not in names:
            return False
        cur = cur / part
    return cur.exists()


def iter_doc_files(root: Path) -> list[Path]:
    files: list[Path] = []
    readme = root / "README.md"
    if readme.is_file():
        files.append(readme)
    for folder in ("docs", "references"):
        base = root / folder
        if base.is_dir():
            files.extend(sorted(base.rglob("*.md")))
    return files


def check_docs(root: Path) -> list[str]:
    errors: list[str] = []
    heading_cache: dict[Path, set[str]] = {}

    def get_headings(p: Path) -> set[str]:
        rp = p.resolve()
        if rp not in heading_cache:
            heading_cache[rp] = collect_headings(rp)
        return heading_cache[rp]

    for rel_file, anchor in PROTECTED_ANCHORS:
        target = root / rel_file
        if not exists_case_sensitive(target, root):
            errors.append(f"[protected] 缺失文件: {rel_file}")
            continue
        if anchor not in get_headings(target):
            errors.append(f"[protected] 缺失保护锚点: {rel_file}#{anchor}")

    for md_file in iter_doc_files(root):
        in_fence = False
        rel_src = md_file.relative_to(root).as_posix()
        for lineno, line in enumerate(md_file.read_text(encoding="utf-8").splitlines(), start=1):
            if _FENCE_RE.match(line):
                in_fence = not in_fence
                continue
            if in_fence:
                continue

            targets: list[str] = []
            for m in _MD_LINK_RE.finditer(line):
                targets.append(m.group(1))
            for m in _HTML_SRC_RE.finditer(line):
                targets.append(m.group(1))

            for raw in targets:
                if raw.startswith(("http://", "https://", "mailto:", "data:", "file://")):
                    continue
                if raw.startswith("#"):
                    anchor = unquote(raw[1:])
                    if anchor and anchor not in get_headings(md_file):
                        errors.append(f"{rel_src}:{lineno}: 断链锚点 #{anchor}")
                    continue

                path_part, _, frag = raw.partition("#")
                path_part = unquote(path_part)
                resolved = (md_file.parent / path_part).resolve()

                if not exists_case_sensitive(resolved, root):
                    errors.append(f"{rel_src}:{lineno}: 本地路径不存在或大小写不匹配 -> {raw}")
                    continue

                if frag:
                    anchor = unquote(frag)
                    if resolved.is_file() and resolved.suffix.lower() == ".md":
                        if anchor not in get_headings(resolved):
                            errors.append(
                                f"{rel_src}:{lineno}: 目标文档缺少锚点 -> {raw} "
                                f"(目标: {resolved.relative_to(root).as_posix()})"
                            )
    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=REPO_ROOT)
    args = parser.parse_args(argv)

    root = args.root.resolve()
    errors = check_docs(root)
    doc_count = len(iter_doc_files(root))
    if errors:
        print(
            f"[FAIL] 文档检查发现 {len(errors)} 处问题（共扫描 {doc_count} 篇 Markdown）：",
            file=sys.stderr,
        )
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print(
        f"[PASS] 文档检查通过：共扫描 {doc_count} 篇 Markdown，保护锚点 "
        f"{len(PROTECTED_ANCHORS)}/{len(PROTECTED_ANCHORS)} 完好，本地链接与图片零断链。"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
