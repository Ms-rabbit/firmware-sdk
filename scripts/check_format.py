#!/usr/bin/env python3
"""
Firmware SDK 增量代码格式检查脚本（基于 .clang-format）。

只检查当前分支相对于 origin/master（或 HEAD~1）新增/修改过的 C/C++ 文件改动行，
不会要求开发者格式化无关的历史老代码。
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
CHECK_DIRS = ("platform/", "components/", "examples/", "tests/")
CPP_EXTS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}


def run_cmd(cmd: List[str]) -> Tuple[int, str, str]:
    proc = subprocess.run(
        cmd,
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    return proc.returncode, proc.stdout, proc.stderr


def resolve_base_ref() -> str | None:
    ci_ref = os.environ.get("CI_COMMIT_REF_NAME", "").strip()
    ci_tag = os.environ.get("CI_COMMIT_TAG", "").strip()

    if not ci_tag and ci_ref != "master":
        rc, _, _ = run_cmd(["git", "rev-parse", "--verify", "origin/master"])
        if rc == 0:
            rc_mb, out_mb, _ = run_cmd(["git", "merge-base", "origin/master", "HEAD"])
            if rc_mb == 0 and out_mb.strip():
                return out_mb.strip()

    rc, _, _ = run_cmd(["git", "rev-parse", "--verify", "HEAD~1"])
    if rc == 0:
        return "HEAD~1"
    return None


def get_changed_cpp_files(base_ref: str) -> List[str]:
    rc, out, _ = run_cmd(
        ["git", "diff", "--name-only", "--diff-filter=ACMR", f"{base_ref}..HEAD"]
    )
    if rc != 0:
        return []
    files: List[str] = []
    for raw in out.splitlines():
        path_str = raw.strip().replace("\\", "/")
        if not path_str:
            continue
        if not path_str.startswith(CHECK_DIRS):
            continue
        if Path(path_str).suffix.lower() not in CPP_EXTS:
            continue
        if (REPO_ROOT / path_str).is_file():
            files.append(path_str)
    return sorted(set(files))


def main() -> int:
    base_ref = resolve_base_ref()
    if not base_ref:
        print("[format-check] 无可对比基线提交，跳过增量格式检查。")
        return 0

    changed_files = get_changed_cpp_files(base_ref)
    if not changed_files:
        print(f"[format-check] 相对 {base_ref[:8]} 无 C/C++ 代码改动，跳过格式检查。")
        return 0

    clang_format = shutil.which("clang-format")
    if not clang_format:
        print(
            "❌ 未检测到 clang-format。\n"
            "请在 Linux Runner 上执行一次安装以启用格式检查：\n"
            "  sudo apt-get update && sudo apt-get install -y clang-format",
            file=sys.stderr,
        )
        return 1

    print(f"[format-check] 待检查增量 C/C++ 文件 ({len(changed_files)} 个): {', '.join(changed_files)}")

    git_clang_format = shutil.which("git-clang-format")
    if git_clang_format:
        rc, out, err = run_cmd(
            [git_clang_format, "--diff", base_ref, "HEAD", "--", *changed_files]
        )
        # git-clang-format: rc=0 表示无改动或未修改任何行；rc=1 表示存在需格式化的 diff
        cleaned = out.strip()
        if rc == 0 and (not cleaned or "no modified files to format" in cleaned or "did not modify any files" in cleaned):
            print("✅ 增量改动行均符合 .clang-format 规范！")
            return 0
        if cleaned and not cleaned.startswith("no modified files") and not cleaned.startswith("did not modify"):
            print("❌ 检测到以下改动行不符合 .clang-format 规范：\n", file=sys.stderr)
            print(cleaned[:4000], file=sys.stderr)
            print(
                "\n本地一键修复命令：git clang-format origin/master",
                file=sys.stderr,
            )
            return 1
        if rc != 0:
            print(f"❌ git-clang-format 执行失败: {err.strip()}", file=sys.stderr)
            return 1
        print("✅ 增量改动行均符合 .clang-format 规范！")
        return 0

    # 回退：若无 git-clang-format，则对改动文件运行 clang-format --dry-run --Werror
    rc, _, err = run_cmd([clang_format, "--dry-run", "--Werror", *changed_files])
    if rc != 0:
        print(err, file=sys.stderr)
        print(
            "\n本地一键修复命令：clang-format -i " + " ".join(changed_files),
            file=sys.stderr,
        )
        return 1

    print("✅ 增量文件均符合 .clang-format 规范！")
    return 0


if __name__ == "__main__":
    sys.exit(main())
