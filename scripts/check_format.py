#!/usr/bin/env python3
"""
Firmware SDK 增量代码格式检查脚本（基于 .clang-format）。

只检查当前分支相对于 origin/master（或 CI_COMMIT_BEFORE_SHA / HEAD~1）新增/修改过的 C/C++ 文件改动行，
不会要求开发者格式化无关的历史老代码；同时强制要求 clang-format >= 15（支持 InsertBraces）。
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
CHECK_DIRS = ("platform/", "components/", "examples/", "tests/")
CPP_EXTS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}
MIN_CLANG_FORMAT_MAJOR = 15
VERSION_RE = re.compile(r"version\s+(\d+)\.(\d+)")


def configure_console_streams() -> None:
    """防止 Windows cp936/GBK 控制台因输出非 GBK 字符抛 UnicodeEncodeError。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(errors="replace")
        except (AttributeError, OSError):
            pass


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


def is_valid_commit(ref: str) -> bool:
    if not ref or set(ref) == {"0"}:
        return False
    rc, _, _ = run_cmd(["git", "rev-parse", "--verify", f"{ref}^{{commit}}"])
    return rc == 0


def check_clang_format_version(clang_format: str) -> str | None:
    rc, out, err = run_cmd([clang_format, "--version"])
    text = (out + "\n" + err).strip()
    if rc != 0:
        return f"[FAIL] 无法读取 clang-format 版本: {text}"
    m = VERSION_RE.search(text)
    if not m:
        return f"[FAIL] 无法解析 clang-format 版本号: {text}"
    major = int(m.group(1))
    print(f"[format-check] 检测到 clang-format {m.group(1)}.{m.group(2)}")
    if major < MIN_CLANG_FORMAT_MAJOR:
        return (
            f"[FAIL] 当前 clang-format 主版本为 {major}，低于 .clang-format (InsertBraces) 要求的最低版本 {MIN_CLANG_FORMAT_MAJOR}。\n"
            f"请升级 clang-format >= {MIN_CLANG_FORMAT_MAJOR}。"
        )
    return None


def resolve_base_ref() -> Tuple[str | None, str | None]:
    in_ci = bool(os.environ.get("GITLAB_CI") or os.environ.get("CI"))
    ci_ref = os.environ.get("CI_COMMIT_REF_NAME", "").strip()
    ci_tag = os.environ.get("CI_COMMIT_TAG", "").strip()
    mr_base = os.environ.get("CI_MERGE_REQUEST_DIFF_BASE_SHA", "").strip()
    before_sha = os.environ.get("CI_COMMIT_BEFORE_SHA", "").strip()

    if not ci_tag and ci_ref != "master":
        if is_valid_commit(mr_base):
            return mr_base, None
        if is_valid_commit("origin/master"):
            rc_mb, out_mb, _ = run_cmd(["git", "merge-base", "origin/master", "HEAD"])
            if rc_mb == 0 and out_mb.strip():
                return out_mb.strip(), None
        if in_ci:
            return None, "[FAIL] CI 环境中未找到 origin/master 基线，请确认 .gitlab-ci.yml 已配置 GIT_DEPTH: '0'。"

    if ci_ref == "master" and is_valid_commit(before_sha):
        return before_sha, None

    if is_valid_commit("HEAD~1"):
        return "HEAD~1", None
    return None, None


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
    configure_console_streams()
    base_ref, base_err = resolve_base_ref()
    if base_err:
        print(base_err, file=sys.stderr)
        return 1
    if not base_ref:
        print("[PASS] 无可对比基线提交，跳过增量格式检查。")
        return 0

    changed_files = get_changed_cpp_files(base_ref)
    if not changed_files:
        print(f"[PASS] 相对 {base_ref[:8]} 无 C/C++ 代码改动，跳过格式检查。")
        return 0

    clang_format = shutil.which("clang-format")
    if not clang_format:
        print(
            "[FAIL] 未检测到 clang-format。\n"
            "请在 Linux Runner 上执行一次安装以启用格式检查：\n"
            "  sudo apt-get update && sudo apt-get install -y clang-format",
            file=sys.stderr,
        )
        return 1

    ver_err = check_clang_format_version(clang_format)
    if ver_err:
        print(ver_err, file=sys.stderr)
        return 1

    print(f"[format-check] 待检查增量 C/C++ 文件 ({len(changed_files)} 个): {', '.join(changed_files)}")

    git_clang_format = shutil.which("git-clang-format")
    if git_clang_format:
        rc, out, err = run_cmd(
            [git_clang_format, "--diff", base_ref, "HEAD", "--", *changed_files]
        )
        cleaned = out.strip()
        if rc == 0 and (
            not cleaned
            or "no modified files to format" in cleaned
            or "did not modify any files" in cleaned
        ):
            print("[PASS] 增量改动行均符合 .clang-format 规范！")
            return 0
        if (
            cleaned
            and not cleaned.startswith("no modified files")
            and not cleaned.startswith("did not modify")
        ):
            print("[FAIL] 检测到以下改动行不符合 .clang-format 规范：\n", file=sys.stderr)
            print(cleaned[:4000], file=sys.stderr)
            print("\n本地一键修复命令：git clang-format origin/master", file=sys.stderr)
            return 1
        if rc != 0:
            print(f"[FAIL] git-clang-format 执行失败: {err.strip()}", file=sys.stderr)
            return 1
        print("[PASS] 增量改动行均符合 .clang-format 规范！")
        return 0

    rc, _, err = run_cmd([clang_format, "--dry-run", "--Werror", *changed_files])
    if rc != 0:
        print(err, file=sys.stderr)
        print("\n本地一键修复命令：clang-format -i " + " ".join(changed_files), file=sys.stderr)
        return 1

    print("[PASS] 增量文件均符合 .clang-format 规范！")
    return 0


if __name__ == "__main__":
    sys.exit(main())
