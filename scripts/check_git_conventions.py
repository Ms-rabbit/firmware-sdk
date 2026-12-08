#!/usr/bin/env python3
"""
Firmware SDK Git 协作规范校验脚本（分支命名 / 版本 Tag / Conventional Commits）。

规则：
  1. 分支命名：
     - 放行：master
     - 其余分支必须匹配：^(feat|fix|refactor|docs|test|build|ci|chore|perf|hotfix)/[a-z0-9][a-z0-9._-]*$
  2. 版本 Tag（当推送 Tag 时触发）：
     - 必须匹配语义化版本：^v<major>.<minor>.<patch>(-<prerelease>)?$
     - 且 <major>.<minor>.<patch> 必须与根目录 CMakeLists.txt 中的 project(... VERSION x.y.z) 一致
  3. Commit 标题（Conventional Commits）：
     - 校验当前分支相对 origin/master 的新增提交（若在 master 或无 origin/master 则校验 HEAD）
     - 必须匹配：^(feat|fix|refactor|docs|test|build|ci|chore|perf|style|revert)(<scope>)?(!)?: <subject>
     - 自动放行 Git 自动生成的 Merge / Revert 提交
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent

ALLOWED_PROTECTED_BRANCHES = {"master"}

BRANCH_RE = re.compile(
    r"^(feat|fix|refactor|docs|test|build|ci|chore|perf|hotfix)/[a-z0-9][a-z0-9._-]*$"
)

TAG_RE = re.compile(
    r"^v(?P<version>[0-9]+\.[0-9]+\.[0-9]+)(?:-[0-9A-Za-z.-]+)?$"
)

COMMIT_RE = re.compile(
    r"^(feat|fix|refactor|docs|test|build|ci|chore|perf|style|revert)"
    r"(\([a-z0-9_./-]+\))?"
    r"(!)?: .+"
)

AUTO_COMMIT_PREFIXES = (
    "Merge branch ",
    "Merge remote-tracking branch ",
    "Merge pull request ",
    'Revert "',
    "合并分支 ",
    "合并远程跟踪分支 ",
    '还原 "',
)

CMAKE_VERSION_RE = re.compile(
    r"project\s*\([^)]*\bVERSION\s+([0-9]+\.[0-9]+\.[0-9]+)",
    re.IGNORECASE | re.DOTALL,
)


def run_git(args: List[str]) -> Tuple[int, str]:
    proc = subprocess.run(
        ["git", *args],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    return proc.returncode, proc.stdout.strip()


def get_cmake_version() -> str | None:
    cmake_file = REPO_ROOT / "CMakeLists.txt"
    if not cmake_file.is_file():
        return None
    text = cmake_file.read_text(encoding="utf-8", errors="replace")
    m = CMAKE_VERSION_RE.search(text)
    return m.group(1) if m else None


def check_ref_name() -> Tuple[List[str], str, bool]:
    errors: List[str] = []
    ci_tag = os.environ.get("CI_COMMIT_TAG", "").strip()
    ci_ref = os.environ.get("CI_COMMIT_REF_NAME", "").strip()

    if ci_tag:
        print(f"[git-check] 检测到版本 Tag: {ci_tag}")
        m = TAG_RE.match(ci_tag)
        if not m:
            errors.append(
                f"[Tag 命名规范] '{ci_tag}' 不符合语义化版本规范，应为 vX.Y.Z（如 v0.1.0、v1.2.0-rc1）。"
            )
        else:
            tag_ver = m.group("version")
            cmake_ver = get_cmake_version()
            if cmake_ver and tag_ver != cmake_ver:
                errors.append(
                    f"[版本一致性] Tag '{ci_tag}' 的版本号 ({tag_ver}) 与 CMakeLists.txt 中 project(VERSION {cmake_ver}) 不一致。"
                )
            else:
                print(f"[git-check] Tag 版本号与 CMakeLists.txt ({cmake_ver}) 一致。")
        return errors, ci_tag, True

    branch = ci_ref
    if not branch:
        rc, out = run_git(["rev-parse", "--abbrev-ref", "HEAD"])
        branch = out if rc == 0 else ""

    if not branch or branch == "HEAD":
        print("[git-check] 未检测到分支名（游离 HEAD），跳过分支命名检查。")
        return errors, "", False

    print(f"[git-check] 当前分支: {branch}")
    if branch in ALLOWED_PROTECTED_BRANCHES:
        return errors, branch, False

    if not BRANCH_RE.match(branch):
        errors.append(
            f"[分支命名规范] 分支名 '{branch}' 不符合规范。\n"
            f"    要求格式: <type>/<short-desc>（全小写字母/数字/连字符）\n"
            f"    允许前缀: feat / fix / refactor / docs / test / build / ci / chore / perf / hotfix\n"
            f"    正确示例: feat/motor-tmc6460、fix/comm-canfd、ci/setup-gitlab-ci-mr\n"
            f"    本地改名: git branch -m {branch} feat/<你的描述>"
        )
    return errors, branch, False


def check_commits(branch: str, is_tag: bool) -> List[str]:
    errors: List[str] = []

    use_range = False
    if not is_tag and branch not in ALLOWED_PROTECTED_BRANCHES:
        rc, _ = run_git(["rev-parse", "--verify", "origin/master"])
        if rc == 0:
            use_range = True

    if use_range:
        rc, out = run_git(["log", "--format=%h%x09%s", "origin/master..HEAD"])
        scope_desc = "origin/master..HEAD"
    else:
        rc, out = run_git(["log", "-n", "1", "--format=%h%x09%s", "HEAD"])
        scope_desc = "HEAD"

    if rc != 0:
        return [f"[Commit 规范] 读取提交记录失败 ({scope_desc})。"]

    lines = [line for line in out.splitlines() if line.strip()]
    if not lines:
        print(f"[git-check] 范围 {scope_desc} 无新增提交。")
        return errors

    print(f"[git-check] 正在校验 {len(lines)} 条提交 ({scope_desc})...")
    for line in lines:
        parts = line.split("\t", 1)
        if len(parts) != 2:
            continue
        sha, subject = parts[0], parts[1].strip()
        if any(subject.startswith(prefix) for prefix in AUTO_COMMIT_PREFIXES):
            continue
        if not COMMIT_RE.match(subject):
            errors.append(
                f"[Commit 规范] {sha} '{subject}' 不符合 Conventional Commits。\n"
                f"    要求格式: <type>(<可选模块>): <简明描述>\n"
                f"    允许 type: feat / fix / refactor / docs / test / build / ci / chore / perf / style / revert\n"
                f"    正确示例: feat(motor): add TMC6460 stall guard 或 fix(comm): fix CAN-FD length check"
            )

    return errors


def main() -> int:
    ref_errors, branch, is_tag = check_ref_name()
    commit_errors = check_commits(branch, is_tag)
    all_errors = ref_errors + commit_errors

    if all_errors:
        print("\n❌ Git 协作规范检查未通过：", file=sys.stderr)
        for err in all_errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print("✅ Git 分支命名与 Commit 规范检查全部通过！")
    return 0


if __name__ == "__main__":
    sys.exit(main())
