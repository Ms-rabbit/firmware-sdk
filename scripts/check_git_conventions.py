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
     - 功能分支：严格校验 <base>..HEAD（--no-merges），CI 环境下基线缺失直接报错不静默降级
     - master 分支：优先校验 CI_COMMIT_BEFORE_SHA..HEAD（--no-merges），真正拦截合入的非规范提交
     - 版本 Tag：校验最新非合并提交（git log -n 1 --no-merges HEAD）
     - 若存在 CI_MERGE_REQUEST_TITLE（高版本 GitLab MR 流水线），同步校验 MR 标题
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

# 仅放行 git revert 自动生成提交；Merge 提交已由 --no-merges 排除，避免掩盖实际合入提交
REVERT_COMMIT_PREFIXES = (
    'Revert "',
    '还原 "',
)

CMAKE_VERSION_RE = re.compile(
    r"project\s*\([^)]*\bVERSION\s+([0-9]+\.[0-9]+\.[0-9]+)",
    re.IGNORECASE | re.DOTALL,
)


def configure_console_streams() -> None:
    """防止 Windows cp936/GBK 控制台因输出非 GBK 字符抛 UnicodeEncodeError。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(errors="replace")
        except (AttributeError, OSError):
            pass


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


def is_valid_commit(ref: str) -> bool:
    if not ref or set(ref) == {"0"}:
        return False
    rc, _ = run_git(["rev-parse", "--verify", f"{ref}^{{commit}}"])
    return rc == 0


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


def resolve_commit_log_args(branch: str, is_tag: bool) -> Tuple[List[str] | None, str, str | None]:
    """决定提交校验范围，返回 (git_log_args, scope_desc, error_msg)。"""
    in_ci = bool(os.environ.get("GITLAB_CI") or os.environ.get("CI"))
    mr_base = os.environ.get("CI_MERGE_REQUEST_DIFF_BASE_SHA", "").strip()
    before_sha = os.environ.get("CI_COMMIT_BEFORE_SHA", "").strip()

    if is_tag:
        return ["log", "-n", "1", "--no-merges", "--format=%h%x09%s", "HEAD"], "HEAD (latest non-merge)", None

    if branch in ALLOWED_PROTECTED_BRANCHES:
        if is_valid_commit(before_sha):
            rev_range = f"{before_sha}..HEAD"
            return ["log", "--no-merges", "--format=%h%x09%s", rev_range], f"{before_sha[:8]}..HEAD (--no-merges)", None
        if in_ci and before_sha and set(before_sha) != {"0"}:
            return (
                None,
                "",
                f"[Commit 规范] CI 中无法解析基线提交 CI_COMMIT_BEFORE_SHA={before_sha}，请确认已配置 GIT_DEPTH: '0'。",
            )
        return ["log", "-n", "1", "--no-merges", "--format=%h%x09%s", "HEAD"], "HEAD (latest non-merge)", None

    # 功能分支：优先 MR diff 基线，其次 origin/master；CI 中缺失基线直接报错不静默降级
    if is_valid_commit(mr_base):
        rev_range = f"{mr_base}..HEAD"
        return ["log", "--no-merges", "--format=%h%x09%s", rev_range], f"{mr_base[:8]}..HEAD (--no-merges)", None

    if is_valid_commit("origin/master"):
        return ["log", "--no-merges", "--format=%h%x09%s", "origin/master..HEAD"], "origin/master..HEAD (--no-merges)", None

    if in_ci:
        return (
            None,
            "",
            "[Commit 规范] CI 环境中未找到 origin/master 基线，拒绝静默降级检查；请确认 .gitlab-ci.yml 已配置 GIT_DEPTH: '0'。",
        )

    return ["log", "-n", "1", "--no-merges", "--format=%h%x09%s", "HEAD"], "HEAD (local fallback)", None


def check_commits(branch: str, is_tag: bool) -> List[str]:
    errors: List[str] = []

    # 若高版本 GitLab MR 流水线注入了 MR 标题，同步校验（Squash 合并时 MR 标题会成为主干提交）
    mr_title = os.environ.get("CI_MERGE_REQUEST_TITLE", "").strip()
    if mr_title:
        clean_title = re.sub(r"^(?:Draft:\s*|WIP:\s*)", "", mr_title, flags=re.IGNORECASE)
        if not COMMIT_RE.match(clean_title):
            errors.append(
                f"[MR 标题规范] '{mr_title}' 不符合 Conventional Commits（Squash 合并将直接写入主干历史）。"
            )

    log_args, scope_desc, resolve_err = resolve_commit_log_args(branch, is_tag)
    if resolve_err:
        errors.append(resolve_err)
        return errors
    assert log_args is not None

    rc, out = run_git(log_args)
    if rc != 0:
        errors.append(f"[Commit 规范] 读取提交记录失败 ({scope_desc})。")
        return errors

    lines = [line for line in out.splitlines() if line.strip()]
    if not lines:
        print(f"[git-check] 范围 {scope_desc} 无新增非合并提交。")
        return errors

    print(f"[git-check] 正在校验 {len(lines)} 条提交 ({scope_desc})...")
    for line in lines:
        parts = line.split("\t", 1)
        if len(parts) != 2:
            continue
        sha, subject = parts[0], parts[1].strip()
        if any(subject.startswith(prefix) for prefix in REVERT_COMMIT_PREFIXES):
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
    configure_console_streams()
    ref_errors, branch, is_tag = check_ref_name()
    commit_errors = check_commits(branch, is_tag)
    all_errors = ref_errors + commit_errors

    if all_errors:
        print("\n[FAIL] Git 协作规范检查未通过：", file=sys.stderr)
        for err in all_errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print("[PASS] Git 分支命名与 Commit 规范检查全部通过！")
    return 0


if __name__ == "__main__":
    sys.exit(main())
