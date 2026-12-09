#!/usr/bin/env python3
"""
Firmware SDK 架构边界与嵌入式工程红线自动检查脚本。

用法：
  1. 仅检查源码红线（CI check 阶段 / 本地提交前自检）：
       python3 scripts/check_redlines.py
  2. 额外检查 ARM 交叉编译产物（零堆/零异常符号审计 + 体积汇总）：
       python3 scripts/check_redlines.py --arm-build-dir build/arm-cortex-m33
  3. 仅检查 ARM 产物（CI cross-build 阶段）：
       python3 scripts/check_redlines.py --skip-source --arm-build-dir build/arm-cortex-m33-linux
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Iterable, List, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
SOURCE_EXTS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}

# 禁止在 platform/ 与 components/ 中引用的芯片寄存器、板级 BSP 或 RTOS 头文件
FORBIDDEN_HW_INCLUDE_RE = re.compile(
    r'^\s*#\s*include\s*[<"]([^>"]*(?:gd32|stm32|bsp_|FreeRTOS|cmsis_os|core_cm)[^>"]*)[>"]',
    re.IGNORECASE,
)

# 禁止 Layer 1 (platform/) 反向引用 Layer 2 (components/ / sdk/)
FORBIDDEN_LAYER1_INCLUDE_RE = re.compile(
    r'^\s*#\s*include\s*[<"]((?:sdk/|(?:\.\./)*components/)[^>"]*)[>"]'
)

# 禁止库源码引入的动态内存 STL 头文件
FORBIDDEN_STL_INCLUDE_RE = re.compile(
    r'^\s*#\s*include\s*<\s*(vector|string|list|map|unordered_map|set|unordered_set|deque)\s*>'
)

# 禁止库源码中出现的动态内存调用/操作符（排除 placement new、成员函数 .free() 及 = delete）
DELETED_FUNC_RE = re.compile(r"=\s*delete\b")
FORBIDDEN_ALLOC_PATTERNS: List[Tuple[str, re.Pattern[str]]] = [
    ("禁止 C 堆分配函数 (malloc/calloc/realloc/free)", re.compile(r"(?<![.\w>])\b(malloc|calloc|realloc|free)\s*\(")),
    ("禁止 C++ 堆分配 (new)", re.compile(r"\bnew\b(?!\s*\()")),
    ("禁止 C++ 堆释放 (delete)", re.compile(r"\bdelete\b")),
    ("禁止动态 STL 容器 (std::vector / std::string)", re.compile(r"\bstd::(?:vector|string|list|map|unordered_map|set|deque)\b")),
]

# ARM 静态库未定义符号黑名单（出现即说明引入了堆分配或 C++ 异常）
# 注：含 virtual ~T() 的类会由 Itanium C++ ABI 自动生成 deleting destructor (D0) 并引用
# operator delete (_ZdlPv/_ZdlPvj)，在最终固件链接 --gc-sections 时会被裁剪；
# 因此静态库级审计聚焦于堆分配器 (malloc/free/operator new) 与异常符号，显式 delete 由源码阶段拦截。
FORBIDDEN_ARM_SYMBOLS = {
    "malloc",
    "calloc",
    "realloc",
    "free",
    "_malloc_r",
    "_calloc_r",
    "_realloc_r",
    "_free_r",
    "_Znwj",
    "_Znwm",
    "_Znaj",
    "_Znam",
    "__cxa_throw",
    "__cxa_allocate_exception",
    "__cxa_begin_catch",
}

# 用于剔除 C/C++ 注释（同时保留换行符以保持行号一致）
COMMENT_AND_STRING_RE = re.compile(
    r'(?P<block_comment>/\*.*?\*/)'
    r'|(?P<line_comment>//[^\n]*)'
    r'|(?P<string>"(?:\\.|[^"\\])*")'
    r"|(?P<char>'(?:\\.|[^'\\])*')",
    re.DOTALL,
)


def strip_c_tokens(text: str, strip_strings: bool) -> str:
    """剔除注释（及可选的字符串字面量），保留换行符以便精准报出行号。"""
    def _replace(match: re.Match[str]) -> str:
        token = match.group(0)
        if match.group("block_comment") or match.group("line_comment"):
            return "\n" * token.count("\n")
        if strip_strings:
            return " " + ("\n" * token.count("\n"))
        return token

    return COMMENT_AND_STRING_RE.sub(_replace, text)


def iter_source_files(root: Path) -> Iterable[Path]:
    if not root.exists():
        return
    for path in sorted(root.rglob("*")):
        if path.is_file() and path.suffix.lower() in SOURCE_EXTS:
            yield path


def check_sources(repo_root: Path) -> List[str]:
    errors: List[str] = []
    layer_dirs = [
        ("platform", repo_root / "platform"),
        ("components", repo_root / "components"),
    ]

    scanned_count = 0
    for layer_name, layer_dir in layer_dirs:
        for file_path in iter_source_files(layer_dir):
            scanned_count += 1
            rel = file_path.relative_to(repo_root).as_posix()
            raw = file_path.read_text(encoding="utf-8", errors="replace")

            # 1. 头文件边界检查（仅去注释，保留 #include 引号内容）
            no_comments = strip_c_tokens(raw, strip_strings=False)
            for lineno, line in enumerate(no_comments.splitlines(), start=1):
                m_hw = FORBIDDEN_HW_INCLUDE_RE.search(line)
                if m_hw:
                    errors.append(
                        f"[硬件/RTOS红线] {rel}:{lineno}: 禁止引用芯片/BSP/RTOS 头文件 '{m_hw.group(1)}'"
                    )

                if layer_name == "platform":
                    m_l1 = FORBIDDEN_LAYER1_INCLUDE_RE.search(line)
                    if m_l1:
                        errors.append(
                            f"[单向依赖红线] {rel}:{lineno}: Layer 1 (platform/) 禁止引用 '{m_l1.group(1)}'"
                        )

                m_stl = FORBIDDEN_STL_INCLUDE_RE.search(line)
                if m_stl:
                    errors.append(
                        f"[零动态内存红线] {rel}:{lineno}: 库源码禁止包含动态 STL 头文件 <{m_stl.group(1)}>"
                    )

            # 2. 动态内存关键字检查（去除注释、字符串字面量与 `= delete` 声明，避免误报）
            code_only = strip_c_tokens(raw, strip_strings=True)
            for lineno, line in enumerate(code_only.splitlines(), start=1):
                sanitized_line = DELETED_FUNC_RE.sub("", line)
                for desc, pattern in FORBIDDEN_ALLOC_PATTERNS:
                    if pattern.search(sanitized_line):
                        errors.append(
                            f"[零动态内存红线] {rel}:{lineno}: {desc} -> `{line.strip()}`"
                        )

    print(f"[source-check] 已扫描 {scanned_count} 个库源码/头文件。")
    return errors


def find_arm_tool(name: str) -> str | None:
    """优先从 ARM_TOOLCHAIN_BIN 查找工具，其次查 PATH。"""
    hint_dir = os.environ.get("ARM_TOOLCHAIN_BIN", "").strip()
    if hint_dir:
        for candidate_name in (name, f"{name}.exe"):
            candidate = Path(hint_dir) / candidate_name
            if candidate.is_file():
                return str(candidate)
    return shutil.which(name)


def check_arm_artifacts(arm_build_dir: Path) -> List[str]:
    errors: List[str] = []
    if not arm_build_dir.is_dir():
        return [f"[ARM 产物检查] 目录不存在: {arm_build_dir}"]

    nm_bin = find_arm_tool("arm-none-eabi-nm")
    size_bin = find_arm_tool("arm-none-eabi-size")
    if not nm_bin:
        return ["[ARM 产物检查] 未找到 arm-none-eabi-nm，请确认工具链在 PATH 或 ARM_TOOLCHAIN_BIN 中。"]

    libs: List[Path] = []
    for sub in ("platform", "components"):
        sub_dir = arm_build_dir / sub
        if sub_dir.is_dir():
            libs.extend(sorted(sub_dir.rglob("*.a")))

    if not libs:
        return [f"[ARM 产物检查] 在 {arm_build_dir}/(platform|components) 下未找到任何 .a 静态库。"]

    print(f"[arm-check] 开始审计 {len(libs)} 个静态库 ({arm_build_dir}):")
    for lib in libs:
        rel = lib.as_posix()
        proc = subprocess.run(
            [nm_bin, "-u", str(lib)],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            errors.append(f"[ARM 符号审计] 执行 nm 失败 ({rel}): {proc.stderr.strip()}")
            continue

        found_bad = set()
        for line in proc.stdout.splitlines():
            parts = line.strip().split()
            if len(parts) >= 2 and parts[-2] == "U":
                sym = parts[-1]
                if sym in FORBIDDEN_ARM_SYMBOLS:
                    found_bad.add(sym)

        if found_bad:
            errors.append(
                f"[ARM 零堆/零异常红线] {rel} 引用了禁止符号: {', '.join(sorted(found_bad))}"
            )

    if size_bin:
        print("\n[arm-size] 各静态库体积概览 (单位: 字节):")
        proc_size = subprocess.run(
            [size_bin, "-t", *(str(lib) for lib in libs)],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc_size.returncode == 0:
            lines = proc_size.stdout.strip().splitlines()
            # 仅打印表头与总计，避免数百个 .o 行刷屏
            if lines:
                print(lines[0])
                print(lines[-1])
        else:
            print(f"[arm-size] 警告: 执行 size 失败: {proc_size.stderr.strip()}")

    return errors


def configure_console_streams() -> None:
    """防止 Windows cp936/GBK 控制台因输出非 GBK 字符抛 UnicodeEncodeError。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(errors="replace")
        except (AttributeError, OSError):
            pass


def main() -> int:
    configure_console_streams()
    parser = argparse.ArgumentParser(description="Firmware SDK 架构红线与产物审计脚本")
    parser.add_argument(
        "--skip-source",
        action="store_true",
        help="跳过源码红线检查（用于仅审计交叉编译产物）",
    )
    parser.add_argument(
        "--arm-build-dir",
        type=Path,
        default=None,
        help="ARM 交叉编译构建目录（如 build/arm-cortex-m33-linux），启用静态库符号与体积审计",
    )
    args = parser.parse_args()

    all_errors: List[str] = []
    if not args.skip_source:
        all_errors.extend(check_sources(REPO_ROOT))

    if args.arm_build_dir is not None:
        build_dir = args.arm_build_dir
        if not build_dir.is_absolute():
            build_dir = REPO_ROOT / build_dir
        all_errors.extend(check_arm_artifacts(build_dir))

    if all_errors:
        print("\n[FAIL] 红线检查未通过：", file=sys.stderr)
        for err in all_errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print("[PASS] 所有红线检查通过！")
    return 0


if __name__ == "__main__":
    sys.exit(main())
