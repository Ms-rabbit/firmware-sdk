# Firmware SDK CI/CD 与 MR（PR）标准化落地指南

本文面向内网 **GitLab CE**（主分支 `master`），覆盖从零配置 **GitLab Runner**、开启仓库门禁到团队日常 MR 协作的完整步骤。

---

## 一、流水线 5 阶段检查规则

每次分支推送、`master` 合入或打 `vX.Y.Z` Tag 时，[.gitlab-ci.yml](../.gitlab-ci.yml) 会自动执行：

1. **`check`（快速静态门禁）**：
   - `convention-check`（[scripts/check_git_conventions.py](../scripts/check_git_conventions.py)）：校验分支命名（`master` 或 `feat|fix|refactor|docs|test|build|ci|chore|perf|hotfix/<desc>`）、Commit 规范（Conventional Commits）以及版本 Tag 与 `CMakeLists.txt` 版本一致性；
   - `redline-check`（[scripts/check_redlines.py](../scripts/check_redlines.py)）：禁止芯片/BSP/RTOS 头文件、禁止 `platform/` 反向引用 `sdk/*`、禁止库源码动态内存分配；
   - `format-check`（[scripts/check_format.py](../scripts/check_format.py)）：基于 `.clang-format` 仅检查增量改动行（初期 `allow_failure: true`）。
2. **`test`（PC 宿主机单测 + 内存消毒）**：
   - `host-unit-tests`：`host-linux` 全量编译与 `ctest`（含 C11 兼容、`noexcept/no-rtti` 门禁、GoogleTest 与端到端示例）；
   - `host-asan-ubsan`：`host-linux-asan` 开启 AddressSanitizer + UBSan 重跑全量单测，捕获越界与未定义行为。
3. **`cross-build` (`arm-cross-build-m33`)**：交叉编译 **Cortex-M33** 裸机静态库（后续 `master` 合入 M4F / M7 工具链后按同样格式补加对应 job），并用 `arm-none-eabi-nm` 审计产物确认零堆分配、零 C++ 异常符号，输出 `.text/.data/.bss` 体积汇总。
4. **`static-analysis` (`cppcheck`)**：扫描 `platform/src` 与 `components/src` 潜在警告/性能/可移植性问题（初期 `allow_failure: true`）。
5. **`release` (`release-package`)**：**仅在推送 `vX.Y.Z` 语义化版本 Tag 时自动触发**，打包头文件与 Cortex-M33 静态库为 `release/firmware-sdk-<tag>-m33.tar.gz`（保留 90 天）。

---

## 二、零基础手把手配置 GitLab Runner（Linux Shell 方案）

> **什么是 GitLab Runner？**
> GitLab 只管托管代码，Runner 就是一台跑 `.gitlab-ci.yml` 的 Linux 构建机（**可以直接装在运行 `gitlab.local` 的同一台 Linux 服务器，或任意一台内网 Ubuntu/Debian 机器上**）。采用 `shell` 执行器，无需安装 Docker。

### 第 1 步：确认内网域名可达并安装构建依赖

在 Linux 构建机上执行：

```bash
# 1. 确认本机能访问 gitlab.local（如不通，先在 /etc/hosts 添加 "<GitLab服务器IP> gitlab.local"）
curl -I http://gitlab.local

# 2. 安装编译器、CMake、ARM 交叉工具链、Python3、Git 及格式/静态分析工具
sudo apt-get update
sudo apt-get install -y \
    git \
    build-essential \
    cmake \
    python3 \
    clang-format \
    cppcheck \
    gcc-arm-none-eabi \
    libnewlib-arm-none-eabi \
    libstdc++-arm-none-eabi-newlib

# 3. 核验关键工具就绪（注意 cmake 版本需 >= 3.21）
cmake --version
g++ --version
arm-none-eabi-g++ --version
python3 --version
```

> 若系统是较老的 Ubuntu 20.04（apt 自带 CMake 3.16），请通过 `sudo snap install cmake --classic` 或 Kitware 官方源升级 CMake 到 `>= 3.21`。

### 第 2 步：安装 `gitlab-runner`

```bash
# 方式 A：官方 APT 源安装（推荐）
curl -L "https://packages.gitlab.com/install/repositories/runner/gitlab-runner/script.deb.sh" | sudo bash
sudo apt-get install -y gitlab-runner

# 方式 B：如果 APT 源受限，直接下载单文件二进制
# sudo curl -L --output /usr/local/bin/gitlab-runner \
#   "https://s3.dualstack.us-east-1.amazonaws.com/gitlab-runner-downloads/latest/binaries/gitlab-runner-linux-amd64"
# sudo chmod +x /usr/local/bin/gitlab-runner
# sudo useradd --comment 'GitLab Runner' --create-home gitlab-runner --shell /bin/bash
# sudo gitlab-runner install --user=gitlab-runner --working-directory=/home/gitlab-runner
# sudo gitlab-runner start
```

### 第 3 步：处理 Ubuntu Shell Runner 经典避坑（必做！）

Ubuntu 默认给新用户生成的 `/home/gitlab-runner/.bash_logout` 包含 `clear_console`，会导致 Shell Runner 每次准备环境直接报 `exit status 1`。执行下面一行删掉即可：

```bash
sudo rm -f /home/gitlab-runner/.bash_logout
```

### 第 4 步：在 GitLab 网页端获取 Runner Token

打开项目页面 `http://gitlab.local/chenshanyao/firmware-sdk`：

1. 左侧菜单进入 **Settings → CI/CD → Runners → Expand**；
2. 按 GitLab CE 版本获取 Token：
   - **GitLab CE 16.0+（新版）**：点击 **New project runner** → **Tags** 填 `firmware-sdk` → **Create runner** → 复制以 `glrt-` 开头的 **Runner authentication token**。
   - **GitLab CE 15.x 及以下（旧版）**：在 **Specific runners** 区域直接复制 **Registration token**。

### 第 5 步：在 Linux 构建机注册并启动 Runner

执行 `sudo gitlab-runner register`，按提示逐行输入：

```text
Enter the GitLab instance URL:
  -> http://gitlab.local

Enter the registration token:          # 新版 16+ 请直接运行: sudo gitlab-runner register --url http://gitlab.local --token glrt-xxxx
  -> 粘贴第 4 步复制的 Token

Enter a description for the runner:
  -> firmware-sdk-linux-shell

Enter tags for the runner:             # 新版 16+ 如已在网页填过会自动跳过
  -> firmware-sdk

Enter an executor:
  -> shell
```

启动并验证服务状态：

```bash
sudo gitlab-runner restart
sudo gitlab-runner verify
sudo gitlab-runner status
```

回到 GitLab 网页端 **Settings → CI/CD → Runners** 刷新，看到 Runner 亮起**绿色圆点（Online）**即大功告成。

> **可选调优**：如果机器核数充足，可编辑 `/etc/gitlab-runner/config.toml` 把顶部的 `concurrent = 1` 改为 `concurrent = 3`，这样 `cross-build` 阶段的 M33 / M4F / M7 三个交叉编译任务可以真正并行跑完。

---

<details>
<summary>进阶：后续如何平滑升级为 Docker Runner（环境完全隔离）</summary>

仓库已预留 [ci/Dockerfile](../ci/Dockerfile)，后续多项目共用同一台构建机时：
1. `docker build --build-arg USE_CN_MIRROR=1 -t firmware-sdk-ci:latest -f ci/Dockerfile .`
2. 注册一个新的 `docker` Executor Runner，并在 `/etc/gitlab-runner/config.toml` 的 `[runners.docker]` 下配置 `pull_policy = ["if-not-present"]` 与 `extra_hosts = ["gitlab.local:<GITLAB_IP>"]`；
3. 取消 `.gitlab-ci.yml` 中 `# image: firmware-sdk-ci:latest` 的注释即可无痛切换。

</details>

---

## 三、GitLab CE 仓库 3 项一次性门禁设置

在 GitLab 项目 `http://gitlab.local/chenshanyao/firmware-sdk` 中完成以下配置：

1. **保护 `master` 分支**（禁止任何人直接 push 到主干）
   - 路径：**Settings → Repository → Protected branches → Expand**
   - 对 `master` 设置：
     - `Allowed to merge`：`Maintainers`（或 `Developers + Maintainers`，视团队审批策略定）
     - `Allowed to push and merge`：**`No one`**
     - `Allowed to force push`：**关闭**

2. **开启 MR 合入门禁**
   - 路径：**Settings → Merge requests**
   - 勾选 **`Pipelines must succeed`**（CI 不绿不允许点击 Merge）
   - 勾选 **`All threads must be resolved`**（Review 评论未解决不允许合并）
   - 推荐 **Squash commits when merging** 设为 `Encourage` 或 `Require`（合并时压成一条规范提交，主干历史整洁）
   - 勾选 **Enable "Delete source branch" option by default**（合并后自动清理临时分支）

3. **默认 MR 模板**
   - 本仓库已内置 [.gitlab/merge_request_templates/Default.md](../.gitlab/merge_request_templates/Default.md)，无需额外设置，团队成员每次点击 **New merge request** 都会自动带出标准化检查清单。

---

## 四、团队日常 MR 标准流程

### 1. 分支与提交规范
- **分支命名**：`<type>/<module>-<short-desc>`，例如：
  - `feat/motor-tmc6460-diag`
  - `fix/comm-canfd-dlc`
  - `docs/ci-runner-guide`
- **Commit 信息（Conventional Commits）**：`<type>(<scope>): <简明描述>`
  - 常用 type：`feat`、`fix`、`refactor`、`docs`、`test`、`build`、`ci`、`chore`
  - 示例：`feat(motion): add quintic trajectory jerk limit`

### 2. 提交前本地一键预检（Windows PowerShell）

> **Windows 环境前置要求**：
> - MinGW-w64 推荐 **`posix` 线程模型**或 **GCC 13+ UCRT 版**（可用 `g++ -v 2>&1 | Select-String "Thread model"` 检查；老版 GCC 8.x `win32` 线程模型会自动跳过并发用例）；
> - 全部检查脚本已适配中文 PowerShell（cp936/GBK），如需统一 UTF-8 输出也可预先设置 `$env:PYTHONUTF8 = 1`；
> - 如需在本地跑 `check_format.py`，需安装 `clang-format >= 15`。

在推送分支提 MR 前，建议在本地先跑一遍，30 秒内提前发现问题：

```powershell
# 1. 分支/Commit 规范 + 源码架构红线 + 增量格式检查
python scripts/check_git_conventions.py
python scripts/check_redlines.py
python scripts/check_format.py

# 2. PC 宿主机单测与端到端示例
cmake --preset host-mingw
cmake --build --preset host-mingw --parallel
ctest --preset host-mingw --output-on-failure

# 3. ARM 交叉编译与产物符号审计
cmake --preset arm-cortex-m33
cmake --build --preset arm-cortex-m33 --parallel
python scripts/check_redlines.py --skip-source --arm-build-dir build/arm-cortex-m33
```

### 3. 提 MR 到合入
1. 推送个人分支：`git push -u origin feat/<module>-<desc>`
2. 在 GitLab 点击 **Create merge request**，目标分支选 `master`，按自动填充的模板勾选自查项并指定 Reviewer；
3. 等待 CI 流水线 3 个阶段全绿，Reviewer 评审通过并关闭所有讨论；
4. 点击 **Merge** 合入 `master`（自动删除源分支）；
5. 达到里程碑时在 `master` 打语义化版本 Tag（如 `git tag -a v0.2.0 -m "release v0.2.0" && git push origin v0.2.0`），通知各板卡仓更新 Submodule 指针。

---

## 五、后续演进路线（Phase 2 / Phase 3）

最小可用版稳定运行 1~2 周后，可按需平滑叠加以下能力到 `.gitlab-ci.yml`：

1. **ASan + UBSan 内存消毒单测**：在 `host-linux` 之外增加 `host-linux-asan` Job，专门捕获数组越界与未定义行为；
2. **代码格式增量门禁**：引入 `.clang-format`，仅检查 MR 改动文件/行，不一次性改存量代码；
3. **静态分析**：利用已开启的 `compile_commands.json` 接入 `clang-tidy` / `cppcheck`；
4. **单测覆盖率可视化**：引入 `gcovr` 导出 Cobertura XML，在 MR diff 中直接展示新增代码行覆盖率；
5. **Tag 自动发布**：匹配 `v*.*.*` Tag 时自动校验 `CMakeLists.txt` 版本号并生成 GitLab Release 与预编译归档。
