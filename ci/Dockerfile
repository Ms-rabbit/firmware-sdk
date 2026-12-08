# =============================================================================
# Firmware SDK CI 构建镜像 (Ubuntu 24.04 LTS)
# 预装：Host GCC/G++、CMake 3.28+、ARM Cortex-M 裸机交叉工具链、Python3、Git
#
# 构建方式（在安装 GitLab Runner 的 Linux 机器上执行一次即可）：
#   docker build -t firmware-sdk-ci:latest -f ci/Dockerfile .
#
# 若内网访问官方 Ubuntu 源较慢，可开启国内镜像源构建：
#   docker build --build-arg USE_CN_MIRROR=1 -t firmware-sdk-ci:latest -f ci/Dockerfile .
# =============================================================================

FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
ARG USE_CN_MIRROR=0

RUN if [ "${USE_CN_MIRROR}" = "1" ]; then \
        sed -i 's|http://archive.ubuntu.com|http://mirrors.tuna.tsinghua.edu.cn|g; s|http://security.ubuntu.com|http://mirrors.tuna.tsinghua.edu.cn|g' /etc/apt/sources.list.d/ubuntu.sources; \
    fi && \
    apt-get update && \
    apt-get install -y --no-install-recommends \
        ca-certificates \
        git \
        build-essential \
        cmake \
        ninja-build \
        python3 \
        gcc-arm-none-eabi \
        libnewlib-arm-none-eabi \
        libstdc++-arm-none-eabi-newlib && \
    rm -rf /var/lib/apt/lists/*

# 验证关键工具在镜像内全部就绪
RUN cmake --version && \
    g++ --version && \
    arm-none-eabi-g++ --version && \
    python3 --version
