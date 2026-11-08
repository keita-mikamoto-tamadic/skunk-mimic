# CloudXR runtime + dora XR 入力ノード (Meta Quest / Isaac Teleop a.k.a. IsaacCapture)。
# ~/ros_for_isaaclab/xr_ws からの移植 (ROS 非依存のまま)。1 イメージを 2 サービスで使う:
#   cloudxr  — CloudXR ランタイム (--setup-oob: HMD を被らずに adb でセットアップ)
#   xr_input — dora ノード (OpenXR クライアントとして ~/.cloudxr 経由で attach し、
#              クラッチテレオペの TcpCommand を出す)
#
# dora は skunk-mimic の採用コミットとソースビルドで一致させる (docs/dora-upgrade.md)。

ARG DORA_COMMIT=fd1f050b48d8dd943c1764e8e73631e8c310866b

# ---- dora python wheel (docker_isaaclab と同じレシピ) --------------------------------
FROM rust:1.88-bookworm AS dora
ARG DORA_COMMIT
RUN apt-get update && apt-get install -y --no-install-recommends python3-venv && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv /opt/maturin && /opt/maturin/bin/pip install --no-cache-dir maturin
RUN git init /dora && git -C /dora fetch --depth 1 https://github.com/dora-rs/dora.git ${DORA_COMMIT} \
    && git -C /dora checkout FETCH_HEAD
WORKDIR /dora
# abi3 (Python >= 3.11) wheel
RUN /opt/maturin/bin/maturin build --release -m apis/python/node/Cargo.toml -o /wheels

# ---- CloudXR runtime + クライアント -----------------------------------------------
FROM ubuntu:24.04

ARG USER_UID=1000
ARG USER_GID=1000
# Pinned: ヘッドセットの web クライアント URL がバージョンごとなので固定
ARG ISAACTELEOP_VERSION=1.4.145

ENV DEBIAN_FRONTEND=noninteractive

# adb: ヘッドセット自動化 (--setup-oob)。ホストと同じ Ubuntu パッケージなので、コンテナ内の
# クライアントがホストの adb サーバ (tcp:5037, host network) に接続する
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates curl libvulkan1 libegl1 libgl1 libatomic1 adb \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /etc/vulkan/icd.d /usr/share/glvnd/egl_vendor.d \
    && printf '{"file_format_version": "1.0.0", "ICD": {"library_path": "libGLX_nvidia.so.0", "api_version": "1.3.194"}}\n' \
        > /etc/vulkan/icd.d/nvidia_icd.json \
    && printf '{"file_format_version": "1.0.0", "ICD": {"library_path": "libEGL_nvidia.so.0"}}\n' \
        > /usr/share/glvnd/egl_vendor.d/10_nvidia.json
ENV NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    VK_DRIVER_FILES=/etc/vulkan/icd.d/nvidia_icd.json

COPY --from=ghcr.io/astral-sh/uv:0.13.1 /uv /uvx /usr/local/bin/
ENV UV_PYTHON_INSTALL_DIR=/opt/uv-python
RUN uv venv --python 3.12 /opt/xr-venv \
    && VIRTUAL_ENV=/opt/xr-venv uv pip install --no-cache \
        "isaacteleop[cloudxr]==${ISAACTELEOP_VERSION}" scipy pyarrow
ENV PATH=/opt/xr-venv/bin:$PATH

# dora python ノード API (xr_input 用)。--no-deps: numpy/pyarrow は isaacteleop 側の
# 制約 (numpy<2) を壊さない
RUN --mount=type=bind,from=dora,source=/wheels,target=/tmp/dora-wheels \
    VIRTUAL_ENV=/opt/xr-venv uv pip install --no-cache --no-deps /tmp/dora-wheels/*.whl

# IsaacTeleop → IsaacCapture 改名で旧 URL が 404 のため上書き。上流が追従したら削除
ENV TELEOP_WEB_CLIENT_BASE=https://nvidia.github.io/IsaacCapture/client/v${ISAACTELEOP_VERSION}/

# ホスト UID/GID (共有 ~/.cloudxr の所有権をホストに合わせる)
RUN if id -u ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
    && groupadd --gid ${USER_GID} xr \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash xr
USER xr
