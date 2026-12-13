# syntax=docker/dockerfile:1.7
# le_planners: everything builds and runs inside this image. Stages:
#   base         toolchain, system libraries, Bazelisk
#   rerun-sdk    Rerun C++ SDK (with bundled Arrow) -> /opt/rerun
#   fastdownward fast-downward classical planner     -> /opt/fast-downward
#   dev          base + SDKs + dev tools + non-root user (VS Code devcontainer)
#   build        dev + sources, bazel build --config=release
#   runtime      slim image with the binaries, configs and data
ARG UBUNTU=ubuntu:24.04
# One version for the C++ SDK (rerun-sdk stage) and the viewer (dev stage):
# a viewer reads only the data of its own version.
ARG RERUN_VERSION=0.22.1

# ---------------------------------------------------------------- base ----
FROM ${UBUNTU} AS base
ARG BAZELISK_VERSION=v1.25.0
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential g++-13 cmake ninja-build git curl ca-certificates \
        python3 python3-pip python3-venv unzip zip pkg-config \
        libbullet-dev \
    && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL -o /usr/local/bin/bazel \
        "https://github.com/bazelbuild/bazelisk/releases/download/${BAZELISK_VERSION}/bazelisk-linux-$(dpkg --print-architecture)" \
    && chmod +x /usr/local/bin/bazel

# ----------------------------------------------------------- rerun-sdk ----
FROM base AS rerun-sdk
ARG RERUN_VERSION
RUN curl -fsSL -o /tmp/rerun_cpp_sdk.zip \
        "https://github.com/rerun-io/rerun/releases/download/${RERUN_VERSION}/rerun_cpp_sdk.zip" \
    && unzip -q /tmp/rerun_cpp_sdk.zip -d /tmp \
    && cmake -S /tmp/rerun_cpp_sdk -B /tmp/rerun-build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/rerun \
        -DRERUN_DOWNLOAD_AND_BUILD_ARROW=ON -DRERUN_ARROW_LINK_SHARED=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    && cmake --build /tmp/rerun-build \
    && cmake --install /tmp/rerun-build \
    && find /tmp/rerun-build -name '*.a' -path '*arrow*' -exec cp {} /opt/rerun/lib/ \; \
    && rm -rf /tmp/rerun_cpp_sdk* /tmp/rerun-build

# -------------------------------------------------------- fastdownward ----
FROM base AS fastdownward
ARG FAST_DOWNWARD_TAG=release-24.06.1
RUN git clone --depth 1 --branch ${FAST_DOWNWARD_TAG} https://github.com/aibasel/downward.git /opt/fast-downward \
    && cd /opt/fast-downward && python3 build.py release \
    && rm -rf /opt/fast-downward/.git /opt/fast-downward/builds/release/search/CMakeFiles

# ----------------------------------------------------------------- dev ----
FROM base AS dev
ARG USER_UID=1000
ARG USER_GID=1000
ARG USERNAME=dev
RUN apt-get update && apt-get install -y --no-install-recommends \
        clang-format clang-tidy clangd gdb sudo \
    && rm -rf /var/lib/apt/lists/*
COPY --from=rerun-sdk /opt/rerun /opt/rerun
COPY --from=fastdownward /opt/fast-downward /opt/fast-downward
# The Rerun viewer, served to the browser by ./le run --viz (scripts/le_launch.py).
ARG RERUN_VERSION
RUN python3 -m venv /opt/rerun-viewer \
    && /opt/rerun-viewer/bin/pip install --no-cache-dir "rerun-sdk==${RERUN_VERSION}" \
    && ln -s /opt/rerun-viewer/bin/rerun /usr/local/bin/rerun
# ubuntu:24.04 ships a user with UID 1000 ("ubuntu"): reuse or create.
RUN if getent passwd ${USER_UID} >/dev/null; then \
        usermod -l ${USERNAME} -d /home/${USERNAME} -m "$(getent passwd ${USER_UID} | cut -d: -f1)"; \
    else \
        groupadd -g ${USER_GID} ${USERNAME} 2>/dev/null || true; \
        useradd -m -u ${USER_UID} -g ${USER_GID} -s /bin/bash ${USERNAME}; \
    fi \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    # compose mounts the bazel-cache volume here; a missing dir makes it root-owned.
    && install -d -o ${USER_UID} -g ${USER_GID} /home/${USERNAME}/.cache
ENV LE_FAST_DOWNWARD=/opt/fast-downward/fast-downward.py
USER ${USERNAME}
# Rerun collects usage statistics by default; this is a local tool.
RUN rerun analytics disable >/dev/null
WORKDIR /workspace

# --------------------------------------------------------------- build ----
FROM dev AS build
ARG USER_UID=1000
ARG USER_GID=1000
COPY --chown=${USER_UID}:${USER_GID} . /workspace
RUN --mount=type=cache,target=/home/dev/.cache/bazel,uid=${USER_UID} \
    bazel build --config=release //apps/le_demo //apps/le_tools //apps/le_bench \
    && mkdir -p /tmp/le_planners/bin \
    && cp bazel-bin/apps/le_demo/le_demo bazel-bin/apps/le_tools/le_tools bazel-bin/apps/le_bench/le_bench /tmp/le_planners/bin/

# ------------------------------------------------------------- runtime ----
FROM ${UBUNTU} AS runtime
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 libbullet-dev libstdc++6 ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY --from=fastdownward /opt/fast-downward /opt/fast-downward
COPY --from=build /tmp/le_planners/bin/ /usr/local/bin/
COPY configs /opt/le_planners/configs
COPY data /opt/le_planners/data
COPY benchmarks /opt/le_planners/benchmarks
ENV LE_DATA_DIR=/opt/le_planners \
    LE_FAST_DOWNWARD=/opt/fast-downward/fast-downward.py
WORKDIR /workspace
ENTRYPOINT ["le_demo"]
CMD ["--list"]
