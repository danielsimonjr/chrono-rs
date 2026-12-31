FROM ubuntu:24.04@sha256:541f4bc68ba6724c7bbf055e3f8e9fd1be134f690a5521a22e7904249ed82f09
# CI image for the chrono-rs native and golden-test jobs on the Lambda A10 self-hosted runners.
# The A10 host runs Ubuntu 22.04 (glibc 2.35), whose libm gives slightly different results from the
# glibc 2.39 on GitHub-hosted Ubuntu 24.04 runners; the checked-in C++ references assume glibc 2.39.
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential binutils ca-certificates ccache curl git libeigen3-dev ninja-build pkg-config \
      python3 sudo tar unzip xz-utils \
    && rm -rf /var/lib/apt/lists/*
# Toolchain copies of what the A10 runner account has on the host (Rust 1.100.0 via rustup, CMake 3.31.12, Node 22).
# Build context: copies of the A10 runner account's toolchains, so the image matches the host setup:
#   cp -a /home/runner/.rustup rustup && cp -a /home/runner/.cargo cargo && cp -a /opt/cmake-3.31.12 cmake && cp /usr/local/bin/node node
#   docker build -t chrono-ci:24.04 . && docker tag chrono-ci:24.04 localhost:5000/chrono-ci:24.04 && docker push localhost:5000/chrono-ci:24.04
# The runner always pulls job images, so the image is served from a registry on localhost:5000 of the A10.
COPY rustup /usr/local/rustup
COPY cargo /usr/local/cargo
COPY cmake /opt/cmake-3.31.12
COPY node /usr/local/bin/node
# Same uid/gid as the runner account and its shared build group, so files written to the mounted
# ccache and workspace belong to runner:chronobuild.
RUN ln -sf /opt/cmake-3.31.12/bin/cmake /usr/local/bin/cmake \
    && ln -sf /opt/cmake-3.31.12/bin/ctest /usr/local/bin/ctest \
    && ln -sf /opt/cmake-3.31.12/bin/cpack /usr/local/bin/cpack \
    && groupadd -g 1002 chronobuild \
    && useradd -m -u 1001 -g 1002 -s /bin/bash runner \
    && chown -R 1001:1002 /usr/local/rustup /usr/local/cargo \
    && chmod -R g+rwX /usr/local/rustup /usr/local/cargo
ENV RUSTUP_HOME=/usr/local/rustup \
    CARGO_HOME=/usr/local/cargo \
    PATH=/usr/local/cargo/bin:/usr/lib/ccache:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    CCACHE_DIR=/var/cache/chrono-ccache \
    CCACHE_MAXSIZE=50G \
    LANG=C.UTF-8
