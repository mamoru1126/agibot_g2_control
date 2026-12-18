# C++ アプリのビルドと実行、Isaac Sim 用 URDF の生成に使う ROS 2 イメージ。
# compose.yaml の ros サービスから使います (docs/isaac_sim.md)。
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}

ARG ROS_DISTRO
ARG USER_UID=1000
ARG USER_GID=1000

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-pinocchio \
      ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-web-video-server \
      libopencv-dev \
      ffmpeg \
      python3-scipy \
      python3-yaml \
      libyaml-cpp-dev \
      libgtest-dev \
      libeigen3-dev \
      cmake \
      g++ \
      git \
      ca-certificates \
 && rm -rf /var/lib/apt/lists/*

# ホストのユーザーと同じ UID / GID で動かし、/work (リポジトリ) に作るファイルの所有者を揃える。
# Ubuntu 24.04 ベースのイメージには UID 1000 の ubuntu ユーザーがいるので先に削除する。
RUN if getent passwd ubuntu > /dev/null; then userdel -r ubuntu 2> /dev/null || userdel ubuntu; fi \
 && if ! getent group "${USER_GID}" > /dev/null; then groupadd -g "${USER_GID}" g2; fi \
 && useradd -m -u "${USER_UID}" -g "${USER_GID}" -s /bin/bash g2

USER g2
WORKDIR /work
