FROM osrf/ros:humble-desktop
ARG DEBIAN_FRONTEND=noninteractive

# --- system deps ---
RUN apt-get update && apt-get install -y --no-install-recommends \
      git curl sudo build-essential cmake python3-pip \
      python3-colcon-common-extensions \
      libeigen3-dev nlohmann-json3-dev \
      libgl1 libegl1 \
 && rm -rf /var/lib/apt/lists/*

# --- acados v0.5.4 (version tested by the dq_mpcc authors) ---
RUN git clone --branch v0.5.4 https://github.com/acados/acados.git /opt/acados \
 && cd /opt/acados && git submodule update --init --recursive \
 && cmake -S /opt/acados -B /opt/acados/build \
 && cmake --build /opt/acados/build -j"$(nproc)" --target install

# tera renderer baked in, so acados never downloads it during codegen
RUN mkdir -p /opt/acados/bin \
 && curl -fL -o /opt/acados/bin/t_renderer \
      https://github.com/acados/tera_renderer/releases/download/v0.2.0/t_renderer-v0.2.0-linux-amd64 \
 && chmod +x /opt/acados/bin/t_renderer

ENV ACADOS_SOURCE_DIR=/opt/acados
ENV LD_LIBRARY_PATH=/opt/acados/lib

# --- python deps (numpy<2: ROS Humble; mujoco<4: python 3.10;
#     scipy pinned above the apt 1.8; matplotlib stays the apt one, a pip copy breaks Axes3D) ---
RUN pip3 install --no-cache-dir "numpy<2" "scipy>=1.11,<1.16" casadi==3.7.2 "mujoco<4" \
      pandas optuna \
 && pip3 install --no-cache-dir -e /opt/acados/interfaces/acados_template

# --- non-root user with the host UID, so build/ and install/ are not root-owned ---
ARG UID=1000
ARG GID=1000
RUN groupadd -g ${GID} dev && useradd -m -u ${UID} -g ${GID} -s /bin/bash dev \
 && echo "dev ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/dev
USER dev
RUN echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> ~/.bashrc
WORKDIR /ws
