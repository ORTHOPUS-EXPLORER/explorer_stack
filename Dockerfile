# Overridable ROS distro argument (generic)
ARG ROS_DISTRO=jazzy
## Only used for production-ready image
ARG ROS_USER=orthopus
ARG ROS_WS=/home/${ROS_USER}/src/

## Multi stage build

##  ---------------- Base / cache part ---------------- 
FROM osrf/ros:${ROS_DISTRO}-desktop AS explorer_cacher
ARG ROS_WS

# Overwrite apt-get defaults to prevent rosdep from installing optional packages
RUN rosdep update --rosdistro $ROS_DISTRO && \
    cat <<EOF > /etc/apt/apt.conf.d/docker-clean && apt-get update
APT::Install-Recommends "false";
APT::Install-Suggests "false";
EOF

WORKDIR ${ROS_WS}
COPY --exclude=build --exclude=install . ${ROS_WS}

# Derive build/exec dependencies into a /tmp/[build|exec]_dependencies.txt
# Taken from an official ROS image
RUN bash -e <<'EOF'
declare -A types=(
  [exec]="--dependency-types=build --dependency-types=exec --dependency-types=test --dependency-types=doc"
  [build]="--dependency-types=build --dependency-types=test")
for type in "${!types[@]}"; do
  rosdep install -y \
    --from-paths . \
    --ignore-src \
    --reinstall \
    --simulate \
    ${types[$type]} \
    | grep 'apt-get install' \
    | awk '{gsub(/'\''/,"",$4); print $4}' \
    | sort -u > /tmp/${type}_dependencies.txt
done
EOF


##  ---------------- Builder part (CI)---------------- 
# Lighter image for CI/CD
FROM amd64/ros:${ROS_DISTRO}-ros-base AS explorer_builder
LABEL org.opencontainers.image.source="https://github.com/ORTHOPUS-EXPLORER/explorer_stack"
LABEL org.opencontainers.image.description="CI/CD image for Orthopus Explorer project"
# LABEL org.opencontainers.image.licenses=

COPY --from=explorer_cacher /tmp/exec_dependencies.txt /tmp/exec_dependencies.txt
RUN --mount=type=cache,target=/etc/apt/apt.conf.d,from=explorer_cacher,source=/etc/apt/apt.conf.d \
    --mount=type=cache,target=/var/lib/apt/lists,from=explorer_cacher,source=/var/lib/apt/lists \
    --mount=type=cache,target=/var/cache/apt,sharing=locked \
    # Install build dependencies from rosdep
    < /tmp/exec_dependencies.txt xargs apt-get install -y --no-install-recommends \
    # CI build caching
    && apt install -y ccache


##  ---------------- Runner part (dev)---------------- 
FROM osrf/ros:${ROS_DISTRO}-desktop AS explorer_dev
LABEL org.opencontainers.image.source="https://github.com/ORTHOPUS-EXPLORER/explorer_stack"
LABEL org.opencontainers.image.description="Development image for Orthopus Explorer project"
# LABEL org.opencontainers.image.licenses=

# Needed for build script
ENV ROS_WS=/root/explorer_ws
RUN mkdir -p /root/explorer_ws
WORKDIR ${ROS_WS}

# Create volume to stores .ccache folder
RUN mkdir /root/.ccache
VOLUME /root/.ccache

COPY --chmod=0755 .devcontainer/set_device_permissions.sh /usr/local/bin
# Workspace build command, callable from anywhere: build_ros [extra colcon args]
COPY --chmod=0755 .devcontainer/build.sh /usr/local/bin/build_ros
# Doxygen documentation command: build_doc [--serve [PORT]]
COPY --chmod=0755 .devcontainer/build_doc.sh /usr/local/bin/build_doc

## Install latest Mesa version
RUN --mount=type=cache,target=/etc/apt/apt.conf.d,from=explorer_cacher,source=/etc/apt/apt.conf.d \
    --mount=type=cache,target=/var/lib/apt/lists,from=explorer_cacher,source=/var/lib/apt/lists \
    --mount=type=cache,target=/var/cache/apt,sharing=locked \
    apt install --no-install-recommends -y software-properties-common && \
    add-apt-repository -y ppa:kisak/turtle && \
    apt update && \
    apt upgrade -y

## Support / dev dependencies
RUN --mount=type=cache,target=/etc/apt/apt.conf.d,from=explorer_cacher,source=/etc/apt/apt.conf.d \
    --mount=type=cache,target=/var/lib/apt/lists,from=explorer_cacher,source=/var/lib/apt/lists \
    --mount=type=cache,target=/var/cache/apt,sharing=locked \
    apt install -y --no-install-recommends\
    bash-completion \
    can-utils \
    ccache \
    dbus \
    doxygen \
    gdb \
    graphviz \
    iproute2 \
    python3-pip \
    ros-${ROS_DISTRO}-plotjuggler \
    ros-${ROS_DISTRO}-plotjuggler-ros \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    terminator \
    tmux \
    vim

RUN cat <<EOT >> ~/.bashrc
if [ -f /etc/bash_completion ]; then
    . /etc/bash_completion
fi
EOT

# Control how far ROS nodes will try to discover each other: SUBNET|LOCALHOST|OFF|SYSTEM_DEFAULT
# Do not set LOCALHOST: issue about node seeing each other but message never arrives (in a case where multiple ros containers were launched).
# Rely on different DOMAIN_ID to not collides with people on the same network
ENV ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET"

RUN sed --in-place \
    # Source build (if exists) automatically
    -e '/^source .*/a [[ -f "${ROS_WS}/install/setup.bash" ]] && source "${ROS_WS}/install/setup.bash" --' \
    # Fix UID/GUID issue dynamically (issue about permissions when mounting folder)
    -e 's|^exec "$@"|sudo set_device_permissions.sh\n\
    "${@}"|' \
    /ros_entrypoint.sh

COPY --from=explorer_cacher /tmp/exec_dependencies.txt /tmp/
# Install build/exec dependencies from rosdep
RUN --mount=type=cache,target=/etc/apt/apt.conf.d,from=explorer_cacher,source=/etc/apt/apt.conf.d \
    --mount=type=cache,target=/var/lib/apt/lists,from=explorer_cacher,source=/var/lib/apt/lists \
    --mount=type=cache,target=/var/cache/apt,sharing=locked \
    ## Delete any clang related packages (latest version will be installed at next step)
    sed -i '/.*clang.*/d' /tmp/exec_dependencies.txt \
    && < /tmp/exec_dependencies.txt xargs apt-get install -y --no-install-recommends

# Install dev dependencies (clangd related)
RUN --mount=type=cache,target=/etc/apt/apt.conf.d,from=explorer_cacher,source=/etc/apt/apt.conf.d \
    --mount=type=cache,target=/var/lib/apt/lists,from=explorer_cacher,source=/var/lib/apt/lists \
    --mount=type=cache,target=/var/cache/apt,sharing=locked \
    apt-get install -y gosu wget \
    ## Install latest LLVM toolchain (clangd)
    && UBUNTU_CODENAME=$(lsb_release -c -s) \
    ## Fetch LLVM signing key into a dedicated keyring
    && install -d -m 0755 /etc/apt/keyrings \
    && wget --tries=5 --retry-connrefused --waitretry=5 -O /tmp/llvm-snapshot.gpg.key https://apt.llvm.org/llvm-snapshot.gpg.key \
    && gpg --dearmor --yes -o /etc/apt/keyrings/apt.llvm.org.gpg /tmp/llvm-snapshot.gpg.key \
    && chmod 0644 /etc/apt/keyrings/apt.llvm.org.gpg \
    && rm /tmp/llvm-snapshot.gpg.key \
    && echo "deb [signed-by=/etc/apt/keyrings/apt.llvm.org.gpg] http://apt.llvm.org/${UBUNTU_CODENAME}/ llvm-toolchain-${UBUNTU_CODENAME}-22 main" > /etc/apt/sources.list.d/llvm-toolchain.list \
    && apt-get update \
    # Install clang related packages
    && apt-get install -y --no-install-recommends clang-22 clang-tools-22 clang-22-doc libclang-common-22-dev libclang-22-dev libclang1-22 clang-format-22 python3-clang-22 clangd-22 clang-tidy-22 \
    && update-alternatives --install /usr/bin/clang clang /usr/bin/clang-22 22 \
    && update-alternatives --install /usr/bin/clang++ clang++ /usr/bin/clang++-22 22 \
    && update-alternatives --install /usr/bin/clang-tidy clang-tidy /usr/bin/clang-tidy-22 22 \
    && update-alternatives --install /usr/bin/clang-format clang-format /usr/bin/clang-format-22 22 \
    && update-alternatives --install /usr/bin/clangd clangd /usr/bin/clangd-22 22

# Install dev dependencies (ruff related)
RUN curl -LsSf https://astral.sh/ruff/install.sh | sh

RUN echo "echo 0 | sudo tee /proc/sys/kernel/yama/ptrace_scope" > /usr/local/bin/allow_ptrace_gdb.sh && chmod +x /usr/local/bin/allow_ptrace_gdb.sh


## ---------------- Runner part (prod) ----------------
FROM explorer_dev AS explorer_prod
LABEL org.opencontainers.image.description="Ready to uses image for Orthopus Explorer project"

ARG ROS_WS
ARG ROS_USER
ENV ROS_USER=${ROS_USER}
ENV ROS_WS=${ROS_WS}

# Setup passwordless sudoers for apt related commands
RUN echo "${ROS_USER} ALL=(ALL) NOPASSWD: /usr/bin/apt, /usr/bin/apt-get, /usr/bin/aptitude, /usr/bin/apt-fast, /usr/bin/add-apt-repository, /usr/local/bin/set_device_permissions.sh" >> /etc/sudoers

RUN useradd -m --no-log-init -r ${ROS_USER}

# Copy colcon config (no need to reinstall mixins)
RUN cp -r /root/.colcon /home/${ROS_USER} && \
    mkdir -p ${ROS_WS} && \
    chown -R ${ROS_USER}:${ROS_USER} /home/${ROS_USER}/.colcon ${ROS_WS}

WORKDIR ${ROS_WS}

COPY --chown=${ROS_USER}:${ROS_USER} --exclude=build --exclude=install --exclude=log . ${ROS_WS}

USER ${ROS_USER}

RUN . /opt/ros/$ROS_DISTRO/setup.sh && \
    colcon build --symlink-install --continue-on-error --mixin release