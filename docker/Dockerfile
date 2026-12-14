# PX4 SITL + Gazebo Harmonic (headless) + ROS 2 Jazzy workspace in one image.
#
#   docker build -f docker/Dockerfile -t px4-offboard-autonomy .
#   docker run --rm px4-offboard-autonomy                # headless SITL smoke test
#   docker run --rm -v $PWD/out:/ws/vnv_out px4-offboard-autonomy vnv-sitl
#                                                        # SITL V&V scenarios + matrix
#   docker run --rm -it px4-offboard-autonomy bash       # shell with everything sourced
#
# Three stages keep the final image small: PX4 and the XRCE-DDS agent are built
# in `px4`, the ROS workspace in `ws`, and only their run-time artefacts are
# copied into `runtime`.

ARG ROS_DISTRO=jazzy
ARG PX4_TAG=v1.16.2
ARG XRCE_AGENT_TAG=v2.4.3
# Parallel compile jobs (GitHub-hosted runners have 4 cores).
ARG BUILD_JOBS=4

# ----------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS px4
ARG PX4_TAG
ARG XRCE_AGENT_TAG
ARG BUILD_JOBS
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
      git ninja-build ccache python3-pip python3-empy python3-jinja2 python3-jsonschema \
      python3-yaml python3-toml python3-packaging python3-numpy python3-lxml \
      libopencv-dev ros-${ROS_DISTRO}-ros-gz-sim \
    && pip3 install --break-system-packages --no-cache-dir kconfiglib pyros-genmsg future \
    && rm -rf /var/lib/apt/lists/*

# PX4: shallow clone of the pinned release. NuttX is not needed for SITL.
RUN git clone --depth 1 --branch ${PX4_TAG} --recurse-submodules --shallow-submodules -j4 \
      https://github.com/PX4/PX4-Autopilot.git /src/PX4-Autopilot \
    && cd /src/PX4-Autopilot \
    && git submodule deinit -f platforms/nuttx/NuttX/nuttx platforms/nuttx/NuttX/apps \
    && rm -rf .git/modules/platforms/nuttx
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cd /src/PX4-Autopilot \
    && cmake -S . -B build/px4_sitl_default -G Ninja -DCONFIG=px4_sitl_default \
    && ninja -j${BUILD_JOBS} -C build/px4_sitl_default
# Stage only what SITL needs at run time, with the same layout as a checkout.
RUN mkdir -p /opt/px4/build/px4_sitl_default /opt/px4/Tools/simulation/gz \
      /opt/px4/src/modules/simulation/gz_bridge /opt/px4/build/px4_sitl_default/src/modules/simulation \
    && cd /src/PX4-Autopilot \
    && cp -a build/px4_sitl_default/bin build/px4_sitl_default/etc /opt/px4/build/px4_sitl_default/ \
    && cp -a build/px4_sitl_default/src/modules/simulation/gz_plugins \
         /opt/px4/build/px4_sitl_default/src/modules/simulation/ \
    && find /opt/px4/build/px4_sitl_default/src/modules/simulation/gz_plugins -type f ! -name '*.so' -delete \
    && mkdir -p /opt/px4/build/px4_sitl_default/OpticalFlow/install \
    && cp -a build/px4_sitl_default/OpticalFlow/install/lib /opt/px4/build/px4_sitl_default/OpticalFlow/install/ \
    && cp -a Tools/simulation/gz/models Tools/simulation/gz/worlds /opt/px4/Tools/simulation/gz/ \
    && cp -a src/modules/simulation/gz_bridge/server.config /opt/px4/src/modules/simulation/gz_bridge/

# Micro XRCE-DDS Agent (the version PX4's documentation pins).
RUN git clone --depth 1 -b ${XRCE_AGENT_TAG} https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /src/agent \
    && cmake -S /src/agent -B /src/agent/build -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=/opt/xrce-agent \
    && cmake --build /src/agent/build -j${BUILD_JOBS} \
    && cmake --install /src/agent/build \
    && rm -rf /opt/xrce-agent/include /opt/xrce-agent/share

# ----------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS ws
ARG BUILD_JOBS
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends python3-vcstool git \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY dependencies.repos .
RUN mkdir -p src && vcs import --shallow src < dependencies.repos
COPY src/ src/
RUN apt-get update && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/*
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && MAKEFLAGS=-j${BUILD_JOBS} colcon build --merge-install --parallel-workers ${BUILD_JOBS} --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# ----------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS runtime
ARG ROS_DISTRO
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# Run-time dependencies: Gazebo Harmonic (via ros_gz), OSQP, launch_testing,
# and the Python stack used by the recorder / analysis.
COPY --from=ws /ws/src /tmp/src
RUN apt-get update && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths /tmp/src --ignore-src -y --rosdistro ${ROS_DISTRO} \
         --dependency-types exec --dependency-types test \
    && apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-ros-gz-sim python3-yaml \
         python3-pip \
         libopencv-core406t64 libopencv-imgproc406t64 libopencv-video406t64 libopencv-calib3d406t64 \
         libopencv-features2d406t64 libopencv-dnn406t64 libopencv-flann406t64 \
    && pip3 install --break-system-packages --no-cache-dir pyulog \
    && rm -rf /var/lib/apt/lists/* /tmp/src
COPY --from=px4 /opt/px4 /opt/px4
COPY --from=px4 /opt/xrce-agent /opt/xrce-agent
COPY --from=ws /ws/install /ws/install
COPY docker/entrypoint.sh /entrypoint.sh
# V&V: requirements, requirement-linked tests, telemetry analyzer and runner script.
COPY requirements/ /ws/requirements/
COPY vnv/ /ws/vnv/
COPY tools/ /ws/tools/
COPY scripts/ /ws/scripts/
ENV PX4_DIR=/opt/px4 \
    XRCE_AGENT=/opt/xrce-agent/bin/MicroXRCEAgent \
    PX4_SITL_REQUIRED=1 \
    LD_LIBRARY_PATH=/opt/px4/build/px4_sitl_default/OpticalFlow/install/lib
# The agent bundles its own Fast DDS; sitl.launch.py puts /opt/xrce-agent/lib on
# LD_LIBRARY_PATH for the agent process only, so ROS nodes keep Jazzy's copy.
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["smoke-test"]
