FROM ros:lyrical-perception-resolute

# Everything cloned or pip-installed below is pinned, so a rebuild produces the
# same software as the last one. To update something, change its pin here.
# camera_ros is not used by the robot today (the Hailo container owns the RGB camera)
ARG CAMERA_ROS_COMMIT=9a48529d2fe86f08bd2e20729040599f06b79414
# Must match the hailo_tappas_ros2 container that publishes the detections
ARG HAILO_TAPPAS_ROS2_COMMIT=8fce2b3c80a292ebc1aca038b45e3e23f6bd758a
ARG MICRO_ROS_SETUP_COMMIT=5b43336244f1386521714140f4c145f02cb5bd9c
ARG MICRO_ROS_AGENT_COMMIT=ec49833fb1513a8e04fef7b94a0789d78d34f96b
ARG MICRO_ROS_MSGS_COMMIT=a7921c15229beab8b066c117f81d5d8f75e0c014
# spatio_temporal_voxel_layer tag 2.7.0 (the apt version), rebuilt with a patch
ARG STVL_COMMIT=8902ff0eb0bc441fc5648e65eed979a3be773017
# Voice (rainbow_voice): pip packages and model files, each checked by SHA-256
ARG ONNXRUNTIME_VERSION=1.32.0
ARG WEBRTCVAD_WHEELS_VERSION=2.0.14.post1
ARG VOSK_VERSION=0.3.44
ARG SRT_VERSION=3.5.3
ARG OPENWAKEWORD_MODELS=https://github.com/dscripka/openWakeWord/releases/download/v0.5.1
ARG VOSK_MODEL=vosk-model-small-en-us-0.15

ENV ROS_DISTRO=lyrical
ENV LANG=en_US.UTF-8

SHELL ["/bin/bash", "-c"]

# Bring the base image up to the current ROS sync first. ROS packages are
# released in synchronised batches; installing new packages on top of an older
# batch can mix incompatible versions. (Ubuntu and ROS apt packages are the one
# thing not pinned in this file.)
RUN apt-get update && apt-get upgrade -y

RUN mkdir -p /colcon_ws/src

RUN apt-get update && apt-get install -y --no-install-recommends \
    libi2c-dev \
    i2c-tools \
    ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-xacro \
    ros-$ROS_DISTRO-tf2 \
    ros-$ROS_DISTRO-tf2-msgs \
    ros-$ROS_DISTRO-teleop-twist-keyboard \
    gdbserver \
    gdb \
    ros-$ROS_DISTRO-bno055 \
    ros-$ROS_DISTRO-robot-localization

# # Install libcamera -Start
# (v0.3.1 relies on <cstdint> coming in through other headers; GCC on Ubuntu 26.04
# no longer does that: -include cstdint; its newer warnings must not fail the build)
RUN apt-get update && apt-get install -y --no-install-recommends \
    apt-utils \
    python3 python3-dev python3-pip git python3-jinja2 \
    libgnutls28-dev openssl libtiff5-dev pybind11-dev liblttng-ust-dev \
    cmake ninja-build \
    python3-yaml python3-ply python3-pip libyaml-dev \
    libglib2.0-dev libgstreamer-plugins-base1.0-dev
    
RUN pip3 install --break-system-packages --user meson==1.7.0
ENV PATH="$PATH:/root/.local/bin/"

RUN cd / && git clone https://github.com/raspberrypi/libcamera.git --branch v0.3.1+rpt20240906 && \
    cd /libcamera && \
    meson setup build --buildtype=release \
    -Dpipelines=rpi/vc4,rpi/pisp \
    -Dipas=rpi/vc4,rpi/pisp -Dv4l2=true \
    -Dgstreamer=enabled \
    -Dtest=false \
    -Dlc-compliance=disabled \
    -Dcam=disabled \
    -Dqcam=disabled \
    -Ddocumentation=disabled \
    -Dpycamera=enabled \
    -Dcpp_args="['-include', 'cstdint']" -Dwerror=false && \
    ninja -C build && \
    ninja -C build install
# Install libcamera -End

# Install rpicam-apps
RUN apt-get update && apt-get install -y --no-install-recommends \
    cmake libboost-program-options-dev libdrm-dev libexif-dev && \
    cd / && git clone https://github.com/raspberrypi/rpicam-apps.git --branch v1.5.1 && \
    cd /rpicam-apps && \
    meson setup build -Denable_libav=disabled -Denable_drm=enabled -Denable_egl=disabled -Denable_qt=disabled -Denable_opencv=disabled -Denable_tflite=disabled && \
    meson compile -C build && \
    /root/.local/bin/meson install -C build && \
    ldconfig

RUN cd /colcon_ws/src && \
    git clone https://github.com/christianrauch/camera_ros.git && \
    git -C camera_ros checkout $CAMERA_ROS_COMMIT && \
    cd /colcon_ws && source /opt/ros/$ROS_DISTRO/setup.bash && colcon build --symlink-install && \
    echo "source /colcon_ws/install/setup.bash" >> ~/.bashrc

RUN apt-get update && apt-get install -y \
    ros-$ROS_DISTRO-joint-state-publisher \
    ros-$ROS_DISTRO-slam-toolbox \
    ros-$ROS_DISTRO-navigation2 \
    ros-$ROS_DISTRO-nav2-bringup \
    ros-$ROS_DISTRO-spatio-temporal-voxel-layer

# STVL 2.7.0 never activates its voxel_grid publisher on Lyrical's Nav2 (lifecycle
# publishers start inactive), so /local_costmap/voxel_grid stayed silent (the phone
# page's voxels; marking was fine): patches/stvl-activate-voxel-publisher.patch, built
# into /colcon_ws, which rainbow_launch.sh sources over /opt/ros (apt's copy stays for
# its dependencies, openvdb_vendor among them)
COPY patches/stvl-activate-voxel-publisher.patch /tmp/
RUN apt-get update && apt-get install -y libopenvdb-dev libpcl-dev && \
    source /opt/ros/$ROS_DISTRO/setup.bash && \
    cd /colcon_ws/src && \
    git clone https://github.com/SteveMacenski/spatio_temporal_voxel_layer.git && \
    git -C spatio_temporal_voxel_layer checkout $STVL_COMMIT && \
    git -C spatio_temporal_voxel_layer apply /tmp/stvl-activate-voxel-publisher.patch && \
    cd /colcon_ws && colcon build --packages-select spatio_temporal_voxel_layer \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

# rainbow_brain's link to the Mac agent (WebSocket server)
RUN apt-get update && apt-get install -y --no-install-recommends python3-websockets

# Voice (rainbow_voice): arecord for the ReSpeaker; wake words on onnxruntime with
# openWakeWord's models (not its package: it wants scipy, scikit-learn and a
# tflite-runtime without a Python 3.12 build); webrtcvad; Vosk for local commands.
# All pip installs are --no-deps (their dependencies come from apt, numpy too), so
# pip cannot upgrade anything underneath ROS.
RUN apt-get update && apt-get install -y --no-install-recommends \
        alsa-utils curl python3-cffi python3-requests python3-tqdm unzip && \
    pip3 install --break-system-packages --no-deps onnxruntime==$ONNXRUNTIME_VERSION \
        webrtcvad-wheels==$WEBRTCVAD_WHEELS_VERSION vosk==$VOSK_VERSION srt==$SRT_VERSION
RUN mkdir -p /opt/rainbow/voice && cd /opt/rainbow/voice && \
    curl -fsSLO $OPENWAKEWORD_MODELS/melspectrogram.onnx && \
    curl -fsSLO $OPENWAKEWORD_MODELS/embedding_model.onnx && \
    curl -fsSLO $OPENWAKEWORD_MODELS/hey_jarvis_v0.1.onnx && \
    curl -fsSLO https://alphacephei.com/vosk/models/$VOSK_MODEL.zip && \
    echo "ba2b0e0f8b7b875369a2c89cb13360ff53bac436f2895cced9f479fa65eb176f  melspectrogram.onnx" > sums && \
    echo "70d164290c1d095d1d4ee149bc5e00543250a7316b59f31d056cff7bd3075c1f  embedding_model.onnx" >> sums && \
    echo "94a13cfe60075b132f6a472e7e462e8123ee70861bc3fb58434a73712ee0d2cb  hey_jarvis_v0.1.onnx" >> sums && \
    echo "30f26242c4eb449f948e42cb302dd7a686cb29a3423a8367f99ff41780942498  $VOSK_MODEL.zip" >> sums && \
    sha256sum -c sums && unzip -q $VOSK_MODEL.zip && rm $VOSK_MODEL.zip sums

# Eyes LED matrix (adafruit) and GPIO
# Blinka and gpiod are pinned too: an unpinned Blinka upgrade once needed gpiod
# on the Pi 5 and broke the eyes
# lgpio from Ubuntu (0.2.0, with its C library): pip's has no wheel for Python 3.14
RUN apt-get update && apt-get install -y --no-install-recommends python3-lgpio && \
    pip3 install --break-system-packages rpi-lgpio==0.6 \
    adafruit-circuitpython-ht16k33==4.6.11 Adafruit-Blinka==10.2.0 gpiod==2.6.0

# Arducam ToF SDK, from Arducam's apt repository
RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg && \
    install -d -m 0755 /etc/apt/keyrings && \
    curl -fsSL --compressed https://arducam.github.io/arducam_ppa/KEY.gpg \
        | gpg --dearmor -o /etc/apt/keyrings/arducam.gpg && \
    echo "deb [signed-by=/etc/apt/keyrings/arducam.gpg] https://arducam.github.io/arducam_ppa linux main" \
        > /etc/apt/sources.list.d/arducam.list && \
    apt-get update && apt-get install -y arducam-config-parser-dev arducam-evk-sdk-dev arducam-tof-sdk-dev && \
    pip3 install --break-system-packages --no-deps ArducamDepthCamera==0.1.24
# (--no-deps: it asks for numpy<2; Ubuntu 26.04's numpy 2 stays, like every other package)

RUN echo "export ROS_DOMAIN_ID=20" >> ~/.bashrc
RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc

# The agent's graph manager only with MICRO_ROS_AGENT_GRAPH set (our firmware does
# not use the ROS graph; it cost ~16% of a core): patches/micro-ros-agent-graph-off.patch
COPY patches/micro-ros-agent-graph-off.patch /tmp/
RUN source /opt/ros/$ROS_DISTRO/setup.bash && \
    mkdir /uros_ws && cd /uros_ws && \
    git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup && \
    git -C src/micro_ros_setup checkout $MICRO_ROS_SETUP_COMMIT && \
    rosdep update && rosdep install --from-paths src --ignore-src -y && \
    colcon build && \
    source install/local_setup.bash && \
    ros2 run micro_ros_setup create_agent_ws.sh && \
    git -C src/uros/micro-ROS-Agent checkout $MICRO_ROS_AGENT_COMMIT && \
    git -C src/uros/micro-ROS-Agent apply /tmp/micro-ros-agent-graph-off.patch && \
    git -C src/uros/micro_ros_msgs checkout $MICRO_ROS_MSGS_COMMIT && \
    ros2 run micro_ros_setup build_agent.sh
    
RUN apt-get update && apt-get install -y \
    vim less

RUN apt-get update && apt-get install -y \
    supervisor

# Text to speech (rainbow_voice)
RUN apt-get update && apt-get install -y espeak-ng mbrola-us2 mbrola-gr2

# The phone remote's H.264 camera (rainbow_web runs ffmpeg/libx264 while a page watches)
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg

# Install foxglove bridge
RUN apt-get update && apt install -y \
    ros-$ROS_DISTRO-foxglove-bridge
    # ros-$ROS_DISTRO-rmw-cyclonedds-cpp
# ENV RMW_IMPLEMENTATION rmw_cyclonedds_cpp

# Message definitions for the Hailo face detections, so nodes here and the
# Foxglove bridge can read them. The detector itself runs in the Hailo container.
RUN source /opt/ros/$ROS_DISTRO/setup.bash && \
    cd /colcon_ws/src && git clone https://github.com/kyrikakis/hailo_tappas_ros2.git && \
    git -C hailo_tappas_ros2 checkout $HAILO_TAPPAS_ROS2_COMMIT && \
    cd /colcon_ws && colcon build --symlink-install --packages-select hailo_msgs

RUN mkdir -p /workspaces/Robot_Pi_4WD_ROS/
COPY . /workspaces/Robot_Pi_4WD_ROS/

RUN source /opt/ros/$ROS_DISTRO/setup.bash && \
    cd /workspaces/Robot_Pi_4WD_ROS && \
    colcon build --symlink-install && \
    echo "source /workspaces/Robot_Pi_4WD_ROS/install/setup.bash" >> ~/.bashrc

COPY ./supervisor/* /etc/supervisor/conf.d

COPY ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x  /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]

# terminal colors with xterm
ENV TERM=xterm
WORKDIR /workspaces/Robot_Pi_4WD_ROS
CMD [ "sleep", "infinity" ]