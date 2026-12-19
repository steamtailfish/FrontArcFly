FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]

# Match the Jammy packages used on the aircraft. The base image supplies colcon.
RUN apt-get -o Acquire::Retries=4 update && \
    DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=4 install -y --no-install-recommends \
      ros-humble-mavros ros-humble-mavros-msgs geographiclib-tools bzip2 wget \
      ros-humble-librealsense2 ros-humble-realsense2-camera \
      ros-humble-ament-cmake ros-humble-ros-core ros-humble-ros2launch \
      ros-humble-rviz2 ros-humble-rviz-default-plugins ros-humble-visualization-msgs ros-humble-tf2-ros-py \
      python3-numpy python3-scipy python3-opencv python3-yaml \
      xvfb xauth libgl1-mesa-dri && \
    rm -rf /var/lib/apt/lists/*
RUN geographiclib-get-geoids egm96-5

# Use a real Conda environment. Do not modify the host's Python or shell.
ARG MINIFORGE_MIRROR=https://github.com/conda-forge/miniforge/releases/download
ARG CONDA_CHANNEL=conda-forge
RUN case "$(uname -m)" in \
      aarch64) sha=1adf18b530e4ffb00886ce6d5bd2eb1fa6311d2f14709b13bd154d8cd98d94c8 ;; \
      x86_64)  sha=bbaf16b3897da24c4be50315934ba74848f617b4495982841d6a0a60e0edbbdf ;; \
      *) exit 1 ;; \
    esac && \
    version=26.9.4-2 && \
    curl -fsSL --retry 4 "$MINIFORGE_MIRROR/$version/Miniforge3-$version-Linux-$(uname -m).sh" -o /tmp/miniforge.sh && \
    echo "$sha  /tmp/miniforge.sh" | sha256sum -c - && \
    bash /tmp/miniforge.sh -b -p /opt/conda && rm /tmp/miniforge.sh && \
    /opt/conda/bin/conda create -y --solver classic --override-channels -c "$CONDA_CHANNEL" \
      -n frontarc python=3.10 pip "setuptools<80" && \
    /opt/conda/bin/conda clean -afy

# Keep the ONNX Runtime dependencies separate from the Jetson-style import checks.
ARG PIP_FIND_LINKS
ARG PIP_NO_INDEX
RUN /opt/conda/envs/frontarc/bin/python -m pip install --no-cache-dir --only-binary=:all: \
      --target /opt/cpu-test numpy==1.23.5 onnxruntime==1.19.2 pymavlink==2.4.50 && \
    printf '%s\n' /usr/lib/python3/dist-packages /usr/lib/python3.10/dist-packages > \
      /opt/conda/envs/frontarc/lib/python3.10/site-packages/frontarc_jetson.pth

WORKDIR /workspace
COPY src/ src/
RUN source /opt/ros/humble/setup.bash && \
    /usr/bin/colcon build --base-paths src --packages-select front_arc_fly \
      --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
COPY scripts/ scripts/
COPY tests/ tests/
CMD ["bash", "tests/docker/run.sh"]
