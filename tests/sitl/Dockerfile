FROM frontarc-humble:test
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]

RUN curl -fsSL --retry 4 https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/gazebo.gpg && \
    echo 'deb [signed-by=/usr/share/keyrings/gazebo.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main' \
        > /etc/apt/sources.list.d/gazebo.list && \
    apt-get -o Acquire::Retries=4 update && \
    DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=4 install -y --no-install-recommends \
      build-essential ccache cmake file genromfs git libeigen3-dev libssl-dev libxml2-dev \
      libxml2-utils ninja-build protobuf-compiler rsync unzip zip \
      python3-dev python3-pip python3-setuptools python3-wheel python3-empy python3-jinja2 \
      python3-lxml python3-jsonschema python3-packaging python3-psutil python3-pygments \
      python3-serial python3-toml python3-future python3-cerberus python3-sympy \
      python3-requests python3-pkgconfig python3-protobuf python3-six \
      gz-sim8-cli gz-tools2 gz-transport13-cli libgz-sim8-plugins libgz-transport13-dev \
      libgz-msgs10-dev libgz-rendering8-ogre2-dev libgz-physics7-dartsim-dev libgz-sensors8-depth-camera \
      ros-humble-rmw-cyclonedds-cpp xdotool x11-utils python3-pil fonts-dejavu-core ffmpeg && \
    rm -rf /var/lib/apt/lists/* && \
    /usr/bin/python3 -m pip install --no-cache-dir --no-deps --target /opt/px4-py \
      kconfiglib==14.1.0 pyros-genmsg==0.5.8 && \
    /usr/bin/python3 -m pip install --no-cache-dir --only-binary=:all: --target /opt/sitl/reader \
      numpy==1.26.4 pyulog==1.2.2

WORKDIR /opt/px4
COPY fetch_px4.sh build_px4.sh /opt/sitl/
RUN bash /opt/sitl/fetch_px4.sh
RUN bash /opt/sitl/build_px4.sh

COPY CMakeLists.txt gazebo_bridge.cpp /opt/sitl/
RUN source /opt/ros/humble/setup.bash && \
    cmake -S /opt/sitl -B /opt/sitl/build -DCMAKE_BUILD_TYPE=Release && \
    cmake --build /opt/sitl/build -j2
COPY *.py run.sh /opt/sitl/
# Scope this middleware choice to the isolated software-rendered simulator.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
WORKDIR /results
CMD ["bash", "/opt/sitl/run.sh"]
