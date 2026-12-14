# Overworld (RAL 2023) -- ROS 1 Noetic replication image.
#
# Builds Overworld (geometric situation assessment, PhysX + OpenGL engine)
# together with its semantic knowledge base Ontologenius (v0.4.6, the version
# required by find_package) and the common_ground_ontology, then runs a
# headless demo (Xvfb + Mesa) that spawns objects/a human through the fake
# perception modules and checks the symbolic facts Overworld writes into
# Ontologenius.
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/sarthou__overworld:demo .
# Run the demo (CPU only, software OpenGL):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     -e ROS_DOMAIN_ID=80 --name osrr_overworld osrr/sarthou__overworld:demo
# The last line printed is "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
# Set OWDS_DEMO_OUT=<dir> (mounted volume) to keep the logs and facts dump.

FROM ros:noetic-perception-focal AS deps

ARG JOBS=3
ARG ONTOLOGENIUS_TAG=v0.4.6
ARG CG_ONTOLOGY_COMMIT=c82754176f04e8c39ea975f5401f9b8410c2ca8c
# Same tag as the FetchContent in CMakeLists.txt; a shallow clone (passed as
# FETCHCONTENT_SOURCE_DIR_PHYSX) avoids FetchContent's full-history clone.
# -Wno-volatile: PhysX builds with -Werror and C++20 deprecates volatile ++.
ARG PHYSX_TAG=106.4-physx-5.5.0

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

# Overworld asks for C++20. Focal's gcc 9 (-std=c++2a) is used on purpose:
# with gcc 10 the C++20 libstdc++ drops std::allocator::pointer, which
# breaks Boost 1.71 signals2 (pulled in by ROS 1 tf).
RUN apt-get update && apt-get install -y --no-install-recommends \
        git patch python3 python3-yaml curl ca-certificates \
        libglm-dev libglfw3-dev libxrandr-dev libassimp-dev libfreetype6-dev libtinyxml-dev \
        libtinyxml2-dev libcurl4-openssl-dev libeigen3-dev qtbase5-dev \
        libgl1-mesa-dri libglu1-mesa xvfb xauth fonts-open-sans \
        ros-noetic-cmake-modules ros-noetic-pluginlib ros-noetic-tf \
        ros-noetic-tf2-ros ros-noetic-tf2-eigen ros-noetic-tf2-geometry-msgs \
        ros-noetic-robot-state-publisher ros-noetic-joint-state-publisher \
        ros-noetic-visualization-msgs ros-noetic-rostest \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws/src
RUN git clone --depth 1 -b ${ONTOLOGENIUS_TAG} https://github.com/sarthou/ontologenius.git \
    && git clone https://github.com/RIS-WITH/common_ground_ontology.git \
    && git -C common_ground_ontology checkout -q ${CG_ONTOLOGY_COMMIT} \
    && git clone --depth 1 -b ${PHYSX_TAG} https://github.com/NVIDIA-Omniverse/PhysX.git /opt/physx

FROM deps
ARG JOBS=3

# Copy only the upstream package (not docker/), so editing the demo scripts
# does not invalidate the long catkin build layer.
COPY CMakeLists.txt package.xml modules_plugins.xml reasoners_plugins.xml /ws/src/overworld/
COPY cmake /ws/src/overworld/cmake
COPY config /ws/src/overworld/config
COPY External /ws/src/overworld/External
COPY include /ws/src/overworld/include
COPY launch /ws/src/overworld/launch
COPY models /ws/src/overworld/models
COPY msg /ws/src/overworld/msg
COPY ontologies /ws/src/overworld/ontologies
COPY shaders /ws/src/overworld/shaders
COPY src /ws/src/overworld/src
COPY srv /ws/src/overworld/srv
# The GLFW window loads its icon from docs/ at run time (segfault if missing).
COPY docs/images/overworld_light.png /ws/src/overworld/docs/images/overworld_light.png
# Two upstream bugs of the PhysX engine port (see docker/overworld_aabb.patch):
# object AABBs are never refreshed (no isOnTopOf / isInContainer facts) and
# Actor::getLocalAABB starts from an uninitialised PxBounds3.
COPY docker/overworld_aabb.patch /tmp/overworld_aabb.patch
RUN patch -d /ws/src/overworld -p1 < /tmp/overworld_aabb.patch && rm /tmp/overworld_aabb.patch

WORKDIR /ws
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -j${JOBS} -DCMAKE_BUILD_TYPE=Release \
         -DFETCHCONTENT_SOURCE_DIR_PHYSX=/opt/physx \
         -DCMAKE_CXX_FLAGS=-Wno-volatile

COPY docker/run_demo.sh /usr/local/bin/run_demo.sh
COPY docker/check_facts.py /usr/local/bin/check_facts.py
COPY docker/demo.launch /ws/demo.launch

RUN useradd -m -u 1000 owds
USER owds
ENV HOME=/home/owds
CMD ["/usr/local/bin/run_demo.sh"]
