# libpointmatcher (ICP library) + gravity-constrained 4-DOF ICP demo
# Paper: "Gravity-constrained point cloud registration" (Kubelka, Vaidis, Pomerleau, IROS 2022),
#        implemented here as PointToPlaneErrorMinimizer { force4DOF: 1 }.
#
# Build:   docker build -t osrr/ethz-asl__libpointmatcher:demo .
#
# Run the headless demo (unit tests + stock 4-DOF example + 4-DOF vs 6-DOF with ground truth),
# ends with "[demo] OVERALL RESULT: PASS|FAIL":
#          docker run --rm osrr/ethz-asl__libpointmatcher:demo
#
# Other entry points:
#          docker run --rm osrr/ethz-asl__libpointmatcher:demo /libpointmatcher/build/utest/utest --path /libpointmatcher/examples/data/
#          docker run --rm -v /path/to/clouds:/data osrr/ethz-asl__libpointmatcher:demo \
#              /libpointmatcher/build/examples/pmicp -v --config /libpointmatcher/examples/data/icp_data/force4DOFForPointToPlaneMinimizer.yaml /data/ref.vtk /data/read.vtk
#
# CPU only. Upstream's own Docker build (build_system/ubuntu/Dockerfile.*) needs the empty
# norlab-build-system / norlab-shell-script-tools git submodules, so this file builds directly.

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        libboost-thread-dev libboost-system-dev libboost-program-options-dev \
        libboost-date-time-dev libboost-chrono-dev libboost-filesystem-dev \
        libeigen3-dev libyaml-cpp-dev \
    && rm -rf /var/lib/apt/lists/*

ARG JOBS=3
# libnabo (kd-tree dependency), pinned to the release libpointmatcher 1.4.x requires (>= 1.1.1)
RUN git clone --depth 1 -b 1.1.2 https://github.com/norlab-ulaval/libnabo.git /opt/libnabo \
    && cmake -S /opt/libnabo -B /opt/libnabo/build -DCMAKE_BUILD_TYPE=Release \
         -DLIBNABO_BUILD_TESTS=OFF -DLIBNABO_BUILD_EXAMPLES=OFF -DLIBNABO_BUILD_PYTHON=OFF \
    && cmake --build /opt/libnabo/build -j${JOBS} && cmake --install /opt/libnabo/build

COPY . /libpointmatcher
WORKDIR /libpointmatcher
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON -DBUILD_EXAMPLES=ON \
         -DBUILD_EVALUATIONS=OFF -DBUILD_PYTHON_MODULE=OFF \
    && cmake --build build -j${JOBS} && cmake --install build && ldconfig

RUN cmake -S docker -B /opt/gravity_demo/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /opt/gravity_demo/build -j${JOBS}

CMD ["/libpointmatcher/docker/run_demo.sh"]
