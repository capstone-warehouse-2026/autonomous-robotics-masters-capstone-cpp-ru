FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake libyaml-cpp-dev libssl-dev libgtest-dev python3 time \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/g5
COPY ros2_ws/src/capstone_mission ros2_ws/src/capstone_mission
COPY ros2_ws/src/capstone_benchmark ros2_ws/src/capstone_benchmark
COPY ml/mission/scenarios ml/mission/scenarios
COPY integration/g5_acceptance integration/g5_acceptance
RUN cmake -S integration/g5_acceptance -B /opt/g5-build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /opt/g5-build --parallel 2 \
    && ctest --test-dir /opt/g5-build --output-on-failure \
    && python3 integration/g5_acceptance/suite.py validate \
    && python3 integration/g5_acceptance/suite.py fingerprint > /opt/g5/image-sources.json \
    && dpkg-query -W > /opt/g5/dependency-versions.txt
ARG G5_COMMIT=unrecorded
ARG G5_DIRTY=true
ENV G5_CODE_COMMIT=$G5_COMMIT G5_CODE_DIRTY=$G5_DIRTY
ENV G5_ROOT=/opt/g5 G5_BIN=/opt/g5-build HOME=/tmp OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ENTRYPOINT ["bash", "/opt/g5/integration/g5_acceptance/run.sh"]
CMD ["/output"]
