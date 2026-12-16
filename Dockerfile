FROM ros:noetic-ros-core-focal@sha256:fd6279f04e51fa61201a791da9a156129941887b95b614ae0cec7865ef49de4f AS dependencies
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
ARG TORCH_BUILD=cpu
ARG JOBS=2
ENV OAFD_WS=/ws TORCH_BUILD=${TORCH_BUILD} OAFD_CACHE=/var/cache/oafd

# Keep upstream builds cached across changes to this package. Optionally mount
# a combined corporate CA bundle at build time. No certificate enters a layer.
RUN --mount=type=bind,source=tools/install-system.sh,target=/provision/install-system.sh \
    --mount=type=bind,source=tools/vendor.sh,target=/provision/vendor.sh \
    --mount=type=cache,target=/var/cache/oafd \
    --mount=type=secret,id=ca_bundle \
    test "$(dpkg --print-architecture)" = amd64 && \
    if test -s /run/secrets/ca_bundle; then \
      export CURL_CA_BUNDLE=/run/secrets/ca_bundle PIP_CERT=/run/secrets/ca_bundle; \
    fi && \
    /provision/install-system.sh && /provision/vendor.sh && \
    rm -rf /var/lib/apt/lists/*

FROM dependencies AS experiment
ARG JOBS=2
RUN --mount=type=bind,source=.,target=/checkout \
    mkdir -p /ws/src/oafd && cp -a /checkout/. /ws/src/oafd/ && \
    source /opt/ros/noetic/setup.bash && cd /ws && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -DOAFD_VENDOR=/ws/vendor \
      -DOAFD_TORCH=/ws/vendor/$TORCH_BUILD/libtorch -j"$JOBS" && \
    source /ws/devel/setup.bash && python3 -B -m unittest discover -s /ws/src/oafd/tests && \
    for backend in gazebo tello external; do \
      roslaunch --nodes oafd experiment.launch backend:="$backend"; \
    done
ENV OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE LP_NUM_THREADS=2 \
    GAZEBO_MODEL_DATABASE_URI="" PYTHONUNBUFFERED=1
WORKDIR /ws
ENTRYPOINT ["/ws/src/oafd/tools/entrypoint.sh"]
CMD ["roslaunch", "oafd", "experiment.launch"]
