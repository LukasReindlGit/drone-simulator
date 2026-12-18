# Unmodified ArduPlane SITL, built from a pinned stable release. Used with the JSON physics backend:
# our physics replies to SITL's servo packets on UDP 9002 (see docs/07-architecture.md, section 4).
#
# Pinned release: Plane-4.7.3, the release the upstream `ArduPlane-stable` tag pointed to on
# 2026-12-17. Why this one is documented in docker/sitl/README.md. To move to a newer release,
# change both ARDUPILOT_TAG and ARDUPILOT_COMMIT; the build fails if they do not match.
#
# Build with scripts/sitl.sh build (compiles with at most 2 jobs).

ARG UBUNTU=ubuntu:22.04@sha256:f8094bc50f643efc04935a4bc01e4050c7e117cfaefc6653c8215aa876f7762f

FROM ${UBUNTU} AS build

ARG ARDUPILOT_TAG=Plane-4.7.3
ARG ARDUPILOT_COMMIT=d9c5097c3d8333435712ffed86bca8ce00c4bb46
ARG JOBS=2

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ca-certificates g++ git make python3 python3-pip \
 && rm -rf /var/lib/apt/lists/*

# Python packages the waf build needs (MAVLink and DroneCAN code generators). empy must stay on 3.x.
RUN pip3 install --no-cache-dir empy==3.3.4 pexpect==4.9.0 future==1.0.0

WORKDIR /src/ardupilot
RUN git init -q . \
 && git remote add origin https://github.com/ArduPilot/ardupilot.git \
 && git fetch -q --depth 1 origin "refs/tags/${ARDUPILOT_TAG}:refs/tags/${ARDUPILOT_TAG}" \
 && test "$(git rev-parse "${ARDUPILOT_TAG}^{commit}")" = "${ARDUPILOT_COMMIT}" \
 && git -c advice.detachedHead=false checkout -q "${ARDUPILOT_COMMIT}" \
 && git submodule update -q --init --recursive --depth 1 \
      modules/waf modules/mavlink modules/littlefs modules/lwip \
      modules/DroneCAN/DSDL modules/DroneCAN/dronecan_dsdlc \
      modules/DroneCAN/libcanard modules/DroneCAN/pydronecan

# Only the submodules the SITL board needs are fetched above (not ChibiOS, gtest and the like).
RUN ./waf configure --board sitl --no-submodule-update \
 && ./waf plane -j "${JOBS}" \
 && mkdir -p /out/bin /out/default_params \
 && cp build/sitl/bin/arduplane /out/bin/ \
 && cp Tools/autotest/default_params/*.parm /out/default_params/ \
 && printf '%s %s\n' "${ARDUPILOT_TAG}" "${ARDUPILOT_COMMIT}" > /out/VERSION

FROM ${UBUNTU}

COPY --from=build /out /opt/ardupilot
RUN useradd --system --no-create-home --shell /usr/sbin/nologin sitl \
 && mkdir /sitl \
 && chown sitl /sitl

# SITL keeps its EEPROM (eeprom.bin) and logs in the working directory. scripts/sitl.sh mounts a
# fresh tmpfs here and passes --wipe, so no firmware state survives between runs.
WORKDIR /sitl
USER sitl

# 5760: MAVLink TCP (SERIAL0). SITL sends servo packets to <physics address>:9002/udp from an
# ephemeral port and expects the JSON reply on that same socket, so nothing needs to listen here
# for the physics link.
EXPOSE 5760/tcp
ENTRYPOINT ["/opt/ardupilot/bin/arduplane"]
CMD ["--help"]
