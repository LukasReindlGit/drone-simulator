#!/usr/bin/env bash
# Build, start and stop the pinned ArduPlane SITL container (docker/sitl). Needs only Docker.
#
#   scripts/sitl.sh build
#   scripts/sitl.sh start --params FILE [--fdm-address IP] [--name NAME] [--network NET]
#                         [--mavlink-port PORT] [--speedup N] [--publish-local HOST:CONTAINER] [--env KEY=VALUE]...
#   scripts/sitl.sh stop [--name NAME]
#   scripts/sitl.sh logs [--name NAME]
#   scripts/sitl.sh image          # print the image tag
#
# start runs SITL with the JSON physics backend (--model JSON:<fdm-address>), FILE as its default
# parameters and a wiped EEPROM: the working directory is a fresh tmpfs and --wipe is passed, so no
# firmware state carries over between runs. It returns once SITL has loaded FILE.
#
#   --fdm-address IP   IPv4 address SITL sends servo packets to (UDP port 9002). SITL only accepts a
#                      dotted IPv4 address, not a hostname. Default 127.0.0.1, which means "the
#                      physics shares the container's network namespace" (docker run
#                      --network container:<name>), as the smoke test does.
#   --name NAME        container name, default drone-sim-sitl. Must start with drone-sim-.
#   --network NET      Docker network to attach to (default: Docker's default bridge).
#   --mavlink-port P   publish SITL's MAVLink TCP port (SERIAL0) on 127.0.0.1:P. Off by default.
#   --publish-local H:C  publish the container's TCP port C on 127.0.0.1:H, for a process that
#                      shares the container's network namespace (scripts/fly.sh: the host's
#                      gateway). Only ever on 127.0.0.1.
#   --speedup N        SITL --speedup, default 1.
#
# stop sends SIGTERM (through the container's init) and waits until the container is gone.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# The image tag follows the pinned release in the Dockerfile, so the two cannot drift apart.
tag="$(sed -n 's/^ARG ARDUPILOT_TAG=//p' "$root/docker/sitl/Dockerfile")"
image="drone-sim-sitl:${tag,,}"

name='drone-sim-sitl'
die() { echo "sitl.sh: $*" >&2; exit 2; }

check_name() {
  [[ "$name" == drone-sim-* ]] || die "container name must start with drone-sim-: $name"
}

cmd_build() {
  # JOBS=2: this machine allows at most two compile jobs.
  docker build --build-arg JOBS=2 --tag "$image" "$root/docker/sitl"
}

cmd_start() {
  local params='' fdm='127.0.0.1' network='' mavlink_port='' speedup='1' publish='' envs=()
  while [ $# -gt 0 ]; do
    case "$1" in
      --params) params="${2:?}"; shift 2 ;;
      --fdm-address) fdm="${2:?}"; shift 2 ;;
      --name) name="${2:?}"; shift 2 ;;
      --network) network="${2:?}"; shift 2 ;;
      --mavlink-port) mavlink_port="${2:?}"; shift 2 ;;
      --publish-local) publish="${2:?}"; shift 2 ;;
      --env) [[ "${2:?}" =~ ^[A-Za-z_][A-Za-z0-9_]*=.*$ ]] || die "--env must be KEY=VALUE: $2"; envs+=("$2"); shift 2 ;;
      --speedup) speedup="${2:?}"; shift 2 ;;
      *) die "unknown option for start: $1" ;;
    esac
  done
  check_name
  [ -n "$params" ] || die "start needs --params FILE"
  [ -f "$params" ] || die "parameter file not found: $params"
  [[ "$fdm" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || die "--fdm-address must be an IPv4 address: $fdm"
  params="$(cd "$(dirname "$params")" && pwd)/$(basename "$params")"

  docker image inspect "$image" > /dev/null 2>&1 || die "image $image missing; run: scripts/sitl.sh build"

  local args=(
    --detach --rm --init
    --name "$name"
    --cpus 1 --memory 512m
    --read-only
    --tmpfs /sitl:rw,mode=1777,size=64m
    --volume "$params:/params/defaults.parm:ro"
  )
  [ -n "$network" ] && args+=(--network "$network")
  for e in "${envs[@]}"; do args+=(--env "$e"); done
  [ -n "$mavlink_port" ] && args+=(--publish "127.0.0.1:$mavlink_port:5760/tcp")
  if [ -n "$publish" ]; then
    [[ "$publish" =~ ^[0-9]+:[0-9]+$ ]] || die "--publish-local must be HOSTPORT:CONTAINERPORT: $publish"
    args+=(--publish "127.0.0.1:$publish/tcp")
  fi

  # --serial0 tcp:0: MAVLink on TCP 5760 without waiting for a client. SITL's default
  # (tcp:0:wait) blocks start-up until a ground station connects.
  docker run "${args[@]}" "$image" \
    --model "JSON:$fdm" \
    --defaults /params/defaults.parm \
    --wipe \
    --serial0 tcp:0 \
    --speedup "$speedup" \
    -I0 > /dev/null

  # Wait until SITL has loaded the parameter file (it panics if it cannot).
  local i log
  for i in $(seq 1 100); do
    if ! docker container inspect "$name" > /dev/null 2>&1; then
      die "SITL container $name exited during start-up"
    fi
    # Capture first: grep -q on a pipe can SIGPIPE docker logs and fail under pipefail.
    log="$(docker logs "$name" 2>&1 || true)"
    if grep -q '^Loaded defaults from /params/defaults.parm' <<< "$log"; then
      echo "$name"
      return 0
    fi
    sleep 0.1
  done
  docker logs "$name" >&2 || true
  cmd_stop_named
  die "SITL did not load its parameters within 10 s"
}

cmd_stop_named() {
  if ! docker container inspect "$name" > /dev/null 2>&1; then
    return 0
  fi
  docker stop -t 10 "$name" > /dev/null
  # --rm removes the container asynchronously; wait until it is really gone.
  local i
  for i in $(seq 1 100); do
    docker container inspect "$name" > /dev/null 2>&1 || return 0
    sleep 0.1
  done
  die "container $name still exists after stop"
}

parse_name_only() {
  while [ $# -gt 0 ]; do
    case "$1" in
      --name) name="${2:?}"; shift 2 ;;
      *) die "unknown option: $1" ;;
    esac
  done
  check_name
}

case "${1:-}" in
  build) shift; cmd_build "$@" ;;
  start) shift; cmd_start "$@" ;;
  stop) shift; parse_name_only "$@"; cmd_stop_named ;;
  logs) shift; parse_name_only "$@"; docker logs "$name" ;;
  image) echo "$image" ;;
  *) sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
