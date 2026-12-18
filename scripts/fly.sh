#!/usr/bin/env bash
# Fly the example tailsitter (examples/x-tail-tailsitter) in the browser with the keyboard (#22). Needs only Docker.
#
#   scripts/fly.sh [--port PORT] [--log-dir DIR]
#
# Builds the pinned ArduPlane SITL image (the first build compiles ArduPilot: 10 to 20 minutes),
# the web app and the host, bakes the example's aerodynamics (scripts/aero-bake.sh, cached by its
# inputs; #15), then starts SITL and the host and prints the URL to open. The page is
# served on 127.0.0.1 only (default port 8765). Ctrl-C stops everything.
#
# A reset from the browser (R) ends the host with exit code 75; this script then starts a fresh SITL
# (wiped EEPROM, the parameter file of docker/sitl/params) and a fresh host, and the page
# reconnects by itself. SITL and the host share one network namespace (SITL's container), as in
# the SITL tests; the gateway's port is published from that container on 127.0.0.1.
#
#   --port PORT     where the page is served on this machine, default 8765
#   --log-dir DIR   keep a flight log per flight in DIR (inside the repository, git-ignored if under
#                   .cache/); about 12 MB per minute of flight. Default: no logs.
#   --base-path P   serve under the URL path prefix P, e.g. /sim/ (behind a reverse proxy)
#   --proxy-network NET   join the Docker network NET (where a containerised reverse proxy such as
#                   nginx-proxy lives) instead of publishing the port on 127.0.0.1. The proxy then
#                   reaches the page at container port 8080. Nothing is published on the host.
#   --proxy-env K=V  an environment variable for that container, repeatable, e.g. the proxy's
#                   VIRTUAL_HOST / VIRTUAL_PATH / VIRTUAL_PORT settings. Needs --proxy-network.
#
# Remote mode (#28), for a phone over the internet behind a reverse proxy that terminates HTTPS
# (README.md, "Flying from a phone over the internet"). The host still listens on 127.0.0.1 only.
#   --remote        login required; refuses to start without a password
#   --password-file FILE   the shared password (preferred; mounted read-only into the host's
#                   container), else the environment variable DRONE_SIM_PASSWORD
#   --origin URL    the public origin, e.g. https://example.com (required with --remote)
#   --trusted-proxy-header NAME   header the proxy sets to the client's address, e.g.
#                   X-Forwarded-For (login rate limiting counts per client address)
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

port=8765
log_dir=''
base_path='/'
remote=''
password_file=''
origin=''
proxy_header=''
proxy_network=''
proxy_env=()
die() { echo "fly.sh: $*" >&2; exit 2; }
while [ $# -gt 0 ]; do
  case "$1" in
    --port) port="${2:?}"; shift 2 ;;
    --log-dir) log_dir="${2:?}"; shift 2 ;;
    --base-path) base_path="${2:?}"; shift 2 ;;
    --remote) remote=1; shift ;;
    --password-file) password_file="${2:?}"; shift 2 ;;
    --origin) origin="${2:?}"; shift 2 ;;
    --trusted-proxy-header) proxy_header="${2:?}"; shift 2 ;;
    --proxy-network) proxy_network="${2:?}"; shift 2 ;;
    --proxy-env) proxy_env+=("${2:?}"); shift 2 ;;
    -h|--help) sed -n '2,30p' "$0"; exit 0 ;;
    *) die "unknown option: $1" ;;
  esac
done
[[ "$proxy_network" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ || -z "$proxy_network" ]] || die "--proxy-network is not a network name: $proxy_network"
[ ${#proxy_env[@]} -eq 0 ] || [ -n "$proxy_network" ] || die "--proxy-env needs --proxy-network"
[ -z "$proxy_network" ] || [ -n "$remote" ] || die "--proxy-network is for remote mode: add --remote (the page must not be open without a login)"
[[ "$port" =~ ^[0-9]+$ ]] || die "--port must be a number: $port"
[[ "$base_path" =~ ^/?([A-Za-z0-9._~-]+/)*[A-Za-z0-9._~-]*/?$ ]] || die "--base-path is not a URL path: $base_path"
base_path="/${base_path#/}"
base_path="${base_path%/}/"
env_pairs="DRONE_SIM_HOST=0.0.0.0 DRONE_SIM_PORT=8080 DRONE_SIM_PARAMS=/work/docker/sitl/params/copter-tailsitter.parm DRONE_SIM_BASE_PATH=$base_path"
secret_file=''
if [ -n "$remote" ]; then
  # Checked here as well as by the host, so a missing password fails before the long build.
  [[ "$origin" =~ ^https?://[^/[:space:]]+$ ]] || die "--remote needs --origin, e.g. https://example.com"
  if [ -n "$proxy_header" ]; then
    [[ "$proxy_header" =~ ^[A-Za-z0-9-]+$ ]] || die "--trusted-proxy-header is not a header name: $proxy_header"
    env_pairs="$env_pairs DRONE_SIM_TRUSTED_PROXY_HEADER=$proxy_header"
  else
    echo "fly: warning: no --trusted-proxy-header: behind a reverse proxy all clients share one address for the login lockout" >&2
  fi
  # Logouts outlive the host's restarts (every reset is one): kept in the git-ignored .cache/.
  env_pairs="$env_pairs DRONE_SIM_REMOTE=1 DRONE_SIM_ORIGIN=$origin DRONE_SIM_REVOKED_FILE=/work/.cache/remote-revoked.json"
  if [ -n "$password_file" ]; then
    [ -r "$password_file" ] || die "cannot read --password-file $password_file"
    secret_file="$password_file"
    env_pairs="$env_pairs DRONE_SIM_PASSWORD_FILE=/run/secrets/drone-sim-password"
  elif [ -n "${DRONE_SIM_PASSWORD:-}" ]; then
    # By name only: docker takes the value from this environment, so it is not on a command line.
    env_pairs="$env_pairs DRONE_SIM_PASSWORD"
  else
    die "--remote needs a password: --password-file FILE or the environment variable DRONE_SIM_PASSWORD"
  fi
fi
if [ -n "$log_dir" ]; then
  mkdir -p "$log_dir"
  abs="$(cd "$log_dir" && pwd)"
  [[ "$abs" == "$PWD"/* ]] || die "--log-dir must be inside the repository: $log_dir"
  env_pairs="$env_pairs DRONE_SIM_LOG_DIR=/work/${abs#"$PWD"/}"
fi

sitl="drone-sim-fly-sitl-$$"
host="drone-sim-fly-host-$$"
host_pid=''
stopping=''

stop_host() {
  if docker container inspect "$host" > /dev/null 2>&1; then
    docker stop -t 10 "$host" > /dev/null 2>&1 || true
  fi
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  stop_host
  if [ -n "$host_pid" ]; then wait "$host_pid" 2> /dev/null || true; fi
  scripts/sitl.sh stop --name "$sitl" > /dev/null 2>&1 || true
  exit "$status"
}
trap cleanup EXIT
trap 'stopping=1; stop_host' INT TERM

mkdir -p .cache
build_log=".cache/fly-build-$$.log"
echo "fly: building the SITL image (the first time compiles ArduPilot: 10 to 20 minutes)"
if ! scripts/sitl.sh build > "$build_log" 2>&1; then
  tail -40 "$build_log" >&2
  die "the SITL image did not build; full log: $build_log"
fi
echo "fly: building the web app and the host"
if ! scripts/node.sh sh -c '
  set -e
  pnpm install --frozen-lockfile
  # tsc first: the web app bundles @drone-sim/protocol from its build output (clean checkouts have none).
  pnpm exec tsc --build
  pnpm --filter @drone-sim/web build
' > "$build_log" 2>&1; then
  tail -40 "$build_log" >&2
  die "the web app or the host did not build; full log: $build_log"
fi
# The aerodynamics (#15): the quick aero bake of the example, read back from its baked/ when the
# same inputs were baked before (the first run builds docker/aero, then bakes in about 20 s). If it
# fails, the host flies the newest older bake (the page says "stale") or none at all.
echo "fly: aero bake of the example (the first time builds the solver image)"
if ! scripts/aero-bake.sh examples/x-tail-tailsitter > "$build_log" 2>&1; then
  tail -20 "$build_log" >&2
  echo "fly: warning: the aero bake failed; the page shows which bake, if any, is flown. Full log: $build_log" >&2
else
  rm -f "$build_log"
fi

first=1
code=0
while [ -z "$stopping" ]; do
  sitl_args=(--name "$sitl" --params docker/sitl/params/copter-tailsitter.parm --fdm-address 127.0.0.1 --speedup 100)
  if [ -n "$proxy_network" ]; then
    sitl_args+=(--network "$proxy_network")
    for e in "${proxy_env[@]}"; do sitl_args+=(--env "$e"); done
  else
    sitl_args+=(--publish-local "$port:8080")
  fi
  scripts/sitl.sh start "${sitl_args[@]}" > /dev/null
  # Stopped while SITL was starting: do not start the host at all.
  [ -n "$stopping" ] && break
  # In the background, so this script's traps run at once on Ctrl-C.
  DRONE_SIM_NODE_NAME="$host" DRONE_SIM_NODE_NETWORK="container:$sitl" DRONE_SIM_NODE_ENV="$env_pairs" \
    DRONE_SIM_NODE_SECRET_FILE="$secret_file" scripts/node.sh node packages/host/dist/fly-main.js &
  host_pid=$!
  # The page can load once the gateway listens. A stop that came in meanwhile may have found no
  # host container yet: stop it again until the host has ended.
  for _ in $(seq 1 300); do
    [ -n "$stopping" ] && stop_host
    # Capture first: grep -q on a pipe can SIGPIPE docker logs and fail under pipefail.
    log="$(docker logs "$host" 2>&1 || true)"
    if grep -q '^fly: gateway listening' <<< "$log"; then break; fi
    if ! kill -0 "$host_pid" 2> /dev/null; then break; fi
    sleep 0.1
  done
  if [ -n "$stopping" ]; then stop_host; fi
  if [ -n "$first" ] && [ -z "$stopping" ]; then
    first=''
    echo
    if [ -n "$proxy_network" ]; then
      echo "  Remote mode: on Docker network $proxy_network, container port 8080, for the reverse proxy."
      echo "  Open $origin$base_path and log in. One pilot at a time."
    elif [ -n "$remote" ]; then
      echo "  Remote mode: the host listens on 127.0.0.1:$port$base_path; point the reverse proxy there."
      echo "  Open $origin$base_path and log in. One pilot at a time."
    else
      echo "  Open http://127.0.0.1:$port$base_path in a browser on this machine."
      echo "  On a server: ssh -N -L $port:127.0.0.1:$port you@example.com, then open the same URL."
    fi
    echo "  Keys are shown on the page. R resets to the pad, Ctrl-C here stops everything."
    echo
  fi
  set +e
  wait "$host_pid"
  code=$?
  set -e
  host_pid=''
  scripts/sitl.sh stop --name "$sitl" > /dev/null
  if [ "$code" -ne 75 ] || [ -n "$stopping" ]; then break; fi
  echo "fly: reset: a fresh SITL and host"
done
[ -n "$stopping" ] && code=0
exit "$code"
