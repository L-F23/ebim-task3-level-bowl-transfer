#!/usr/bin/env bash
set -Eeuo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
compose=(docker compose --project-directory "${project_dir}" -f "${project_dir}/docker-compose.yml")
max_attempts=3
build=true

usage() {
  cat <<'EOF'
Usage: bash run.sh [--headless] [--no-build] [--max-attempts N] [--down]

The policy is retried from a completely fresh simulator/table scene after
every failed attempt. A successful run leaves the simulator and browser up.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless)
      export TASK3_HEADLESS=1
      shift
      ;;
    --no-build)
      build=false
      shift
      ;;
    --max-attempts)
      [[ $# -ge 2 && "$2" =~ ^[1-9][0-9]*$ ]] || {
        echo "--max-attempts requires a positive integer" >&2
        exit 2
      }
      max_attempts="$2"
      shift 2
      ;;
    --down)
      "${compose[@]}" down --remove-orphans
      exit 0
      ;;
    --help|-h)
      usage
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

for command in docker nvidia-smi; do
  command -v "${command}" >/dev/null 2>&1 || {
    echo "Required command not found: ${command}" >&2
    exit 1
  }
done
docker compose version >/dev/null
docker info >/dev/null
nvidia-smi >/dev/null

if [[ "${TASK3_HEADLESS:-0}" != "1" ]]; then
  [[ -n "${DISPLAY:-}" ]] || {
    echo "DISPLAY is unset; use --headless or run from an X11 session" >&2
    exit 1
  }
  command -v xhost >/dev/null 2>&1 || {
    echo "xhost is required for GUI mode" >&2
    exit 1
  }
  xhost +local:docker >/dev/null
fi

cd "${project_dir}"
mkdir -p logs
"${compose[@]}" down --remove-orphans

if [[ "${build}" == "true" ]]; then
  "${compose[@]}" build simulator policy browser
fi

last_status=1
for attempt in $(seq 1 "${max_attempts}"); do
  echo "[submission] starting complete scene, attempt ${attempt}/${max_attempts}"
  "${compose[@]}" down --remove-orphans
  "${compose[@]}" up -d --no-build simulator browser policy

  # Include created/exited states: a short policy or an early startup error
  # can otherwise disappear from the default running-only `compose ps` view
  # before docker wait obtains its ID.
  policy_id="$("${compose[@]}" ps --all --quiet policy)"
  [[ -n "${policy_id}" ]] || {
    echo "[submission] policy container was not created" >&2
    last_status=1
    continue
  }

  wait_output="$(docker wait "${policy_id}" 2>/dev/null || true)"
  if [[ "${wait_output}" =~ ^[0-9]+$ ]]; then
    last_status="${wait_output}"
  else
    last_status=1
  fi

  if [[ "${last_status}" -eq 0 ]]; then
    echo "[submission] complete policy succeeded"
    echo "[submission] simulator remains running; browser: http://localhost:${BROWSER_PORT:-8090}"
    exit 0
  fi

  failure_log="logs/attempt_${attempt}_$(date +%Y%m%d_%H%M%S).log"
  "${compose[@]}" logs --no-color >"${failure_log}" 2>&1 || true
  echo "[submission] attempt failed (status=${last_status}); log: ${failure_log}" >&2
  echo "[submission] resetting the full simulator and tabletop before retry" >&2
done

# Match the policy contract: after the last failed grasp, restore a clean
# initial scene instead of leaving displaced objects behind.
"${compose[@]}" down --remove-orphans
"${compose[@]}" up -d --no-build simulator browser
echo "[submission] all attempts failed; clean initial scene restored" >&2
exit "${last_status}"
