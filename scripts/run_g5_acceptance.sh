#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
output="results/g5-acceptance-$(date -u +%Y%m%d-%H%M%S)"
allow_dirty=false
while (($#)); do
  case "$1" in
    --check) exec python3 integration/g5_acceptance/suite.py validate ;;
    --output) output=${2:?--output requires a directory}; shift 2 ;;
    --allow-dirty) allow_dirty=true; shift ;;
    --help)
      echo 'Usage: scripts/run_g5_acceptance.sh [--check] [--output DIR] [--allow-dirty]'
      echo 'Default: clean source tree, Docker/Jazzy, 700 isolated G5 episodes.'
      exit 0 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done
python3 integration/g5_acceptance/suite.py validate
command -v docker >/dev/null || { echo 'Docker is required; no simulation or containers were started.' >&2; exit 2; }
docker compose version >/dev/null
docker info >/dev/null
G5_COMMIT=$(git rev-parse HEAD)
G5_DIRTY=false
if [[ -n $(git status --porcelain) ]]; then
  G5_DIRTY=true
  if [[ $allow_dirty != true ]]; then
    echo 'Commit the source tree before the final evaluation, or use --allow-dirty for development.' >&2
    exit 2
  fi
fi
G5_OUTPUT=$(realpath -m -- "$output")
if [[ -e "$G5_OUTPUT" ]]; then
  echo "Choose a new output directory: $G5_OUTPUT" >&2; exit 2
fi
HOST_UID=$(id -u)
HOST_GID=$(id -g)
export G5_COMMIT G5_DIRTY G5_OUTPUT HOST_UID HOST_GID
docker compose -f compose.g5.yml build g5-acceptance
G5_IMAGE_ID=$(docker image inspect capstone-g5-acceptance:local --format '{{.Id}}')
export G5_IMAGE_ID
mkdir -p "$G5_OUTPUT"
docker compose -f compose.g5.yml run --rm --no-deps g5-acceptance
