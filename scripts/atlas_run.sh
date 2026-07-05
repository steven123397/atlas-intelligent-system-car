#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

ASCEND_ENV="${ASCEND_ENV:-/usr/local/Ascend/ascend-toolkit/set_env.sh}"
PROJECT_PYTHON="${PROJECT_PYTHON:-/usr/local/miniconda3/bin/python}"

cd "${PROJECT_ROOT}"

if [[ -f "${ASCEND_ENV}" ]]; then
  # shellcheck disable=SC1090
  source "${ASCEND_ENV}"
else
  echo "warning: Ascend env not found: ${ASCEND_ENV}" >&2
fi

if [[ ! -x "${PROJECT_PYTHON}" ]]; then
  echo "error: project Python not executable: ${PROJECT_PYTHON}" >&2
  exit 1
fi

if [[ "$#" -eq 0 ]]; then
  set -- --source none --comm dry-run --max-frames 1 --no-detector-ok
fi

exec "${PROJECT_PYTHON}" src/main.py "$@"
