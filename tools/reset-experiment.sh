#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
dry_run=false

if [[ ${1:-} == "--dry-run" ]]; then
  dry_run=true
elif [[ $# -ne 0 ]]; then
  echo "Usage: $0 [--dry-run]" >&2
  exit 2
fi

log_files=(
  "$repo_root/experiment-data/learning_results_log.txt"
  "$repo_root/experiment-data/received_data.log"
  "$repo_root/tools/learning-results-grabbing/learning_results_log.txt"
  "$repo_root/tools/learning-visualization-server/received_data.log"
)

legacy_log_files=(
  "$repo_root/learning_results_log.txt"
  "$repo_root/received_data.log"
)

compose_available=false
middleware_was_running=false
if command -v docker >/dev/null && docker compose version >/dev/null 2>&1; then
  compose_available=true
  if [[ -n $(docker compose --project-directory "$repo_root" \
      ps --status running --quiet middleware 2>/dev/null) ]]; then
    middleware_was_running=true
  fi
fi

if $middleware_was_running; then
  if $dry_run; then
    echo "Would stop the Docker Compose middleware service."
  else
    docker compose --project-directory "$repo_root" stop middleware
    echo "Stopped the Docker Compose middleware service."
  fi
else
  echo "Ensure any natively running middleware is stopped before resetting."
fi

for log_file in "${log_files[@]}"; do
  if [[ ! -e $log_file ]]; then
    echo "Already absent: ${log_file#"$repo_root/"}"
    continue
  fi

  if $dry_run; then
    echo "Would clear: ${log_file#"$repo_root/"}"
  else
    truncate --size 0 -- "$log_file"
    echo "Cleared: ${log_file#"$repo_root/"}"
  fi
done

for log_file in "${legacy_log_files[@]}"; do
  if [[ ! -e $log_file ]]; then
    continue
  fi

  if $dry_run; then
    echo "Would clear legacy log: ${log_file#"$repo_root/"}"
  else
    truncate --size 0 -- "$log_file"
    echo "Cleared legacy log: ${log_file#"$repo_root/"}"
  fi
done

if ! $dry_run; then
  reset_running_server=false
  if $compose_available && [[ -n $(docker compose --project-directory "$repo_root" \
      ps --status running --quiet server 2>/dev/null) ]]; then
    if docker compose --project-directory "$repo_root" exec --no-TTY server \
        python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:5000/api/reset', data=b'', timeout=5).read()"; then
      reset_running_server=true
    fi
  elif command -v curl >/dev/null &&
      curl --fail --silent --show-error --request POST \
        http://127.0.0.1:5000/api/reset >/dev/null; then
    reset_running_server=true
  fi

  if $reset_running_server; then
    echo "Cleared the running visualization server state."
  else
    echo "Visualization server is not running or does not support live reset."
    echo "Restart it before beginning the next experiment."
  fi
  echo "Experiment logs reset. Start the middleware when ready:"
  echo "  docker compose --project-directory '$repo_root' start middleware"
fi
