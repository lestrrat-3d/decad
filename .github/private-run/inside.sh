#!/usr/bin/env bash
# Runs inside the offline container; all output is captured. A private commit may narrow the run with
# .measure/run (one -run or -bench pattern) and .measure/packages (one ./path pattern per line).
set -euo pipefail

pattern=.
packages=(./...)
if [ -f .measure/run ]; then
  pattern=$(head -n 1 .measure/run)
fi
if [ -f .measure/packages ]; then
  mapfile -t packages <.measure/packages
  for p in "${packages[@]}"; do
    [[ "$p" =~ ^\./[A-Za-z0-9_./-]*$ ]]
  done
fi

case "$JOB" in
  test) exec go test -json -count=1 -timeout 330m -run "$pattern" "${packages[@]}" ;;
  test-race) exec go test -json -race -count=1 -timeout 330m -run "$pattern" "${packages[@]}" ;;
  bench) exec go test -count=1 -timeout 330m -run '^$' -bench "$pattern" -benchmem "${packages[@]}" ;;
  *) exit 2 ;;
esac
