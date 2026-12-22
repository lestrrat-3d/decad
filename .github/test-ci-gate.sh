#!/usr/bin/env bash
set -euo pipefail

workflow="$(dirname "$0")/workflows/ci.yml"
gate_body=$(awk '
  /^  ci-gate:$/ { in_gate=1; next }
  in_gate && /^        run: \|$/ { in_run=1; next }
  in_run && /^          [^ ]/ { sub(/^          /, ""); print; next }
  in_run && /^            / { sub(/^            /, ""); print; next }
  in_run { exit }
  END { if (!in_run) exit 1 }
' "$workflow")
test -n "$gate_body"
printf '%s\n' "$gate_body"
test "$(printf '%s\n' "$gate_body" | grep -c '^echo "job results: ${RESULTS}"$')" -eq 1

run_gate() {
	local results=$1
	printf '%s\n' "$gate_body" | RESULTS="$results" bash -s >/dev/null
}

run_gate "success success abandoned success skipped"
for results in "success failure" "success cancelled"; do
	if run_gate "$results"; then
		echo "unexpectedly accepted: $results" >&2
		exit 1
	fi
done
