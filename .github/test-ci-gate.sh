#!/usr/bin/env bash
set -euo pipefail

workflow="$(dirname "$0")/workflows/ci.yml"
gate_body=$(awk '
  /^  ci-gate:$/ { in_gate=1; next }
  in_gate && /^        run: \|$/ { in_run=1; next }
  in_run && /^          require_pass_or_skip "\$\{RESULTS\}"$/ { call=1; exit }
  in_run && /^          / { sub(/^          /, ""); print; next }
  in_run { exit }
  END { if (!call) exit 1 }
' "$workflow")
test -n "$gate_body"
printf '%s\n' "$gate_body"
test "$(printf '%s\n' "$gate_body" | grep -c '^require_pass_or_skip() {$')" -eq 1

{
	printf '%s\n' "$gate_body"
	cat <<'EOF'
require_pass_or_skip "success skipped success" || exit 1
for value in failure cancelled abandoned unknown "success abandoned" "skipped cancelled" "" "   "; do
	if require_pass_or_skip "$value"; then exit 1; fi
done
EOF
} | bash -s
