#!/usr/bin/env bash
# Runs private code with no network and prints only fixed words and numbers. The raw output stays in a file on the
# runner: never print, upload, cache or summarize it.
set -uo pipefail
. "$(dirname "$0")/image.sh"

log=$(mktemp "$RUNNER_TEMP/private-log-XXXXXX")
name=private-run
start=$SECONDS
timeout --kill-after=60 340m docker run --rm --name "$name" \
  --network none --cap-drop ALL --security-opt no-new-privileges --pids-limit 8192 \
  "${container_env[@]}" -e GOPROXY=off -e GOFLAGS=-mod=readonly -e "JOB=${JOB:?}" \
  -v "$work:/src" -v "$mods:/mods:ro" -v "$GITHUB_WORKSPACE/.github/private-run/inside.sh:/inside.sh:ro" \
  -w /src "$image" bash /inside.sh >"$log" 2>&1
status=$?
elapsed=$((SECONDS - start))
docker kill "$name" >/dev/null 2>&1

result=fail
if [ "$JOB" = bench ]; then
  figures=$(awk '
    / ns\/op/ {
      ns = 0; b = 0; allocs = 0
      for (i = 2; i <= NF; i++) {
        if ($i == "ns/op") ns = $(i - 1) + 0
        if ($i == "B/op") b = $(i - 1) + 0
        if ($i == "allocs/op") allocs = $(i - 1) + 0
      }
      if (ns > 0) { n++; lns += log(ns); sb += b; sa += allocs }
    }
    END {
      printf "benchmarks: %d\n", n
      if (n) printf "ns_per_op_geomean: %.1f\nbytes_per_op_mean: %.0f\nallocs_per_op_mean: %.0f\n", exp(lns / n), sb / n, sa / n
    }' "$log" 2>/dev/null)
  [ "$status" = 0 ] && ! grep -qx 'benchmarks: 0' <<<"$figures" && result=pass
else
  figures=$(jq -rR 'fromjson? | objects | select(.Test != null) | .Action' "$log" 2>/dev/null | awk '
    $0 == "pass" { p++ }
    $0 == "fail" { f++ }
    $0 == "skip" { s++ }
    END { printf "tests_passed: %d\ntests_failed: %d\ntests_skipped: %d\n", p, f, s }')
  [ "$status" = 0 ] && ! grep -qx 'tests_passed: 0' <<<"$figures" && result=pass
fi

printf 'result: %s\njob: %s\nelapsed_seconds: %d\n%s\n' "$result" "$JOB" "$elapsed" "$figures"
[ "$result" = pass ]
