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

# Figures are printed only for a run that succeeded and whose report parsed into exactly the expected lines. A failed,
# timed-out or unreadable run prints the two fixed lines alone.
nl=$'\n'
int='[1-9][0-9]*'
figures=
expected='^$'
if [ "$status" = 0 ] && [ "$JOB" = bench ]; then
  # Every line naming ns/op must be a whole result line as `go test -benchmem` writes it, or nothing is reported.
  figures=$(awk '
    / ns\/op/ {
      if ($0 !~ /^Benchmark[^ \t]*[ \t]+[0-9]+[ \t]+[0-9]+(\.[0-9]+)? ns\/op([ \t]+[0-9]+(\.[0-9]+)?(e\+[0-9]+)? [^ \t]+)*[ \t]*$/) { bad = 1; exit }
      ns = 0; b = -1; allocs = -1
      for (i = 2; i <= NF; i++) {
        if ($i == "ns/op") ns = $(i - 1) + 0
        if ($i == "B/op") b = $(i - 1) + 0
        if ($i == "allocs/op") allocs = $(i - 1) + 0
      }
      if (ns <= 0 || b < 0 || allocs < 0) { bad = 1; exit }
      n++; lns += log(ns); sb += b; sa += allocs
    }
    END {
      if (bad || !n) exit 1
      printf "benchmarks: %d\nns_per_op_geomean: %.1f\nbytes_per_op_mean: %.0f\nallocs_per_op_mean: %.0f\n", n, exp(lns / n), sb / n, sa / n
    }' "$log" 2>/dev/null) || figures=
  expected="^benchmarks: ${int}${nl}ns_per_op_geomean: [0-9]+\.[0-9]${nl}bytes_per_op_mean: [0-9]+${nl}allocs_per_op_mean: [0-9]+\$"
elif [ "$status" = 0 ]; then
  figures=$(jq -rR 'fromjson? | objects | select(.Test != null) | .Action' "$log" 2>/dev/null | awk '
    $0 == "pass" { p++ }
    $0 == "fail" { f++ }
    $0 == "skip" { s++ }
    END { printf "tests_passed: %d\ntests_failed: %d\ntests_skipped: %d\n", p, f, s }') || figures=
  expected="^tests_passed: ${int}${nl}tests_failed: 0${nl}tests_skipped: [0-9]+\$"
fi

if [ -n "$figures" ] && [[ "$figures" =~ $expected ]]; then
  printf 'result: pass\njob: %s\nelapsed_seconds: %d\n%s\n' "$JOB" "$elapsed" "$figures"
  exit 0
fi
printf 'result: fail\njob: %s\n' "$JOB"
exit 1
