# Test guidance

Read this file before adding, renaming or removing tests, fuzz targets or
examples, or changing CI shards.

## Private test checkout

Tests and test fixtures are maintained in the private `lestrrat-3d/decad-test`
repository. `.github/private-tests-ref` pins the revision used by CI. To run
tests locally, clone that repository, check out the pinned revision and extract
its tracked files over the Decad checkout:

```sh
gh repo clone lestrrat-3d/decad-test .tmp/decad-test
git -C .tmp/decad-test checkout --detach "$(cat .github/private-tests-ref)"
git -C .tmp/decad-test archive HEAD | tar -x -C .
```

Run these commands from the Decad checkout. Extraction overwrites any existing
files at the same paths. Edit tests in a `decad-test` worktree, commit and push
them there, and update the pinned revision in the Decad change. CI requires the
`DECAD_TEST_APP_ID` variable and `DECAD_TEST_APP_PRIVATE_KEY` secret.
The overlay also carries non-test support packages that are gitignored here:
`decadtest/`, `internal/hwfault/`, `internal/trimtest/` and `internal/topo/topotest/`.
The `examples/` tests and `example_quickstart_test.go` live there too.
Fork pull requests cannot access private tests; CI reports this and fails the
required gate until the change is tested from a trusted branch.

## Running a test commit on public runners

`.github/workflows/private-run.yml` runs one pushed `decad-test` commit against `main`, without spending private
Actions minutes:

```sh
gh workflow run private-run.yml --ref main -f decad_test_ref=<40-char SHA> -f job=test   # or test-race, bench
```

The commit must be on a `decad-test` branch, and that branch must carry no workflow YAML. To narrow the run, commit
`.measure/run` (one `-run` or `-bench` pattern) and `.measure/packages` (one `./path` pattern per line) there.

This repository's logs are public. A passing run prints elapsed seconds and test counts or benchmark averages; a
failing one prints only that it failed. Run locally to see why. Keep it that way — never add output, artifacts, caches
or summaries derived from the private tree, and never put private names in the workflow, its inputs or its PRs.

The job uses the same App ID and key as CI. It refuses re-runs and debug logging.

## Which tests to run

Run the selected tests, never the whole suite, while working on a change and on its pull request.
`_testselect/` picks them from the files that differ from the merge base with `origin/main`:

```sh
go -C _testselect run . -tests <decad-test checkout> -n   # print what would run
go -C _testselect run . -tests <decad-test checkout>      # run it, without -race
```

Run it from the Decad checkout with the private tests extracted over it. `-tests` names the `decad-test`
checkout that holds the test edits; without it, changed private tests are not selected. A package change
runs that package and its direct importers. In the root package and `apitest/` it runs every test measured
under 1 s, every test in a changed test file, every test with no weight, and every test in a test file whose name
starts or ends with that of a changed package or file. A change to `.github/`, `CLAUDE.md` or `agent-docs/` runs the root and `apitest` selection too, for the
tests that read those files. A library change also runs the module guards (`body_digest_*` and
`body_geometry_boundary` test files) and the scans of every module source file in `internal/proof`
(`moduleScans` in `_testselect/main.go`), which the first job runs after any change to Go source outside tests, when
no rule selects that package. `-also <regexp>` adds the tests of further test files, `-max` moves the
1 s limit, and `-base` changes what the change is compared with. While fixing one failure, run that test
alone.

PR CI runs the same selection under `-race` in four jobs, `test (selected, N)`, plus the examples. Those jobs pass
`-overlap`, which builds and runs the packages beside the root and `apitest` binaries and prints their output last.

The selection does not run:

- a root or `apitest` test of 1 s or more, unless its file changed or its name matches;
- a package that depends on a changed one only through another package;
- the slow packages (`slowPackages` in `_testselect/main.go`) when only a package they import changed;
- the non-race full case sets, and the tests of nested modules;
- tests that call a changed test helper from an unchanged test file, unless they are selected anyway.

The full suite runs on `main` in `full-tests.yml`, every three hours when `main` changed. A scheduled run of an
unchanged commit repeats the earlier result without running the suite. Before starting
work, and before a release, check its newest run (`gh run list --workflow full-tests.yml -L 1`). Fix a failed
full run forward before other work merges. Before a release, run it by hand
(`gh workflow run full-tests.yml --ref main`) and wait for it to pass.

Keep each test step of the full run under 300 s. Three runners each take every third package of the general
`packages` set, and four more every fourth test name of `internal/meshbool`, so a new package or test needs no list.

## Test scope

- Keep Decad's geometry and failure behavior covered by small, focused tests.
  Split a test that dominates a CI shard into tests for its separate operations.
- Size a fixture or benchmark by a Decad ceiling or limit, or by the smallest case
  that reaches the branch under test. Never copy a consumer model's size, and never
  name a consumer model as a threshold's reason.
- Put full consumer models, including complete gears, in the consumer repository.
  Test the underlying Decad operations here with minimal geometry.
- If CI renders a full consumer model, use that render as its integration check.
  Keep exact geometry and proof assertions in focused Decad tests instead of
  adding another full-model test.
- Preserve computed-geometry assertions when replacing a large test. Do not
  drop coverage just to shorten CI.
- CI runs every test under `-race`. A differential sweep may run a smaller case
  set there through the package's `raceDetector` constant
  (`race_enabled_test.go` / `race_disabled_test.go`); the plain build keeps the
  full sweep. Before shrinking a set, remove each guard the test protects and
  confirm the smaller set still fails.

## Shard manifests

- The race matrix has 20 shards, numbered 0 through 19.
- ALWAYS update `.github/test-shards.txt` after adding, renaming or removing a
  root-package test, fuzz target or example. Update
  `.github/test-shards-apitest.txt` for `apitest/` tests.
- ALWAYS run `go test . ./apitest/ -run '^TestCI'` before pushing any
  test-name change.
- Put a new test in the last numbered shard declared in the CI matrix. When that
  shard would then end above about 220 s of its 300 s budget, put the test by
  measured weight in a shard with room. No shard may end above about 220 s. Tests
  already listed do not move.
- State a new test's measured weight. Measure the test alone and run
  `_shardgen -reweigh` (command in `_shardgen/main.go`), which moves no test.
  A test that skips itself in the race run is listed as `skip`. The `TestCI`
  guards refuse a weight of zero.
- Rebalance only by regenerating with `_shardgen` from measured costs of both
  packages, taken in one run: weights from different machines or commits are not
  on one scale. Regenerating moves tests between shards.

## Nested modules

Nested modules (`_gallery/`, `_shardgen/`, `_proofs/`) take the versions of shared dependencies from the
root `go.mod`. CI's `golangci-lint` job runs `scripts/tidy-dependent-go-modules.sh --check`,
which fails when any nested `go.mod` or `go.sum` differs from the tidied result and leaves
the checkout unchanged. To fix a failure, run `scripts/tidy-dependent-go-modules.sh` and
commit the result.

## PR execution

- Run example packages whole. `examples/thread/basic/` owns thread forms,
  handedness and lookup. `examples/thread/leadin/` owns thread lead-in geometry.
  Other examples stay in `examples/`. The independent examples job runs the
  whole subtree with Go's package parallelism, without test-name assignments.
- Keep independent package jobs and dynamics independent of the
  race-binary artifact. The `test` job runs the longest packages in dedicated
  groups, one runner each, and every other package in the `packages` group,
  which lists the packages and drops the dedicated ones. The workflow's
  dedicated-package exclusions must match its dedicated runners, so no package
  runs twice or not at all; `TestCIRe0290dcdbe04e8e2` checks
  them. Regroup only from package times measured in one run.
- The `CI gate` job in `ci.yml` is the one required status check on `main`.
  It needs every other job and fails when any failed or was cancelled. A new
  job joins its `needs` list; shard names need no rules change.
- The root shards, the support, arithmetic and package jobs run only when `ci.yml` is called with `full`
  (`full-tests.yml`). Pull requests run the selected jobs and the examples instead. A push to `main` runs lint,
  verify, gallery, govulncheck, the examples and the race binary build.
- Only runs on `main` save the build caches.
- `ci.yml` runs no Windows or macOS tests. `nightly-platforms.yml` runs the whole suite on both at 18:00 UTC, and by hand
  through `workflow_dispatch`. At 20:00 and 22:00 UTC it tries macOS again if no macOS job of that night got a runner.
- Measure PR completion from workflow creation through its last required check.
  Job execution budgets exclude runner queue and artifact-build time. A passing
  budget does not establish the five-minute PR target.

## Per-test timing in CI

Each test binary's `TestMain` (`ci_verbose_test.go`, `apitest/ci_verbose_test.go`)
turns on `-test.v` when `GITHUB_ACTIONS` is `true`, so shard logs carry one
`--- PASS: Name (x.xxs)` line per test. Keep it the only `TestMain` in its package.
