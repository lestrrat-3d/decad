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

- The race matrix has 16 shards, numbered 0 through 15.
- ALWAYS update `.github/test-shards.txt` after adding, renaming or removing a
  root-package test, fuzz target or example. Update
  `.github/test-shards-apitest.txt` for `apitest/` tests.
- ALWAYS run `go test . ./apitest/ -run '^TestCI'` before pushing any
  test-name change.
- Put unmeasured tests in the last numbered shard declared in the CI matrix,
  never the lightest shard. Rebalance only by regenerating with `_shardgen`
  from measured costs.

## Nested modules

Nested modules (`_gallery/`, `_shardgen/`, `_proofs/`) take the versions of shared dependencies from the
root `go.mod`. CI's `golangci-lint` job runs `scripts/tidy-dependent-go-modules.sh --check`,
which fails when any nested `go.mod` or `go.sum` differs from the tidied result and leaves
the checkout unchanged. To fix a failure, run `scripts/tidy-dependent-go-modules.sh` and
commit the result.

## PR execution

```
go test ./...      # must pass
go vet ./...       # must pass
golangci-lint run  # v2.15.0, config in .golangci.yml
```

- Run focused tests for the change locally. Use PR CI for the full test suite.
- If the local memory limit prevents a required full check such as lint from
  running, push the branch and use GitHub PR CI for that check. Keep the WSL
  memory limit unchanged. This is an exception to running full lint before pushing.
- Wait for required checks on the PR head and report their results before calling
  the work complete.
- Run example packages whole. `examples/thread/basic/` owns thread forms,
  handedness and lookup. `examples/thread/leadin/` owns thread lead-in geometry.
  Other examples stay in `examples/`. The independent examples job runs the
  whole subtree with Go's package parallelism, without test-name assignments.
- Keep independent internal-package jobs and dynamics independent of the
  race-binary artifact. The workflow's dedicated-package exclusions must match
  its dedicated runners; `TestCIWorkflowRaceShardsCoverEveryPackage` checks them.
- The `CI gate` job in `ci.yml` is the one required status check on `main`.
  It needs every other job and fails when any failed or was cancelled. A new
  job joins its `needs` list; shard names need no rules change.
- Measure PR completion from workflow creation through its last required check.
  Job execution budgets exclude runner queue and artifact-build time. A passing
  budget does not establish the five-minute PR target.

## Per-test timing in CI

Each test binary's `TestMain` (`ci_verbose_test.go`, `apitest/ci_verbose_test.go`)
turns on `-test.v` when `GITHUB_ACTIONS` is `true`, so shard logs carry one
`--- PASS: Name (x.xxs)` line per test. Keep it the only `TestMain` in its package.
