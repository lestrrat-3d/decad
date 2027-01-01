// Command shardgen writes the race-shard assignment CI reads.
//
// The shards exist to bound the race job's wall time, and how a test is
// assigned to one decides whether that works. Assigning by a test's POSITION in
// the enumerated list does not: adding a test shifts every name after it, so
// half of them change shard, and a suite whose shards were balanced yesterday
// is re-rolled by the next commit that adds an odd number of tests. That is how
// one shard reached 564s of its 600s timeout while its partner sat at 425s.
//
// This packs by MEASURED cost instead. Every test is named explicitly in the
// output. Tests sharing the costly chordSweepTable fixture are packed as one
// unit, so one test binary builds that table. The other tests are packed
// individually, and each package's cost is balanced on its own: the two
// binaries run at the same time, so a shard lasts about as long as the slower
// one, and a shard level in their sum can still be slow in one of them.
//
// CI shards two test binaries, the root package's and apitest's, and each has
// its own assignment file. Both files use the same shard numbers, and every
// shard runner runs its shard of both binaries. Measure both packages, then
// regenerate both assignment files together:
//
//	GOMAXPROCS=4 go test -race -parallel 1 -timeout 40m -count=1 -json . > .tmp/costs-root.jsonl
//	GOMAXPROCS=4 go test -race -parallel 1 -timeout 40m -count=1 -json ./apitest/ > .tmp/costs-apitest.jsonl
//	go -C _shardgen run . -root-costs ../.tmp/costs-root.jsonl -apitest-costs ../.tmp/costs-apitest.jsonl \
//		-root-out ../.github/test-shards.txt -apitest-out ../.github/test-shards-apitest.txt
//
// Both flags matter. GOMAXPROCS=4 matches the CI runner. -parallel 1 is what
// makes the figures comparable: the suite runs its tests concurrently, and a
// test measured while three others share the machine records their contention
// as its own cost. Serialising the measurement gives each test its own weight,
// which is what the fill needs to balance them.
//
// A test the cost files do not mention has no weight to pack by, so shardgen
// names it and writes nothing.
//
// -reweigh writes the measured costs into the two assignment files as they
// stand and moves no test. A test the cost files do not mention keeps its
// weight, so one new test can be measured alone:
//
//	GOMAXPROCS=4 go test -race -parallel 1 -count=1 -json -run '^TestNew$' ./apitest/ > .tmp/costs-apitest.jsonl
//	go -C _shardgen run . -reweigh -apitest-costs ../.tmp/costs-apitest.jsonl \
//		-apitest-out ../.github/test-shards-apitest.txt
//
// go test reports time in steps of 10ms. A measured test that reports zero is
// recorded at minWeight, so a weight of zero always means an unmeasured test,
// and the CI guard tests refuse it. A test that skips itself in the measured
// run, as an opt-in test does, has no cost and is recorded as "skip".
//
// Only a finished run measures a test. A cost file that holds a failed test, a
// test without a result, a result without a time or a run that did not pass is
// refused.
package main

import (
	"bufio"
	"cmp"
	"encoding/json"
	"flag"
	"fmt"
	"maps"
	"os"
	"os/exec"
	"path/filepath"
	"slices"
	"strconv"
	"strings"
)

// shardCount is how many race shards the workflow declares. ci_workflow_test.go
// asserts this equals the number of shard entries in the matrix, so the two
// cannot drift apart silently.
const shardCount = 20

// minWeight is the smallest recorded weight, the step in which go test reports
// time.
const minWeight = 0.01

// skipWeight stands in the weight column of a test that skips itself.
const skipWeight = "skip"

// These tests read the same costly sync.OnceValue table. Putting them in one
// shard lets the test binary build that table once.
var chordSweepReaders = []string{
	"TestR0dafea2660e0bce6",
	"TestRea1f939e92deb549",
}

func main() {
	if err := run(); err != nil {
		fmt.Fprintf(os.Stderr, "shardgen: %s\n", err)
		os.Exit(1)
	}
}

func run() error {
	rootCostsPath := flag.String("root-costs", "", "root package go test -json output")
	apitestCostsPath := flag.String("apitest-costs", "", "apitest go test -json output")
	rootOutPath := flag.String("root-out", "", "root package assignment file")
	apitestOutPath := flag.String("apitest-out", "", "apitest assignment file")
	reweighOnly := flag.Bool("reweigh", false, "update the weights in the assignment files and move no test")
	flag.Parse()
	if *reweighOnly {
		if (*rootCostsPath == "") != (*rootOutPath == "") || (*apitestCostsPath == "") != (*apitestOutPath == "") ||
			*rootCostsPath == "" && *apitestCostsPath == "" {
			return fmt.Errorf("-reweigh needs the cost and output paths of at least one package")
		}
		for _, paths := range [2][2]string{{*rootCostsPath, *rootOutPath}, {*apitestCostsPath, *apitestOutPath}} {
			if paths[0] == "" {
				continue
			}
			costs, skipped, err := readCosts(paths[0])
			if err != nil {
				return err
			}
			if err := reweigh(paths[1], costs, skipped); err != nil {
				return err
			}
		}
		return nil
	}
	if *rootCostsPath == "" || *apitestCostsPath == "" || *rootOutPath == "" || *apitestOutPath == "" {
		return fmt.Errorf("root and apitest cost and output paths are required")
	}

	rootCosts, rootSkipped, err := readCosts(*rootCostsPath)
	if err != nil {
		return err
	}
	apitestCosts, apitestSkipped, err := readCosts(*apitestCostsPath)
	if err != nil {
		return err
	}
	rootNames, err := listTests("..")
	if err != nil {
		return err
	}
	apitestNames, err := listTests("../apitest")
	if err != nil {
		return err
	}
	if len(rootNames) == 0 || len(apitestNames) == 0 {
		return fmt.Errorf("both packages must enumerate tests")
	}
	missing := append(unmeasured(rootNames, rootCosts, rootSkipped),
		unmeasured(apitestNames, apitestCosts, apitestSkipped)...)
	if len(missing) != 0 {
		return fmt.Errorf("the cost files do not mention these tests: %s", strings.Join(missing, ", "))
	}

	assigned, _, err := pack(rootNames, rootCosts, apitestNames, apitestCosts)
	if err != nil {
		return err
	}
	if err := write(*rootOutPath, "..", assigned[0], rootCosts, rootSkipped); err != nil {
		return err
	}
	return write(*apitestOutPath, "../apitest", assigned[1], apitestCosts, apitestSkipped)
}

// readCosts reads each top-level test's cost from `go test -json` output.
// A parent's elapsed time includes sequential subtests but excludes children
// paused by t.Parallel. Add each direct parallel child's cost recursively;
// adding a parallel descendant through a sequential child would count it twice.
//
// It returns the top-level tests that skipped themselves apart from the costs.
// It refuses a file in which a test failed, started without a result, or has a
// result without a time, because none of those measures the test. It also
// refuses a run that failed or never passed as a whole, which can happen after
// every test in it passed.
func readCosts(path string) (costs map[string]float64, skipped map[string]bool, err error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, nil, err
	}
	defer f.Close()

	type testCost struct {
		children []*testCost
		elapsed  float64
		paused   bool
		finished bool
	}
	skipped = make(map[string]bool)
	var bad []string
	passed := false // a package reported that its run passed
	nodes := make(map[string]*testCost)
	roots := make(map[string]*testCost)
	var active []*testCost
	sc := bufio.NewScanner(f)
	sc.Buffer(make([]byte, 0, 1<<20), 1<<24)
	for sc.Scan() {
		var ev struct {
			Action  string
			Test    string
			Elapsed *float64
		}
		if err := json.Unmarshal(sc.Bytes(), &ev); err != nil {
			continue // a non-JSON line is build output, not a test event
		}
		if ev.Test == "" { // the package's own events
			switch ev.Action {
			case "fail":
				bad = append(bad, "the test run failed")
			case "pass":
				passed = true
			}
			continue
		}
		switch ev.Action {
		case "run":
			node := &testCost{}
			nodes[ev.Test] = node
			if len(active) == 0 {
				roots[ev.Test] = node
			} else {
				parent := active[len(active)-1]
				parent.children = append(parent.children, node)
			}
			active = append(active, node)
		case "pause":
			if node := nodes[ev.Test]; node != nil {
				node.paused = true
			}
			if len(active) != 0 {
				active = active[:len(active)-1]
			}
		case "cont":
			if node := nodes[ev.Test]; node != nil {
				active = append(active, node)
			}
		case "pass", "fail", "skip":
			topLevel := !strings.Contains(ev.Test, "/")
			switch {
			case ev.Action == "fail":
				bad = append(bad, ev.Test+" failed")
			case ev.Elapsed == nil:
				bad = append(bad, ev.Test+" has no time")
			case ev.Action == "skip" && topLevel:
				skipped[ev.Test] = true
			}
			var elapsed float64
			if ev.Elapsed != nil {
				elapsed = *ev.Elapsed
			}
			if node := nodes[ev.Test]; node != nil {
				node.elapsed = elapsed
				node.finished = true
			} else if topLevel {
				// Keep accepting a top-level result from a partial event log.
				roots[ev.Test] = &testCost{elapsed: elapsed, finished: true}
			}
			if len(active) != 0 {
				active = active[:len(active)-1]
			}
		}
	}
	if err := sc.Err(); err != nil {
		return nil, nil, err
	}
	for name, node := range nodes {
		if !node.finished {
			bad = append(bad, name+" has no result")
		}
	}
	if !passed && len(bad) == 0 {
		bad = append(bad, "the test run has no passing result")
	}
	if len(bad) != 0 {
		slices.Sort(bad)
		return nil, nil, fmt.Errorf("%s does not measure every test it ran: %s", path, strings.Join(bad, ", "))
	}

	var cost func(*testCost) float64
	cost = func(node *testCost) float64 {
		total := node.elapsed
		for _, child := range node.children {
			if child.paused {
				total += cost(child)
			}
		}
		return total
	}
	costs = make(map[string]float64, len(roots))
	for name, root := range roots {
		if !skipped[name] {
			costs[name] = cost(root)
		}
	}
	return costs, skipped, nil
}

// listTests enumerates the package's Test, Fuzz and Example names, which is the
// same set -run gates. It shells out to `go test -list` so the enumeration can
// never disagree with what the workflow itself lists.
func listTests(dir string) ([]string, error) {
	cmd := exec.Command("go", "test", "-list", ".*", ".")
	cmd.Dir = dir
	cmd.Stderr = os.Stderr
	out, err := cmd.Output()
	if err != nil {
		return nil, fmt.Errorf("listing tests in %s: %w", dir, err)
	}
	var names []string
	for line := range strings.SplitSeq(string(out), "\n") {
		line = strings.TrimSpace(line)
		if strings.HasPrefix(line, "Test") || strings.HasPrefix(line, "Fuzz") || strings.HasPrefix(line, "Example") {
			names = append(names, line)
		}
	}
	return names, nil
}

// unmeasured returns the names that have no cost and did not skip themselves.
func unmeasured(names []string, costs map[string]float64, skipped map[string]bool) []string {
	var missing []string
	for _, name := range names {
		if _, ok := costs[name]; !ok && !skipped[name] {
			missing = append(missing, name)
		}
	}
	return missing
}

type testUnit struct {
	pkg   int
	names []string
	cost  float64
}

func testUnits(pkg int, names []string, costs map[string]float64) []testUnit {
	var grouped testUnit
	var units []testUnit
	for _, name := range names {
		if pkg == 0 && slices.Contains(chordSweepReaders, name) {
			grouped.pkg = pkg
			grouped.names = append(grouped.names, name)
			grouped.cost += costs[name]
			continue
		}
		units = append(units, testUnit{pkg: pkg, names: []string{name}, cost: costs[name]})
	}
	if len(grouped.names) != 0 {
		slices.Sort(grouped.names)
		units = append(units, grouped)
	}
	return units
}

// pack balances the cost of each binary across the shards. A single test whose
// cost exceeds half the equal-share target gets a shard with only one cheap
// test from the other package. This leaves room for slower CI runners. Every
// shard receives at least one test from each package because CI runs both
// binaries on every shard. Name ties keep the output byte-stable.
func pack(rootNames []string, rootCosts map[string]float64, apitestNames []string, apitestCosts map[string]float64) (
	[2][][]string, [2][]float64, error,
) {
	units := append(testUnits(0, rootNames, rootCosts), testUnits(1, apitestNames, apitestCosts)...)
	slices.SortFunc(units, func(a, b testUnit) int {
		if c := cmp.Compare(b.cost, a.cost); c != 0 {
			return c
		}
		if c := cmp.Compare(a.pkg, b.pkg); c != 0 {
			return c
		}
		return cmp.Compare(a.names[0], b.names[0])
	})
	var total float64
	for _, u := range units {
		total += u.cost
	}
	assigned := [2][][]string{make([][]string, shardCount), make([][]string, shardCount)}
	totals := [2][]float64{make([]float64, shardCount), make([]float64, shardCount)}
	assign := func(shard int, u testUnit) {
		assigned[u.pkg][shard] = append(assigned[u.pkg][shard], u.names...)
		totals[u.pkg][shard] += u.cost
	}

	firstRegularShard := 0
	if len(units) != 0 && units[0].cost > total/(2*shardCount) {
		assign(0, units[0])
		units = units[1:]
		firstRegularShard = 1
	}

	// Seed both binaries on every shard with their cheapest remaining tests.
	// A reserved shard receives no further work after this step.
	for shard := range shardCount {
		for pkg := range 2 {
			if len(assigned[pkg][shard]) != 0 {
				continue
			}
			index := -1
			for i := len(units) - 1; i >= 0; i-- {
				if units[i].pkg == pkg {
					index = i
					break
				}
			}
			if index < 0 {
				return assigned, totals, fmt.Errorf("package %d has fewer than %d test groups", pkg, shardCount)
			}
			assign(shard, units[index])
			units = slices.Delete(units, index, index+1)
		}
	}

	for _, u := range units {
		lightest := firstRegularShard
		for shard := firstRegularShard + 1; shard < shardCount; shard++ {
			// Rounded zero-second tests still consume runner overhead.
			if u.cost == 0 {
				count := len(assigned[0][shard]) + len(assigned[1][shard])
				leastCount := len(assigned[0][lightest]) + len(assigned[1][lightest])
				if count < leastCount {
					lightest = shard
				}
				continue
			}
			if totals[u.pkg][shard] < totals[u.pkg][lightest] {
				lightest = shard
			}
		}
		assign(lightest, u)
	}
	for pkg := range 2 {
		for shard := range shardCount {
			slices.Sort(assigned[pkg][shard])
		}
	}
	return assigned, totals, nil
}

// write records the assignment for the package in pkgDir. The header names the
// package by its directory relative to the repository root, which is pkgDir
// relative to _shardgen. It mentions chordSweepTable only for a package whose
// tests read it. The totals add up the weights as the file states them.
func write(path, pkgDir string, assigned [][]string, costs map[string]float64, skipped map[string]bool) error {
	pkg := "the root package"
	if rel := strings.Trim(strings.TrimPrefix(filepath.ToSlash(pkgDir), ".."), "/"); rel != "" {
		pkg = rel + "/"
	}
	var chord bool
	for _, names := range assigned {
		for _, name := range names {
			chord = chord || slices.Contains(chordSweepReaders, name)
		}
	}
	var b strings.Builder
	if chord {
		fmt.Fprintf(&b, "# Race-shard assignment for %s. Generated by _shardgen;\n", pkg)
		b.WriteString("# keep tests sharing chordSweepTable in one shard.\n")
	} else {
		fmt.Fprintf(&b, "# Race-shard assignment for %s. Generated by _shardgen.\n", pkg)
	}
	b.WriteString("#\n")
	b.WriteString("# Each line is: <shard> <measured seconds> <test name>. The assignment is\n")
	b.WriteString("# explicit so that adding a test moves no test already here, and it is packed\n")
	if chord {
		b.WriteString("# by measured cost so the shards stay level as the suite grows. Tests\n")
		b.WriteString("# sharing chordSweepTable are packed together. Regenerate\n")
	} else {
		b.WriteString("# by measured cost so the shards stay level as the suite grows. Regenerate\n")
	}
	b.WriteString("# with the command in _shardgen/main.go's doc comment.\n")
	b.WriteString("#\n")
	b.WriteString("# A new test goes in the last numbered shard. When that shard would then end\n")
	b.WriteString("# above about 220 s of its 300 s budget, the test goes by measured weight to a\n")
	b.WriteString("# shard with room, and none may end above about 220 s. Tests already listed do\n")
	b.WriteString("# not move. State the measured weight, or skip when the test skips itself. CI\n")
	b.WriteString("# refuses a weight of zero. Rebalance only from measured costs.\n")
	b.WriteString("#\n")
	b.WriteString("# Shard totals at the last measurement:\n")
	var rows strings.Builder
	for i, names := range assigned {
		var total float64
		for _, name := range names {
			column := skipWeight
			if !skipped[name] {
				column = fmt.Sprintf("%.2f", weight(costs[name]))
				stated, err := strconv.ParseFloat(column, 64)
				if err != nil {
					return err
				}
				total += stated
			}
			fmt.Fprintf(&rows, "%d\t%s\t%s\n", i, column, name)
		}
		b.WriteString(totalLine(i, total, len(names)) + "\n")
	}
	b.WriteString("#\n")
	b.WriteString(rows.String())
	return os.WriteFile(path, []byte(b.String()), 0o644)
}

// weight is the recorded weight of a measured cost.
func weight(cost float64) float64 { return max(cost, minWeight) }

// reweigh gives each test of the assignment file at path its weight from costs
// and restates the shard totals. Every test keeps its shard and its line, and a
// test neither costs nor skipped mentions keeps its weight. It refuses a result
// of a test the file does not list, and a file that would still hold a weight
// of zero.
func reweigh(path string, costs map[string]float64, skipped map[string]bool) error {
	raw, err := os.ReadFile(path)
	if err != nil {
		return err
	}
	lines := strings.Split(string(raw), "\n")
	totals := make([]float64, shardCount)
	counts := make([]int, shardCount)
	listed := make(map[string]bool)
	var zero []string
	for i, line := range lines {
		if line == "" || strings.HasPrefix(line, "#") {
			continue
		}
		fields := strings.Split(line, "\t")
		if len(fields) != 3 {
			return fmt.Errorf("%s: malformed line %q", path, line)
		}
		shard, err := strconv.Atoi(fields[0])
		if err != nil || shard < 0 || shard >= shardCount {
			return fmt.Errorf("%s: no such shard in line %q", path, line)
		}
		name := fields[2]
		listed[name] = true
		column := fields[1]
		if cost, ok := costs[name]; ok {
			column = fmt.Sprintf("%.2f", weight(cost))
		} else if skipped[name] {
			column = skipWeight
		}
		lines[i] = fmt.Sprintf("%d\t%s\t%s", shard, column, name)
		counts[shard]++
		if column == skipWeight {
			continue
		}
		held, err := strconv.ParseFloat(column, 64)
		if err != nil {
			return fmt.Errorf("%s: malformed weight in line %q", path, line)
		}
		if held <= 0 {
			zero = append(zero, name)
		}
		totals[shard] += held
	}
	if len(zero) != 0 {
		return fmt.Errorf("%s: these tests have no measured weight: %s", path, strings.Join(zero, ", "))
	}
	for _, name := range slices.Concat(slices.Collect(maps.Keys(costs)), slices.Collect(maps.Keys(skipped))) {
		if !listed[name] {
			return fmt.Errorf("%s does not list the test %s", path, name)
		}
	}
	for i, line := range lines {
		var shard int
		if n, _ := fmt.Sscanf(line, "#   shard %d:", &shard); n == 1 && shard >= 0 && shard < shardCount {
			lines[i] = totalLine(shard, totals[shard], counts[shard])
		}
	}
	return os.WriteFile(path, []byte(strings.Join(lines, "\n")), 0o644)
}

// totalLine is the header line that states one shard's total.
func totalLine(shard int, total float64, tests int) string {
	return fmt.Sprintf("#   shard %d: %7.2fs over %d tests", shard, total, tests)
}
