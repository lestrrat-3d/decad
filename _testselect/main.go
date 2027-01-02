// Command testselect runs the tests a change needs instead of the whole suite.
//
// Run it from the repository root, with the private tests extracted over the
// checkout:
//
//	go -C _testselect run . -tests <decad-test checkout>
//
// The changed files are the difference between -base (default: the merge base
// with origin/main) and the working tree, plus the private tests that differ
// from the revision -base pins. From them it runs:
//
//   - each changed package, and each package that imports a changed one
//     directly (the slow packages run only when they changed themselves);
//   - in the root package and apitest, every test whose measured weight in
//     .github/test-shards*.txt is under -max seconds, every test in a changed
//     test file, every test with no weight, every test in a test file named
//     after a changed package or file, and the guard tests (TestCI and guardFiles);
//   - the examples, when library code or an example changed;
//   - the module scans of internal/proof (moduleScans), when a Go source file outside tests changed.
//
// What it does not run is covered by the periodic full run of main
// (.github/workflows/full-tests.yml).
package main

import (
	"bytes"
	"cmp"
	"flag"
	"fmt"
	"io"
	"maps"
	"os"
	"os/exec"
	"path"
	"path/filepath"
	"regexp"
	"slices"
	"strconv"
	"strings"
	"sync"
)

// slowPackages run only when they changed themselves. The value is a rough
// cost in seconds under -race, used to spread packages over -parts.
var slowPackages = map[string]int{
	"dynamics":               130,
	"internal/loftcylinder":  60,
	"internal/loftmesh":      80,
	"internal/meshbool":      450,
	"internal/occupancy":     100,
	"internal/pointquery":    170,
	"internal/polytri":       100,
	"internal/retainedblend": 150,
	"internal/lattice":       80,
	"internal/pair/planar":   70,
}

// splitPackage is one test list too long for one runner, so each part takes
// every -parts'th test of it.
const splitPackage = "internal/meshbool"

// noRace lists the packages CI runs without the race detector.
var noRace = map[string]bool{"internal/loftface": true, "internal/polynomial": true, "internal/linkagebound": true}

// guardFiles hold the slow tests that check the module's own shape (what a body digest covers, which
// package owns the geometry), so a change anywhere in the library can fail them. They always run with it.
var guardFiles = regexp.MustCompile(`^(body_digest_.*|body_geometry_boundary)_test\.go$`)

// moduleScans matches the test files whose tests read every source file of the module, so a change to any library
// source can fail them while selecting no package that holds them.
const moduleScans = "internal/proof/*_guard_test.go"

// batch bounds one -test.run argument, which Linux limits to 128 KiB.
const batch = 700

var testFuncRe = regexp.MustCompile(`(?m)^func ((?:Test|Fuzz|Example)\w*)\(`)

type options struct {
	root, base, tests, bin string
	max                    float64
	race, list, noExamples bool
	part, parts            int
	overlap                bool
	also                   *regexp.Regexp
}

type pkg struct {
	dir     string
	imports []string
}

type plan struct {
	packages []string        // relative directories run with go test
	sharded  bool            // whether root and apitest run
	examples bool            // whether ./examples/... runs
	scans    bool            // whether moduleScans run
	named    map[string]bool // tests forced into the root and apitest run
	files    []string        // changed paths
}

func main() {
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, "testselect:", err)
		os.Exit(1)
	}
}

func run() error {
	var o options
	var also string
	flag.StringVar(&o.root, "root", "..", "decad checkout")
	flag.StringVar(&o.base, "base", "", "revision the change starts from (default: merge base with origin/main)")
	flag.StringVar(&o.tests, "tests", "", "decad-test checkout, to see changed private tests")
	flag.StringVar(&o.bin, "bin", "", "directory holding prebuilt decad.test and apitest.test")
	flag.Float64Var(&o.max, "max", 1, "run every root and apitest test measured under this many seconds")
	flag.BoolVar(&o.race, "race", false, "run under the race detector")
	flag.BoolVar(&o.list, "n", false, "print what would run, and run nothing")
	flag.BoolVar(&o.noExamples, "no-examples", false, "leave the examples to another job")
	flag.IntVar(&o.part, "part", 0, "which part of the selection to run")
	flag.IntVar(&o.parts, "parts", 1, "number of parts the selection is spread over")
	flag.BoolVar(&o.overlap, "overlap", false,
		"build and run the packages while the root and apitest binaries run, printing their output afterwards")
	flag.StringVar(&also, "also", "", "also run root and apitest tests whose test file name matches this regexp")
	flag.Parse()
	if o.parts < 1 || o.part < 0 || o.part >= o.parts {
		return fmt.Errorf("-part %d is outside 0..%d", o.part, o.parts-1)
	}
	if also != "" {
		re, err := regexp.Compile(also)
		if err != nil {
			return err
		}
		o.also = re
	}
	var err error
	if o.root, err = filepath.Abs(o.root); err != nil {
		return err
	}
	for _, p := range []*string{&o.tests, &o.bin} {
		if *p == "" {
			continue
		}
		// Relative to the repository root, where the caller stands.
		if !filepath.IsAbs(*p) {
			*p = filepath.Join(o.root, *p)
		}
	}
	if o.base == "" {
		out, err := output(o.root, "git", "merge-base", "origin/main", "HEAD")
		if err != nil {
			return err
		}
		o.base = strings.TrimSpace(out)
	}

	p, err := makePlan(o)
	if err != nil {
		return err
	}
	fmt.Printf("changed files: %d; packages: %d; root and apitest: %t; examples: %t\n",
		len(p.files), len(p.packages), p.sharded, p.examples)
	return execute(o, p)
}

// changedFiles lists the paths that differ from the base, in this checkout and
// in the private tests.
func changedFiles(o options) ([]string, error) {
	var files []string
	add := func(dir string, args ...string) error {
		out, err := output(dir, "git", args...)
		if err != nil {
			return err
		}
		// -z keeps each path as it is on disk; Git's display form quotes a non-ASCII one.
		for file := range strings.SplitSeq(out, "\x00") {
			if file != "" {
				files = append(files, file)
			}
		}
		return nil
	}
	if err := add(o.root, "diff", "--name-only", "--no-renames", "-z", o.base); err != nil {
		return nil, err
	}
	if err := add(o.root, "ls-files", "--others", "--exclude-standard", "-z"); err != nil {
		return nil, err
	}
	if o.tests == "" {
		if slices.Contains(files, ".github/private-tests-ref") {
			fmt.Println("warning: the private test pin changed; pass -tests to run the changed tests")
		}
		return files, nil
	}
	pin, err := output(o.root, "git", "show", o.base+":.github/private-tests-ref")
	if err != nil {
		return nil, err
	}
	// The two trees are compared directly. The pin need not be an ancestor: a squash merge in decad-test leaves
	// the pinned commit off its main.
	if _, err := output(o.tests, "git", "cat-file", "-e", strings.TrimSpace(pin)+"^{commit}"); err != nil {
		return nil, fmt.Errorf("%s lacks the private tests %s that the base pins: run git -C %[1]s fetch origin %[2]s", o.tests, strings.TrimSpace(pin))
	}
	if err := add(o.tests, "diff", "--name-only", "--no-renames", "-z", strings.TrimSpace(pin)); err != nil {
		return nil, err
	}
	if err := add(o.tests, "ls-files", "--others", "--exclude-standard", "-z"); err != nil {
		return nil, err
	}
	return files, nil
}

func packages(root string) (map[string]pkg, error) {
	const format = `{{.ImportPath}}|{{join .Imports ","}},{{join .TestImports ","}},{{join .XTestImports ","}}`
	out, err := output(root, "go", "list", "-f", format, "./...")
	if err != nil {
		return nil, err
	}
	module, err := output(root, "go", "list", "-m")
	if err != nil {
		return nil, err
	}
	module = strings.TrimSpace(module)
	relative := func(importPath string) (string, bool) {
		if importPath == module {
			return ".", true
		}
		return strings.CutPrefix(importPath, module+"/")
	}
	all := make(map[string]pkg)
	for line := range strings.Lines(out) {
		name, list, _ := strings.Cut(strings.TrimSpace(line), "|")
		dir, ok := relative(name)
		if !ok {
			continue
		}
		p := pkg{dir: dir}
		for imp := range strings.SplitSeq(list, ",") {
			if d, ok := relative(imp); ok {
				p.imports = append(p.imports, d)
			}
		}
		all[dir] = p
	}
	return all, nil
}

func makePlan(o options) (plan, error) {
	p := plan{named: map[string]bool{}}
	var err error
	if p.files, err = changedFiles(o); err != nil {
		return p, err
	}
	all, err := packages(o.root)
	if err != nil {
		return p, err
	}

	changed := map[string]bool{} // packages with any change
	library := map[string]bool{} // packages with a change outside their tests
	var words []string           // names a related test file would carry
	everything := false
	guarded := false // a file the root package's tests read changed
	for _, file := range p.files {
		if file == "go.mod" || file == "go.sum" {
			everything = true
			continue
		}
		// The guard tests read the workflows, the manifests and the agent docs.
		if file == "CLAUDE.md" || strings.HasPrefix(file, ".github/") || strings.HasPrefix(file, "agent-docs/") {
			guarded = true
		}
		if strings.HasPrefix(file, "_") || strings.HasPrefix(file, ".") {
			continue
		}
		dir := path.Dir(file)
		if before, _, ok := strings.Cut(file, "/testdata/"); ok {
			dir = before
		} else if strings.HasPrefix(file, "testdata/") {
			dir = "."
		} else if path.Ext(file) != ".go" {
			continue
		}
		if _, ok := all[dir]; !ok {
			continue
		}
		changed[dir] = true
		if strings.HasSuffix(file, "_test.go") {
			if dir == "." || dir == "apitest" {
				src, err := os.ReadFile(filepath.Join(o.root, file))
				if err != nil {
					continue // the file was removed
				}
				for _, m := range testFuncRe.FindAllSubmatch(src, -1) {
					p.named[string(m[1])] = true
				}
			}
			continue
		}
		library[dir] = true
		word := path.Base(dir)
		if dir == "." {
			word = strings.TrimSuffix(path.Base(file), ".go")
		}
		words = append(words, squash(word))
	}

	selected := map[string]bool{}
	for dir := range changed {
		selected[dir] = true
	}
	for dir, candidate := range all {
		if _, slow := slowPackages[dir]; slow && !changed[dir] {
			continue
		}
		if everything || slices.ContainsFunc(candidate.imports, func(d string) bool { return library[d] }) {
			selected[dir] = true
		}
	}
	for dir := range selected {
		if dir == "." || dir == "apitest" || dir == "examples" || strings.HasPrefix(dir, "examples/") {
			continue
		}
		p.packages = append(p.packages, dir)
	}
	slices.Sort(p.packages)
	p.sharded = everything || guarded || len(changed) > 0
	p.scans = everything || slices.ContainsFunc(p.files, scanned)
	isExample := func(dir string) bool { return dir == "examples" || strings.HasPrefix(dir, "examples/") }
	p.examples = !o.noExamples && (everything || len(library) > 0 || slices.ContainsFunc(slices.Collect(maps.Keys(changed)), isExample))
	if err := relatedTests(o, words, p.named); err != nil {
		return p, err
	}
	return p, nil
}

// squash makes internal/loftcylinder and loft_cylinder_test.go comparable.
func squash(s string) string { return strings.ReplaceAll(s, "_", "") }

// relatedTests adds the tests of the root and apitest test files named after a
// changed package or root file: the file's name starts or ends with it. A name
// under six letters matches too much.
func relatedTests(o options, words []string, named map[string]bool) error {
	for _, dir := range []string{".", "apitest"} {
		files, err := filepath.Glob(filepath.Join(o.root, dir, "*_test.go"))
		if err != nil {
			return err
		}
		for _, file := range files {
			base := filepath.Base(file)
			stem := squash(strings.TrimSuffix(base, "_test.go"))
			related := o.also != nil && o.also.MatchString(base) || len(words) > 0 && guardFiles.MatchString(base)
			for _, word := range words {
				related = related || (len(word) >= 6 && (strings.HasPrefix(stem, word) || strings.HasSuffix(stem, word)))
			}
			if !related {
				continue
			}
			src, err := os.ReadFile(file)
			if err != nil {
				return err
			}
			for _, m := range testFuncRe.FindAllSubmatch(src, -1) {
				named[string(m[1])] = true
			}
		}
	}
	return nil
}

// weights reads a shard manifest. A test that skips itself is left out.
func weights(file string) (map[string]float64, error) {
	raw, err := os.ReadFile(file)
	if err != nil {
		return nil, err
	}
	out := map[string]float64{}
	for line := range strings.Lines(string(raw)) {
		fields := strings.Fields(line)
		if len(fields) != 3 || strings.HasPrefix(line, "#") {
			continue
		}
		if fields[1] == "skip" {
			out[fields[2]] = -1
			continue
		}
		w, err := strconv.ParseFloat(fields[1], 64)
		if err != nil {
			return nil, fmt.Errorf("%s: %w", file, err)
		}
		out[fields[2]] = w
	}
	return out, nil
}

// pick selects the names to run from one binary and keeps this part's share,
// spreading by weight so the parts take about the same time.
func pick(o options, names []string, w map[string]float64, named map[string]bool) (mine []string, total int) {
	cost := func(name string) float64 { return cmp.Or(max(w[name], 0), 0.05) }
	var chosen []string
	for _, name := range names {
		weight, known := w[name]
		if named[name] || strings.HasPrefix(name, "TestCI") || !known || (weight >= 0 && weight < o.max) {
			chosen = append(chosen, name)
		}
	}
	slices.SortFunc(chosen, func(a, b string) int { return cmp.Or(cmp.Compare(cost(b), cost(a)), cmp.Compare(a, b)) })
	load := make([]float64, o.parts)
	for _, name := range chosen {
		i := slices.Index(load, slices.Min(load))
		load[i] += cost(name)
		if i == o.part {
			mine = append(mine, name)
		}
	}
	return mine, len(chosen)
}

// sharePackages spreads the packages over the parts by their rough cost.
func sharePackages(o options, dirs []string) []string {
	cost := func(dir string) int { return cmp.Or(slowPackages[dir], 3) }
	sorted := slices.Clone(dirs)
	slices.SortStableFunc(sorted, func(a, b string) int { return cmp.Compare(cost(b), cost(a)) })
	load := make([]int, o.parts)
	var mine []string
	for _, dir := range sorted {
		if dir == splitPackage && o.parts > 1 {
			for i := range load {
				load[i] += cost(dir) / o.parts
			}
			continue
		}
		i := slices.Index(load, slices.Min(load))
		load[i] += cost(dir)
		if i == o.part {
			mine = append(mine, dir)
		}
	}
	return mine
}

func execute(o options, p plan) error {
	tmp, err := os.MkdirTemp("", "testselect")
	if err != nil {
		return err
	}
	defer func() { _ = os.RemoveAll(tmp) }()

	var failed []string
	var mu sync.Mutex
	report := func(what string, err error) {
		if err == nil {
			return
		}
		mu.Lock()
		defer mu.Unlock()
		failed = append(failed, fmt.Sprintf("%s (%v)", what, err))
	}

	mine := sharePackages(o, p.packages)
	var raced, plain []string
	for _, dir := range mine {
		if o.race && !noRace[dir] {
			raced = append(raced, "./"+dir)
		} else {
			plain = append(plain, "./"+dir)
		}
	}
	if p.examples && o.part == 0 {
		if o.race {
			raced = append(raced, "./examples/...")
		} else {
			plain = append(plain, "./examples/...")
		}
	}
	runPackages := func(w io.Writer) {
		if len(raced) > 0 {
			report("race packages", stream(o.root, w, "go", goArgs(true, append([]string{"-timeout", "30m"}, raced...)...)...))
		}
		if len(plain) > 0 {
			report("packages", stream(o.root, w, "go", goArgs(false, append([]string{"-timeout", "30m"}, plain...)...)...))
		}
	}
	// wg covers the binaries, and with -overlap the packages beside them. No return leaves them running.
	var wg sync.WaitGroup
	defer wg.Wait()
	var packageLog bytes.Buffer
	if o.overlap && !o.list {
		wg.Add(1)
		go func() {
			defer wg.Done()
			runPackages(&packageLog)
		}()
	}

	if p.sharded {
		for _, b := range []struct{ name, dir, manifest string }{
			{"decad.test", ".", ".github/test-shards.txt"},
			{"apitest.test", "apitest", ".github/test-shards-apitest.txt"},
		} {
			w, err := weights(filepath.Join(o.root, b.manifest))
			if err != nil {
				return err
			}
			if o.list {
				names := slices.Collect(maps.Keys(w))
				for name := range p.named {
					if _, ok := w[name]; !ok && declared(o.root, b.dir, name) {
						names = append(names, name)
					}
				}
				mine, total := pick(o, names, w, p.named)
				fmt.Printf("%s: %d of %d listed tests, %d in this part\n", b.dir, total, len(w), len(mine))
				continue
			}
			bin := filepath.Join(o.bin, b.name)
			if o.bin == "" {
				bin = filepath.Join(tmp, b.name)
				if err := stream(o.root, os.Stdout, "go", goArgs(o.race, "-c", "-o", bin, "./"+b.dir)...); err != nil {
					return fmt.Errorf("building %s: %w", b.name, err)
				}
			} else if err := os.Chmod(bin, 0o755); err != nil {
				return err
			}
			// Both binaries run at once, each into its own buffer.
			wg.Add(1)
			go func() {
				defer wg.Done()
				var log bytes.Buffer
				count, err := runBinary(o, bin, filepath.Join(o.root, b.dir), &log, func(names []string) []string {
					mine, _ := pick(o, names, w, p.named)
					return mine
				})
				mu.Lock()
				fmt.Printf("== %s: %d tests\n%s", b.dir, count, log.String())
				mu.Unlock()
				report(b.dir, err)
			}()
		}
	}

	split := o.parts > 1 && slices.Contains(p.packages, splitPackage)
	if o.list {
		fmt.Printf("packages in this part: %s\n", strings.Join(append(raced, plain...), " "))
		if split {
			fmt.Printf("plus 1 in %d tests of ./%s\n", o.parts, splitPackage)
		}
		if p.scans && o.part == 0 {
			return runScans(o, p, report)
		}
		return nil
	}
	wg.Wait()
	if o.overlap {
		_, _ = os.Stdout.Write(packageLog.Bytes())
	} else {
		runPackages(os.Stdout)
	}
	if split {
		bin := filepath.Join(tmp, "split.test")
		if err := stream(o.root, os.Stdout, "go", goArgs(o.race, "-c", "-o", bin, "./"+splitPackage)...); err != nil {
			return fmt.Errorf("building %s: %w", splitPackage, err)
		}
		count, err := runBinary(o, bin, filepath.Join(o.root, splitPackage), os.Stdout, func(names []string) []string {
			var mine []string
			for i, name := range names {
				if i%o.parts == o.part {
					mine = append(mine, name)
				}
			}
			return mine
		})
		fmt.Printf("== %s: %d tests\n", splitPackage, count)
		report(splitPackage, err)
	}
	if p.scans && o.part == 0 {
		if err := runScans(o, p, report); err != nil {
			return err
		}
	}
	if len(failed) > 0 {
		return fmt.Errorf("failed: %s", strings.Join(failed, "; "))
	}
	return nil
}

// scanned reports whether the module scans read file: any Go source outside tests and dot, underscore and testdata
// directories. It does not ask go list, which leaves out a directory built only on another system or removed whole.
func scanned(file string) bool {
	if path.Ext(file) != ".go" || strings.HasSuffix(file, "_test.go") {
		return false
	}
	for part := range strings.SplitSeq(path.Dir(file), "/") {
		if part != "." && (strings.HasPrefix(part, ".") || strings.HasPrefix(part, "_") || part == "testdata") {
			return false
		}
	}
	return true
}

// runScans runs the tests of the moduleScans files, unless their package is already selected whole. A pattern that
// finds no test is an error, so a rename cannot drop a scan unnoticed.
func runScans(o options, p plan, report func(string, error)) error {
	files, err := filepath.Glob(filepath.Join(o.root, moduleScans))
	if err != nil {
		return err
	}
	var names []string
	for _, file := range files {
		src, err := os.ReadFile(file)
		if err != nil {
			return err
		}
		for _, m := range testFuncRe.FindAllSubmatch(src, -1) {
			names = append(names, string(m[1]))
		}
	}
	if len(names) == 0 {
		return fmt.Errorf("no module scan test matches %s: are the private tests extracted?", moduleScans)
	}
	dir := path.Dir(moduleScans)
	if slices.Contains(p.packages, dir) {
		return nil
	}
	if o.list {
		fmt.Printf("plus %d module scan tests of ./%s\n", len(names), dir)
		return nil
	}
	args := []string{"-timeout", "30m", "-run", "^(" + strings.Join(names, "|") + ")$", "./" + dir}
	report("module scans of "+dir, stream(o.root, os.Stdout, "go", goArgs(o.race, args...)...))
	return nil
}

func declared(root, dir, name string) bool {
	files, err := filepath.Glob(filepath.Join(root, dir, "*_test.go"))
	if err != nil {
		return false
	}
	return slices.ContainsFunc(files, func(file string) bool {
		src, err := os.ReadFile(file)
		return err == nil && bytes.Contains(src, []byte("\nfunc "+name+"("))
	})
}

// runBinary runs the tests choose keeps, in batches.
func runBinary(o options, bin, dir string, log io.Writer, choose func([]string) []string) (int, error) {
	out, err := output(dir, bin, "-test.list", ".*")
	if err != nil {
		return 0, err
	}
	var names []string
	for _, line := range strings.Fields(out) {
		if strings.HasPrefix(line, "Test") || strings.HasPrefix(line, "Fuzz") || strings.HasPrefix(line, "Example") {
			names = append(names, line)
		}
	}
	mine := choose(names)
	var first error
	for chunk := range slices.Chunk(mine, batch) {
		args := []string{"-test.timeout", "30m", "-test.run", "^(" + strings.Join(chunk, "|") + ")$"}
		if os.Getenv("GITHUB_ACTIONS") == "true" {
			args = append(args, "-test.v")
		}
		err := stream(dir, log, bin, args...)
		first = cmp.Or(first, err)
	}
	return len(mine), first
}

func goArgs(race bool, args ...string) []string {
	out := []string{"test"}
	if race {
		out = append(out, "-race")
	}
	if !slices.Contains(args, "-c") {
		out = append(out, "-count=1")
		// CI logs carry one duration line per test (agent-docs/testing.md).
		if os.Getenv("GITHUB_ACTIONS") == "true" {
			out = append(out, "-v")
		}
	}
	return append(out, args...)
}

func stream(dir string, w io.Writer, name string, args ...string) error {
	cmd := exec.Command(name, args...)
	cmd.Dir = dir
	cmd.Stdout, cmd.Stderr = w, w
	return cmd.Run()
}

func output(dir, name string, args ...string) (string, error) {
	cmd := exec.Command(name, args...)
	cmd.Dir = dir
	cmd.Stderr = os.Stderr
	out, err := cmd.Output()
	if err != nil {
		return "", fmt.Errorf("%s %s: %w", name, args[0], err)
	}
	return string(out), nil
}
