// Command lookup indexes the existing layout descriptions.
package main

import (
	"bytes"
	"fmt"
	"go/doc"
	"go/parser"
	"go/token"
	"os"
	"path/filepath"
	"regexp"
	"slices"
	"strings"
)

var quoted = regexp.MustCompile("`([^`]+)`")
var symbol = regexp.MustCompile(`\b[A-Z][A-Za-z0-9_]*\b`)
var internal = regexp.MustCompile(`internal/[a-z0-9_/]+/`)

func main() {
	paths, err := filepath.Glob("../agent-docs/layout/*.md")
	must(err)
	var out bytes.Buffer
	fmt.Fprintln(&out, "# Layout lookup index")
	fmt.Fprintln(&out)
	fmt.Fprintln(&out, "Run `go -C _lookup run .` from the repository root to regenerate.")
	fmt.Fprintln(&out, "Run `go -C _lookup run . -check` to check freshness.")
	fmt.Fprintln(&out, "Read the named layout file for the matching code and design pointers.")
	fmt.Fprintln(&out, "Internal package descriptions below are shortened; read the linked layout files for details.")
	fmt.Fprintln(&out, "This router lists selected symbols, not every declaration, constant, variable or test.")
	fmt.Fprintln(&out)
	fmt.Fprintln(&out, "Public API tests use `apitest/`; private tests come from the pinned `decad-test` overlay.")
	fmt.Fprintln(&out, "Shard manifests are `.github/test-shards.txt` and `.github/test-shards-apitest.txt`; `_shardgen/` assigns tests.")
	fmt.Fprintln(&out, "Read `agent-docs/testing.md` for the private-test and shard rules.")
	packages := map[string]string{}
	for _, path := range paths {
		data, err := os.ReadFile(path)
		must(err)
		for _, line := range strings.Split(string(data), "\n") {
			cells := strings.Split(line, "|")
			if len(cells) < 3 {
				continue
			}
			name := strings.Trim(strings.TrimSpace(cells[1]), "`")
			if strings.HasSuffix(name, "/") && !strings.Contains(strings.TrimSuffix(name, "/"), "/") {
				packages[name] = strings.TrimSpace(cells[2])
			}
		}
	}
	for _, name := range []string{".", "decadtest", "linkage", "report"} {
		f, err := parser.ParseFile(token.NewFileSet(), filepath.Join("..", name, "doc.go"), nil, parser.PackageClauseOnly|parser.ParseComments)
		if err != nil && name == "decadtest" {
			fmt.Fprintln(os.Stderr, "install the pinned private test overlay; see agent-docs/testing.md:", err)
			os.Exit(1)
		}
		must(err)
		if f.Doc != nil {
			packages[name+"/"] = doc.Synopsis(f.Doc.Text())
		}
	}
	fmt.Fprintln(&out)
	fmt.Fprintln(&out, "## Public packages")
	fmt.Fprintln(&out)
	fmt.Fprintln(&out, "| Package | Purpose |\n|---|---|")
	for _, name := range []string{"./", "bodywire/", "decadtest/", "dynamics/", "export/", "linkage/", "parts/", "report/"} {
		description := strings.SplitN(packages[name], ". ", 2)[0]
		fmt.Fprintf(&out, "| `%s` | %s |\n", name, description)
	}
	for _, path := range paths {
		data, err := os.ReadFile(path)
		must(err)
		fmt.Fprintf(&out, "\n## %s\n\n", strings.TrimPrefix(path, "../"))
		topics := make(map[string]struct{})
		internalPackages := make(map[string]string)
		lines := strings.Split(string(data), "\n")
		if len(lines) > 2 && lines[2] != "" && !strings.HasPrefix(lines[2], "#") {
			fmt.Fprintln(&out, lines[2])
			fmt.Fprintln(&out)
		}
		for _, line := range strings.Split(string(data), "\n") {
			if !strings.HasPrefix(line, "| `") {
				continue
			}
			cells := strings.Split(line, "|")
			if len(cells) < 3 {
				continue
			}
			description := shortDescription(strings.TrimSpace(cells[2]))
			for _, name := range internal.FindAllString(cells[1], -1) {
				internalPackages[strings.TrimPrefix(name, "internal/")] = description
			}
			if strings.HasPrefix(filepath.Base(path), "internal-") {
				continue
			}
			for _, match := range quoted.FindAllStringSubmatch(cells[2], -1) {
				for _, item := range symbol.FindAllString(match[1], -1) {
					topics[item] = struct{}{}
				}
			}
		}
		var words []string
		for topic := range topics {
			words = append(words, topic)
		}
		slices.Sort(words)
		wrap(&out, words)
		if len(internalPackages) != 0 {
			var names []string
			for name := range internalPackages {
				names = append(names, name)
			}
			slices.Sort(names)
			fmt.Fprintln(&out, "\nInternal packages:")
			for _, name := range names {
				fmt.Fprintf(&out, "- `%s`: %s\n", name, internalPackages[name])
			}
		}
	}
	output := "../agent-docs/lookup-index.md"
	if len(os.Args) == 2 && os.Args[1] == "-check" {
		old, err := os.ReadFile(output)
		must(err)
		if !bytes.Equal(old, out.Bytes()) {
			fmt.Fprintln(os.Stderr, "lookup index is stale; install the pinned private test overlay, then run go -C _lookup run .")
			os.Exit(1)
		}
		return
	}
	if len(os.Args) != 1 {
		fmt.Fprintln(os.Stderr, "usage: go -C _lookup run . [-check]")
		os.Exit(2)
	}
	must(os.WriteFile(output, out.Bytes(), 0644))
}

func shortDescription(text string) string {
	quoted := false
	for i := 0; i < len(text); i++ {
		switch text[i] {
		case '`':
			quoted = !quoted
		case '(', ',', ';', ':':
			if !quoted {
				return strings.TrimSpace(text[:i])
			}
		case '.':
			if !quoted && i+1 < len(text) && text[i+1] == ' ' {
				return strings.TrimSpace(text[:i])
			}
		}
		if !quoted && i > 30 && strings.HasPrefix(text[i:], " and ") {
			return strings.TrimSpace(text[:i])
		}
	}
	return text
}

func wrap(out *bytes.Buffer, words []string) {
	line := ""
	for _, word := range words {
		if len(line)+len(word)+2 > 110 {
			fmt.Fprintln(out, line)
			line = ""
		}
		if line != "" {
			line += ", "
		}
		line += word
	}
	if line != "" {
		fmt.Fprintln(out, line)
	}
}

func must(err error) {
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
