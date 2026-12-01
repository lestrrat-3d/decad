// Command lookup indexes the existing layout descriptions.
package main

import (
	"bytes"
	"fmt"
	"os"
	"path/filepath"
	"strings"
)

func main() {
	paths, err := filepath.Glob("../agent-docs/layout/*.md")
	must(err)
	var out bytes.Buffer
	fmt.Fprintln(&out, "# Layout lookup index")
	fmt.Fprintln(&out)
	fmt.Fprintln(&out, "Run `go -C _lookup run .` from the repository root to regenerate.")
	fmt.Fprintln(&out, "Run `go -C _lookup run . -check` to check freshness.")
	fmt.Fprintln(&out, "Read the named layout file for the matching code and design pointers.")
	fmt.Fprintln(&out, "This index summarizes layout rows; it does not list every declaration or test.")
	fmt.Fprintln(&out, "For shard manifests and assignment rules, read `agent-docs/testing.md`.")
	for _, path := range paths {
		data, err := os.ReadFile(path)
		must(err)
		fmt.Fprintf(&out, "\n## %s\n\n", strings.TrimPrefix(path, "../"))
		fmt.Fprintln(&out, "| File or package | Responsibility |")
		fmt.Fprintln(&out, "|---|---|")
		for _, line := range strings.Split(string(data), "\n") {
			if !strings.HasPrefix(line, "| `") {
				continue
			}
			cells := strings.Split(line, "|")
			if len(cells) < 3 {
				continue
			}
			description := strings.TrimSpace(cells[2])
			if len(description) > 80 {
				cut := strings.LastIndex(description[:80], " ")
				if cut > 0 {
					description = description[:cut] + "…"
				}
			}
			fmt.Fprintf(&out, "| %s | %s |\n", strings.TrimSpace(cells[1]), description)
		}
	}
	output := "../agent-docs/lookup-index.md"
	if len(os.Args) == 2 && os.Args[1] == "-check" {
		old, err := os.ReadFile(output)
		must(err)
		if !bytes.Equal(old, out.Bytes()) {
			fmt.Fprintln(os.Stderr, "lookup index is stale; run go -C _lookup run .")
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

func must(err error) {
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
