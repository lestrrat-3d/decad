package meshrepair

import (
	"context"

	"github.com/lestrrat-3d/r3"
)

// SplitFlatOnly runs the split beside flat triangles alone, with no weld, no
// orientation and no hole fill, as the STEP and IGES readers run it
// (agent-docs/mesh-import-design.md §7.1). It splits and drops as Repair does
// with SplitFlat, keeps the vertex list, and returns new triangles; triangles
// is not changed. It splits nothing and reports false where Repair would drop a
// triangle with area, a repeat of an earlier one: the result would then not
// cover the same surface. Its only error is the context's.
//
// What this closes is what those readers return, so a change to the split
// changes their results too.
func SplitFlatOnly(ctx context.Context, vertices []r3.Vec, triangles [][3]int) ([][3]int, bool, error) {
	var st Stats
	s := &splitter{ctx: ctx, patchOf: map[edge]int{}}
	exact, line, err := s.prepare(vertices, triangles, &st)
	if err != nil || s.repeats > 0 {
		return nil, false, err
	}
	out, err := s.split(exact, line, &st)
	if err != nil {
		return nil, false, err
	}
	return out, true, nil
}
