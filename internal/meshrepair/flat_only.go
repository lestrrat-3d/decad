package meshrepair

import (
	"context"

	"github.com/lestrrat-3d/r3"
)

// SplitFlatOnly runs the split beside flat triangles alone, with no weld, no
// orientation and no hole fill, as the STEP and IGES readers run it
// (agent-docs/mesh-import-design.md §7.1). It splits and drops as Repair does
// with SplitFlat, keeps the vertex list, and returns new triangles; triangles
// is not changed. Its only error is the context's.
//
// What this closes is what those readers return, so a change to the split
// changes their results too.
func SplitFlatOnly(ctx context.Context, vertices []r3.Vec, triangles [][3]int) ([][3]int, error) {
	var st Stats
	return splitFlat(ctx, vertices, triangles, &st)
}
