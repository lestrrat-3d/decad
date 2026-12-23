package tessaudit

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/topo"
)

// Leave leaves run, a check of a mesh being built, to Document.Verify. Inside a
// modeling operation it is recorded for the result to inherit; every other
// caller asked for the mesh's proof, so it runs now
// (topo.SettleMeshChecks, which also records it for the mesh's cache entry).
// run MUST read only data nothing writes later.
func Leave(ctx context.Context, run func(context.Context) error) error {
	return topo.SettleMeshChecks(ctx, []*topo.HeldCheck{topo.NewHeldCheck(run)})
}
