package patternassembly

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// parallelVerts is the vertex count from which the copies of a mesh body are built concurrently. A copy of a smaller
// mesh costs too little to pay for the goroutines.
const parallelVerts = 512

// InstanceWorkers is how many goroutines build n instances of a pattern. Only a mesh receiver's instances run
// concurrently: each only reads the receiver's payload and writes its own body, so the instances are those of a
// one-goroutine build. A work budget carried on ctx is one counter, so its caller stays on one goroutine.
func InstanceWorkers(ctx context.Context, payload topo.Payload, keeping bool, n int) int {
	held, ok := payload.(facetedrecord.Payload)
	if keeping || !ok || len(held.Verts) < parallelVerts || proofbound.CarriedWork(ctx) != nil {
		return 1
	}
	return orderedwork.EachWorkers(n, 2)
}
