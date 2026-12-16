package planarsnapshot

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/pair/planar"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// PlaceIdentity is Place at the identity pose, reusing the vertices and derived
// data of an earlier call while some copy of that solid is still alive. A reuse
// charges budget the steps Place takes for an admitted placement, one per vertex
// and then one poll per triangle, so charges and outcomes do not depend on
// whether the earlier copy was collected. The solid's slices and derived data
// are shared by callers and must not be written. A refused or stopped placement
// is not kept.
func PlaceIdentity(budget *proofbound.WorkBudget, snapshot *SnapshotEntry) (planar.PlanarSolid, bool, error) {
	held := snapshot.identity.Load()
	if held != nil {
		solid, alive := held.Solid(slices.Clip(snapshot.Solid.Tris), slices.Clip(snapshot.Solid.Faces))
		if alive {
			if _, err := budget.StepN(uint64(len(solid.Verts))); err != nil {
				return planar.PlanarSolid{}, false, err
			}
			if _, err := budget.StepN(uint64(len(solid.Tris))); err != nil {
				return planar.PlanarSolid{}, false, err
			}
			return solid, true, nil
		}
	}
	solid, ok, err := Place(budget, snapshot, r3.Identity())
	if err != nil || !ok {
		return planar.PlanarSolid{}, false, err
	}
	if next, ok := planar.HoldPose(&solid, snapshot.Topology); ok {
		// Racing first callers each keep their own equal solid; one is referred to.
		snapshot.identity.CompareAndSwap(held, &next)
	}
	return solid, true, nil
}

// Place maps a cached snapshot's vertices through pose into a
// fresh vertex slice and audits the result: the snapshot's topology already
// passed the combinatorial half of planar.CheckPlanarSolid, and
// planar.CheckPlanarPose runs the coordinate half and attaches the pose's
// derived data. The triangle and face slices are shared with the cache,
// clipped so no append can reach its storage.
func Place(budget *proofbound.WorkBudget, snapshot *SnapshotEntry,
	pose r3.Transform) (planar.PlanarSolid, bool, error) {
	solid := planar.PlanarSolid{Verts: make([]proofarith.DyV3, len(snapshot.Solid.Verts)),
		Tris: slices.Clip(snapshot.Solid.Tris), Faces: slices.Clip(snapshot.Solid.Faces)}
	place := proofarith.NewDyadicMap(pose)
	for i, v := range snapshot.Solid.Verts {
		if err := budget.Step(); err != nil {
			return planar.PlanarSolid{}, false, err
		}
		solid.Verts[i] = place.Apply(v)
	}
	audited, err := planar.CheckPlanarPose(&solid, snapshot.Topology, budget.Step)
	if err != nil || !audited {
		return planar.PlanarSolid{}, false, err
	}
	return solid, true, nil
}
