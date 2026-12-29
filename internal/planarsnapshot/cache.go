package planarsnapshot

import (
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/pair/planar"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// ConvexityEntry is a body's cached convexity certificate at its identity
// pose. Positive-determinant affine poses preserve the certificate.
type ConvexityEntry struct {
	ChordBits uint64
	ChordFree bool
	Convex    bool
}

// SnapshotEntry is a body's cached exact held snapshot at its identity query
// pose, or its refusal when OK is false. ChordFree snapshots serve every chord.
// Its slices are shared by readers and never written after the entry is stored;
// identity is the one field set later.
type SnapshotEntry struct {
	ChordBits uint64
	ChordFree bool
	OK        bool
	Solid     planar.PlanarSolid
	Delta     proofarith.Dyadic
	Topology  *planar.PlanarTopology
	// Local says where Delta's surface patches lie, nil where Delta holds everywhere.
	Local *LocalBounds
	// identity refers weakly to the last identity placement PlaceIdentity made.
	identity atomic.Pointer[planar.HeldPose]
}

// LocalBounds splits a held displacement by place (agent-docs/multibody-dynamics-design.md §10.4): every point of the
// held or the true boundary lies within Base of the other boundary, or within Reach of a patch's segment and then within
// that patch's Bound of it. All figures are at the identity pose.
type LocalBounds struct {
	Base    proofarith.Dyadic
	Patches []LocalPatch
}

// LocalPatch is one surface patch whose Bound exceeds LocalBounds.Base.
type LocalPatch struct {
	A, B         proofarith.DyV3
	Reach, Bound proofarith.Dyadic
}

// ServesChord reports whether the entry stands for the requested chord.
func (e *SnapshotEntry) ServesChord(bits uint64) bool {
	return e.ChordFree || e.ChordBits == bits
}
