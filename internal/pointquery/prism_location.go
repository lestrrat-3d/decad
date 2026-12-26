package pointquery

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// prismReading is a prism record with an undisplaced section and exact levels
// (agent-docs/point-containment-design.md §7).
type prismReading struct {
	into    partMap
	z0, z1  level
	profile regionReading
}

// level is one exact level with its enclosure.
type level struct {
	z    *big.Rat
	near intervaljet.Interval
}

func newLevel(z *big.Rat) level { return level{z: z, near: nearRat(z)} }

// readPrism reads pp, or returns unread where the record is not one this route reads exactly.
func readPrism(budget *proofbound.WorkBudget, pp prismrecord.Payload) (reading, error) {
	if pp.SectionDelta != 0 || pp.SurfaceResult ||
		pp.Z0Delta < 0 || math.IsNaN(pp.Z0Delta) || math.IsInf(pp.Z0Delta, 0) ||
		pp.Z1Delta < 0 || math.IsNaN(pp.Z1Delta) || math.IsInf(pp.Z1Delta, 0) {
		return unread{}, nil
	}
	z0, z1 := pp.DenotedZ0(), pp.DenotedZ1()
	if z0 == nil || z1 == nil || z0.Cmp(z1) >= 0 {
		return unread{}, nil
	}
	into, ok := prismMap(pp.Frame, pp.Xform)
	if !ok {
		return unread{}, nil
	}
	profile, err := readRegion(budget, pp.Profile)
	if err != nil {
		return nil, err
	}
	return &prismReading{into: into, z0: newLevel(z0), z1: newLevel(z1), profile: profile}, nil
}

func (r *prismReading) locate(budget *proofbound.WorkBudget, p r3.Vec) (Location, bool, error) {
	near := r.into.rounded(p)
	q := &roundedPoint{u: near[0], v: near[1]}
	lower, upper := q.sign(near[2].Sub(r.z0.near)), q.sign(near[2].Sub(r.z1.near))
	if !q.uncertain {
		at, decided, err := r.classify(budget, lower, upper, q)
		if err != nil || !q.uncertain {
			return at, decided, err
		}
	}
	local := r.into.exact(p)
	return r.classify(budget, local[2].Cmp(r.z0.z), local[2].Cmp(r.z1.z), planePoint{u: local[0], v: local[1]})
}

// classify reads a point by its signs against the two levels and its place q in the plane.
func (r *prismReading) classify(budget *proofbound.WorkBudget, lower, upper int, q regionQuery) (Location, bool, error) {
	if lower < 0 || upper > 0 {
		return Outside, true, nil
	}
	class, err := r.profile.locate(budget, q)
	if err != nil {
		return Undecided, false, err
	}
	at := regionLocation(class)
	if at == Inside && (lower == 0 || upper == 0) {
		at = OnBoundary
	}
	return at, at != Undecided, nil
}
