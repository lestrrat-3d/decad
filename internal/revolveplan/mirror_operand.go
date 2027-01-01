package revolveplan

import (
	"errors"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// errInexactPoint reports a meridian point whose mirrored coordinates round.
var errInexactPoint = fmt.Errorf(`%w: a mirrored meridian point is not exact`, decaderr.ErrUnsupported)

// axisMirror returns the map from b's meridian plane into a's where the two
// full revolutions share one axis line and that map is precisely the mirror
// that turns the axis around (agent-docs/prism-boolean-design.md Part G §3).
// Such a map keeps every radius, so both bodies stay full turns of a's plane.
// Every relation is compared exactly; anything else reports false.
func axisMirror(a, b Payload) (r3.Transform, bool) {
	// A rounded axis states no line the two could be proven to share.
	if !plainFullTurn(a) || !plainFullTurn(b) || a.OriginRest != (r3.Vec{}) || b.OriginRest != (r3.Vec{}) || a.Ax.DU != b.Ax.DU || a.Ax.DV != b.Ax.DV ||
		max(a.Ax.AUBound, a.Ax.AVBound, a.Ax.DUBound, a.Ax.DVBound,
			b.Ax.AUBound, b.Ax.AVBound, b.Ax.DUBound, b.Ax.DVBound) != 0 {
		return r3.Transform{}, false
	}
	relative, exact, err := prismplacement.ComposeExact(a.Meridian().PlacementOperand(), b.Meridian().PlacementOperand())
	if err != nil || !exact || !relative.Reflection {
		return r3.Transform{}, false
	}
	m := relative.Map
	along, across, normal := r3.NewVec(a.Ax.DU, a.Ax.DV, 0), r3.NewVec(-a.Ax.DV, a.Ax.DU, 0), r3.NewVec(0, 0, 1)
	turns := func(v, want r3.Vec) bool {
		return proofarith.DvEqual(proofarith.DvTransform(m, proofarith.DyVec(v)),
			proofarith.DvAdd(proofarith.DyVec(m.Translation()), proofarith.DyVec(want)))
	}
	if m.Translation().Z != 0 || !turns(along, along.Scale(-1)) || !turns(across, across) || !turns(normal, normal) {
		return r3.Transform{}, false
	}
	if !sameTurnDepth(a, b) {
		return r3.Transform{}, false
	}
	offset := proofarith.DvSub(proofarith.DvTransform(m, proofarith.DyVec(r3.NewVec(b.Ax.AU, b.Ax.AV, 0))),
		proofarith.DyVec(r3.NewVec(a.Ax.AU, a.Ax.AV, 0)))
	return m, proofarith.DvDot(offset, proofarith.DyVec(across)).IsZero()
}

// sameTurnDepth reports whether the two placed records state one direction and
// one length out of their meridian planes, up to sign. A revolve reads it as
// the exact cross product of the frame's held U and V (massmoment.PlaneMap),
// not as the held normal ComposeExact compares, and the two can differ by a
// rounding: the bodies' radii out of the plane then differ as well.
func sameTurnDepth(a, b Payload) bool {
	ma, errA := massmoment.PlaneMap(a.Frame, a.Xform)
	mb, errB := massmoment.PlaneMap(b.Frame, b.Xform)
	if errA != nil || errB != nil {
		return false
	}
	same, opposite := true, true
	for i := range 3 {
		x, y := ma[i][2], mb[i][2]
		same = same && x.Cmp(y) == 0
		opposite = opposite && x.Cmp(new(big.Rat).Neg(y)) == 0
	}
	return same || opposite
}

// mirrorMeridian restates b's one-loop meridian under m, walked backwards so
// that it keeps its winding: segment i becomes segment n-1-i. The float bounds
// how far a reversed arc lies from the image of b's (prismcells.ArcRadiusShift).
// It reports false where a coordinate would round or a segment cannot be
// reversed whole.
func mirrorMeridian(budget *proofbound.WorkBudget, b Payload, m r3.Transform) (momentinput.Profile, float64, bool, error) {
	outer, charge, err := prismcells.RewindLoop(budget, b.Profile.Outer, func(p sectionrecord.Point2) (sectionrecord.Point2, error) {
		in := r3.NewVec(p.U, p.V, 0)
		out := m.Apply(in)
		if !proofbound.FiniteVec(out) || !proofarith.DvEqual(proofarith.DvTransform(m, proofarith.DyVec(in)), proofarith.DyVec(out)) {
			return sectionrecord.Point2{}, errInexactPoint
		}
		return sectionrecord.Point2{U: out.X, V: out.Y}, nil
	})
	if errors.Is(err, decaderr.ErrUnsupported) {
		return momentinput.Profile{}, 0, false, nil
	}
	if err != nil || charge != 0 {
		return momentinput.Profile{}, 0, false, err
	}
	shift, err := prismcells.ArcRadiusShift(budget, b.Profile.Outer)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return momentinput.Profile{}, 0, false, nil
	}
	if err != nil {
		return momentinput.Profile{}, 0, false, err
	}
	return momentinput.Profile{Outer: outer}, shift, true, nil
}
