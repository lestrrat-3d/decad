package revolveseat

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// AxialHalf is the Cut of a full ring torus by a box with one face on a plane through the axis, which takes that whole
// side: the same Revolve turned a half turn (agent-docs/coplanar-contact-design.md §29.14). Every gate is read in exact
// numbers off the two records. A miss leaves the pair to another route.
func AxialHalf(ctx context.Context, op meshbool.OperationKind, target, tool *topo.Body) (revolveplan.Payload, bool, error) {
	none := revolveplan.Payload{}
	if err := ctx.Err(); err != nil {
		return none, false, err
	}
	if op != meshbool.OpCut || !target.Solid || !tool.Solid || target.Kind != topo.BodySolid || tool.Kind != topo.BodySolid {
		return none, false, nil
	}
	rp, ok := target.Payload.(revolveplan.Payload)
	if !ok || !plainRevolve(rp) || rp.OutlineDelta() != 0 || rp.OriginRest != (r3.Vec{}) {
		return none, false, nil
	}
	pp, ok := tool.Payload.(prismrecord.Payload)
	if !ok || pp.Xform != rp.Xform || !ExactPrism(pp) || len(pp.Profile.Holes) != 0 {
		return none, false, nil
	}
	low, high, reach, ok := ringExtents(rp)
	if !ok {
		return none, false, nil
	}
	box, ok := boxAlong(rp, pp)
	if !ok || box.lo[0].Cmp(low) > 0 || box.hi[0].Cmp(high) < 0 {
		return none, false, nil
	}
	neg := new(big.Rat).Neg(reach)
	covers := func(k int) bool { return box.lo[k].Cmp(neg) <= 0 && box.hi[k].Cmp(reach) >= 0 }
	// The box takes one side of the plane square to direction k through the axis, and the Revolve keeps the half turn
	// from t0 to t1, in turns from its section's half plane.
	var k int
	var t0, t1 *big.Rat
	switch {
	case covers(2) && box.lo[1].Sign() == 0 && box.hi[1].Cmp(reach) >= 0:
		k, t0, t1 = 1, big.NewRat(1, 4), big.NewRat(3, 4)
	case covers(2) && box.hi[1].Sign() == 0 && box.lo[1].Cmp(neg) <= 0:
		k, t0, t1 = 1, big.NewRat(-1, 4), big.NewRat(1, 4)
	case covers(1) && box.lo[2].Sign() == 0 && box.hi[2].Cmp(reach) >= 0:
		k, t0, t1 = 2, big.NewRat(1, 2), big.NewRat(1, 1)
	case covers(1) && box.hi[2].Sign() == 0 && box.lo[2].Cmp(neg) <= 0:
		k, t0, t1 = 2, new(big.Rat), big.NewRat(1, 2)
	default:
		return none, false, nil
	}
	names := axisFace(rp, pp, tool, k)
	if names == nil {
		return none, false, nil
	}
	angle := func(t *big.Rat) (float64, revolveangle.Angle) {
		f, _ := t.Float64()
		return 2 * math.Pi * f, revolveangle.Angle{Rad: new(big.Rat), Turn: t}
	}
	rp.Full, rp.HalfCut = false, true
	rp.Phi0, rp.Den.Phi0 = angle(t0)
	rp.Phi1, rp.Den.Phi1 = angle(t1)
	rp.SourceSideOrigins = [][][]provenance.Ref{{sourceFace(target, rp, 0)}}
	rp.SourceCapOrigins = [2][]provenance.Ref{names, slices.Clone(names)}
	return rp, true, nil
}

// ringExtents is the span along the axis and the farthest reach from it of a meridian that is one whole circle clear
// of the axis.
func ringExtents(rp revolveplan.Payload) (low, high, reach *big.Rat, ok bool) {
	if len(rp.Profile.Outer.Segments) != 1 {
		return nil, nil, nil, false
	}
	circle, ok := rp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return nil, nil, nil, false
	}
	m, ok := readLoop(rp)
	if !ok || !m.segs[0].arc || !m.segs[0].whole {
		return nil, nil, nil, false
	}
	c, radius := m.segs[0], ratOf(circle.Radius.Mag())
	if c.cr.Cmp(radius) <= 0 {
		return nil, nil, nil, false
	}
	return new(big.Rat).Sub(c.cz, radius), new(big.Rat).Add(c.cz, radius), new(big.Rat).Add(c.cr, radius), true
}

// axisFace names the face of the box tool that lies on rp's plane square to basis direction k (boxAlong's) through the
// axis: a side wall, or else one of the prism's caps.
func axisFace(rp revolveplan.Payload, pp prismrecord.Payload, tool *topo.Body, k int) []provenance.Ref {
	roles := topobuild.FacesByRole(tool)
	name := func(role string) []provenance.Ref {
		if face := roles[role]; face != nil {
			return slices.Clone(face.Origins)
		}
		return nil
	}
	b := rp.Basis()
	anchor, ok := rp.Lift().ExactAnchor()
	if !ok {
		return nil
	}
	dir := proofarith.DyVec([3]r3.Vec{b.W, b.E0, b.E1}[k])
	on := func(p sectionrecord.Point2, z float64) bool {
		return proofarith.DvDot(proofarith.DvSub(prismPoint(pp, p, z), anchor), dir).Rat().Sign() == 0
	}
	for i, seg := range pp.Profile.Outer.Segments {
		if line, ok := seg.(sectionrecord.LineSeg); ok && on(line.Start, pp.Z0) && on(line.End, pp.Z0) && on(line.Start, pp.Z1) {
			return name(fmt.Sprintf("side(0,%d)", i))
		}
	}
	first, ok := pp.Profile.Outer.Segments[0].(sectionrecord.LineSeg)
	if !ok {
		return nil
	}
	if on(first.Start, pp.Z0) && on(first.End, pp.Z0) {
		return name(provenance.RoleCapStart)
	}
	if on(first.Start, pp.Z1) && on(first.End, pp.Z1) {
		return name(provenance.RoleCapEnd)
	}
	return nil
}
