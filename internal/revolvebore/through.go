package revolvebore

import (
	"context"
	"math"
	"math/big"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Through describes a round bore that runs parallel to the axis, off it, through two flat faces square to the axis
// (agent-docs/coplanar-contact-design.md §29.12). It is nil on a Candidate whose bore runs on the axial frame.
type Through struct {
	// Levels are the tool's own levels at the low and the high flat face.
	Levels [2]float64
	// Margin is a proven lower bound of the distance from the bore to every other boundary of the turned part.
	Margin float64
}

// PrepareThrough admits a Cut of a full or partial Revolve by one round prism that runs parallel to the axis through
// two flat faces of it. ok is false, with no error, where the pair is not of that class. rp is target's Revolve record,
// which the caller reads from a sweep where target is one.
func PrepareThrough(ctx context.Context, rp revolveplan.Payload, target, tool *topo.Body) (Candidate, bool, error) {
	if err := ctx.Err(); err != nil {
		return Candidate{}, false, err
	}
	pp, ok := throughOperands(rp, target, tool)
	if !ok {
		return Candidate{}, false, nil
	}
	circle, ok := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return Candidate{}, false, nil
	}
	// SpanOf proves the frames at any two levels; the flat faces are not known yet.
	span, ok := SpanOf(rp, 0, 1, pp)
	if !ok {
		return Candidate{}, false, nil
	}
	radius := circle.Radius.Base()
	cu, cv := proofarith.FloatRat(circle.Center.U), proofarith.FloatRat(circle.Center.V)
	r := proofarith.FloatRat(radius)
	if cu == nil || cv == nil || r == nil || r.Sign() <= 0 {
		return Candidate{}, false, nil
	}
	du, dv := new(big.Rat).Sub(cu, span.Centre[0]), new(big.Rat).Sub(cv, span.Centre[1])
	bore := disk{fromAxis: new(big.Rat).Add(new(big.Rat).Mul(du, du), new(big.Rat).Mul(dv, dv)), radius: r}
	loops := append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...)
	flats, margin, ok := throughFlats(rp, loops, bore)
	if !ok {
		return Candidate{}, false, nil
	}
	point, ok := boreAcrossAxis(rp, pp.Frame.Origin(), pp.Frame.U(), pp.Frame.V(), circle.Center)
	if !ok {
		return Candidate{}, false, nil
	}
	// A thinner wall would need the record's meshes chorded past their work limits.
	if margin, ok = insideTurn(rp, point, bore.radius, margin); !ok || margin < radius/8 {
		return Candidate{}, false, nil
	}
	low, high := proofarith.FloatRat(flats[0].z), proofarith.FloatRat(flats[1].z)
	if low == nil || high == nil || span.Low.Cmp(low) >= 0 || span.High.Cmp(high) <= 0 {
		return Candidate{}, false, nil
	}
	// The tool's level at an axis coordinate. Its start cap stands at the span's low end, or at the high one where the
	// prism runs against the axis.
	level := func(s *big.Rat) (float64, bool) {
		z := proofarith.FloatRat(pp.Z0)
		if span.Reversed {
			z = proofarith.FloatRat(pp.Z1)
			z.Sub(z, new(big.Rat).Sub(s, span.Low))
		} else {
			z.Add(z, new(big.Rat).Sub(s, span.Low))
		}
		f, exact := z.Float64()
		return f, exact
	}
	z0, ok0 := level(low)
	z1, ok1 := level(high)
	if !ok0 || !ok1 {
		return Candidate{}, false, nil
	}
	cut := pp
	cut.Z0, cut.Z1 = min(z0, z1), max(z0, z1)
	cut.Z0Denoted, cut.Z1Denoted = prismplacement.LevelDenotation{}, prismplacement.LevelDenotation{}
	mer := Meridian{Low: flats[0].z, High: flats[1].z, LowCapSegment: flats[0].segment, HighCapSegment: flats[1].segment}
	return Candidate{Revolve: rp, Tool: cut, OriginalTool: cut, ToolReversed: span.Reversed, Meridian: mer,
		Through:       &Through{Levels: [2]float64{z0, z1}, Margin: margin},
		TargetOrigins: revolveRoles(target), ToolOrigins: sourceOrigins(tool)}, true, ctx.Err()
}

func throughOperands(rp revolveplan.Payload, target, tool *topo.Body) (prismrecord.Payload, bool) {
	var none prismrecord.Payload
	if target == nil || tool == nil || !target.Solid || !tool.Solid ||
		target.Kind != topo.BodySolid || tool.Kind != topo.BodySolid {
		return none, false
	}
	loops := append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...)
	if rp.Full || rp.SurfaceResult || rp.OutlineDelta() != 0 || rp.SectionWhole || rp.BlendDelta != 0 || len(rp.BlendSegs) != 0 ||
		rp.BlendKind != "" || rp.DraftCircleCaps || rp.DraftCircleShellRoles || rp.OriginRest.X != 0 ||
		rp.OriginRest.Y != 0 || rp.OriginRest.Z != 0 || rp.Ax.AUBound != 0 || rp.Ax.AVBound != 0 ||
		rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 || rp.Ax.Snap != (revolveaxis.SnapAllow{}) ||
		rp.Ax.RadialAdmitAllow != 0 || !classbgeom.NaturalRecord(loops) {
		return none, false
	}
	pp, ok := toolOperand(tool)
	// One placement for both keeps the bore exactly where it is under every later placement.
	if !ok || pp.Xform != rp.Xform || len(pp.Profile.Outer.Segments) != 1 {
		return none, false
	}
	return pp, true
}

// disk is the bore's section seen along the axis: the square of its centre's distance from the axis, and its radius.
type disk struct{ fromAxis, radius *big.Rat }

// within reports that the disk, grown by gap, lies inside the circle of radius r about the axis.
func (d disk) within(r, gap *big.Rat) bool {
	rest := new(big.Rat).Sub(r, new(big.Rat).Add(d.radius, gap))
	return rest.Sign() > 0 && d.fromAxis.Cmp(new(big.Rat).Mul(rest, rest)) < 0
}

// beyond reports that the disk, grown by gap, lies outside the circle of radius r about the axis.
func (d disk) beyond(r, gap *big.Rat) bool {
	sum := new(big.Rat).Add(r, new(big.Rat).Add(d.radius, gap))
	return sum.Sign() > 0 && d.fromAxis.Cmp(new(big.Rat).Mul(sum, sum)) > 0
}

type flat struct {
	z       float64
	segment int
}

// throughFlats finds the two segments of the outer loop that run across the bore's whole range of distances from the
// axis at one axis coordinate each, and proves every other segment of the meridian clear of that range. The bore then
// meets the turned part between those two faces and nowhere else. The margin is the clearance it proved.
func throughFlats(rp revolveplan.Payload, loops []sectionrecord.LoopRecord, bore disk) ([2]flat, float64, bool) {
	var none [2]flat
	from, _ := bore.fromAxis.Float64()
	radius, _ := bore.radius.Float64()
	distance := math.Sqrt(from)
	work := freeform.NewFreeformWork()
	var found []flat
	margin := radius
	// apart proves the bore, grown by half the estimated slack, on one side of a segment's range [lo, hi].
	apart := func(lo, hi *big.Rat, across bool) bool {
		l, _ := lo.Float64()
		h, _ := hi.Float64()
		slack := max(l-distance-radius, distance-radius-h)
		if across {
			slack = min(distance-radius-l, h-distance-radius)
		}
		if slack = min(slack/2, margin); !(slack > 0) {
			return false
		}
		g := proofarith.FloatRat(slack)
		margin = slack
		if across {
			return bore.beyond(lo, g) && bore.within(hi, g)
		}
		return bore.within(lo, g) || bore.beyond(hi, g)
	}
	for l, loop := range loops {
		for i, segment := range loop.Segments {
			switch s := segment.(type) {
			case sectionrecord.LineSeg:
				z0, r0, ok0 := exactAxisPoint(rp, s.Start)
				z1, r1, ok1 := exactAxisPoint(rp, s.End)
				lo, hi := proofarith.FloatRat(min(r0, r1)), proofarith.FloatRat(max(r0, r1))
				if !ok0 || !ok1 || lo == nil || hi == nil || lo.Sign() < 0 {
					return none, 0, false
				}
				if apart(lo, hi, false) {
					continue
				}
				if l != 0 || z0 != z1 || !apart(lo, hi, true) {
					return none, 0, false
				}
				found = append(found, flat{z: z0, segment: i})
			case sectionrecord.ArcSeg, sectionrecord.CircleSeg:
				w, err := boundarywalk.WalkOf(segment, work)
				if err != nil || !w.IsCircular() {
					return none, 0, false
				}
				_, centre, ok := exactAxisPoint(rp, sectionrecord.Point2{U: w.CU, V: w.CV})
				reach := proofarith.FloatRat(proofbound.AbsSumUpper(w.Radius, w.RadiusBound,
					proofbound.WalkEndBoundAllow(w.StartBound), proofbound.WalkEndBoundAllow(w.EndBound)))
				c := proofarith.FloatRat(centre)
				if !ok || reach == nil || c == nil ||
					!apart(new(big.Rat).Sub(c, reach), new(big.Rat).Add(c, reach), false) {
					return none, 0, false
				}
			default:
				return none, 0, false
			}
		}
	}
	if len(found) != 2 || found[0].z == found[1].z {
		return none, 0, false
	}
	slices.SortFunc(found, func(a, b flat) int {
		if a.z < b.z {
			return -1
		}
		return 1
	})
	return [2]flat{found[0], found[1]}, margin, true
}

// boreAcrossAxis is the bore centre's two exact coordinates from the axis, along the sweep's zero and quarter-turn
// directions. SpanOf has proven those directions unit and square.
func boreAcrossAxis(rp revolveplan.Payload, origin, u, v r3.Vec, centre sectionrecord.Point2) ([2]*big.Rat, bool) {
	anchor, ok := rp.Lift().ExactAnchor()
	if !ok {
		return [2]*big.Rat{}, false
	}
	point := proofarith.DvAdd(proofarith.DyVec(origin), proofarith.DvAdd(
		proofarith.DvScale(proofarith.DyVec(u), proofarith.MustDyOf(centre.U)),
		proofarith.DvScale(proofarith.DyVec(v), proofarith.MustDyOf(centre.V))))
	offset := proofarith.DvSub(point, anchor)
	b := rp.Basis()
	return [2]*big.Rat{proofarith.DvDot(offset, proofarith.DyVec(b.E0)).Rat(),
		proofarith.DvDot(offset, proofarith.DyVec(b.E1)).Rat()}, true
}

// insideTurn proves the bore clear of both end planes of a partial turn, on the side of each that the turn holds, and
// narrows margin to the clearance. The two half planes' common part lies in the turn for every width under a whole turn.
func insideTurn(rp revolveplan.Payload, point [2]*big.Rat, radius *big.Rat, margin float64) (float64, bool) {
	ends := [2]struct {
		angle revolveangle.Angle
		held  float64
	}{{rp.Den.Phi0, rp.Phi0}, {rp.Den.Phi1, rp.Phi1}}
	if ends[0].held > ends[1].held {
		ends[0], ends[1] = ends[1], ends[0]
	}
	r, _ := radius.Float64()
	for i, end := range ends {
		sin, cos, ok := end.angle.SinCosFor(end.held)
		if !ok {
			return 0, false
		}
		// cross(direction, point) is positive past the start; cross(point, direction) is positive before the end.
		sx := scaled(sin, point[0])
		cy := scaled(cos, point[1])
		low := new(big.Rat).Sub(cy.Lo, sx.Hi)
		if i == 1 {
			low = new(big.Rat).Sub(sx.Lo, cy.Hi)
		}
		l, _ := low.Float64()
		slack := min((l-r)/2, margin)
		if !(slack > 0) || low.Cmp(new(big.Rat).Add(radius, proofarith.FloatRat(slack))) <= 0 {
			return 0, false
		}
		margin = slack
	}
	return margin, true
}

func scaled(iv proofbound.RatInterval, k *big.Rat) proofbound.RatInterval {
	lo, hi := new(big.Rat).Mul(iv.Lo, k), new(big.Rat).Mul(iv.Hi, k)
	if lo.Cmp(hi) > 0 {
		lo, hi = hi, lo
	}
	return proofbound.RatInterval{Lo: lo, Hi: hi}
}

// revolveRoles is target's face origins keyed by the roles the Revolve's own build names them with. A sweep along an
// arc names a side face with its span first.
func revolveRoles(target *topo.Body) map[string][]provenance.Ref {
	result := make(map[string][]provenance.Ref)
	for role, origins := range sourceOrigins(target) {
		if rest, ok := strings.CutPrefix(role, "side(0,"); ok && strings.Count(rest, ",") == 1 {
			role = "side(" + rest
		}
		result[role] = origins
	}
	return result
}

// SwapCaps exchanges the two end caps' origins, for a Sweep that names them the other way round than its Revolve.
func SwapCaps(origins map[string][]provenance.Ref) {
	start, end := origins[provenance.RoleCapStart], origins[provenance.RoleCapEnd]
	origins[provenance.RoleCapStart], origins[provenance.RoleCapEnd] = end, start
}
