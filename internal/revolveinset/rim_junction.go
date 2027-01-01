package revolveinset

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// junctionOf finds a circle that actually joins two consecutive walls of the
// void. The returned segment starts at the junction.
func junctionOf(rp revolveplan.Payload, body *topo.Body, discs [2]int, circle surfacegeom.Circle3) (int, bool) {
	if rp.OutlineDelta() != 0 || len(rp.Profile.Holes) != 0 {
		return 0, false
	}
	segs := rp.Profile.Outer.Segments
	faces := topobuild.FacesByRole(body)
	for i, seg := range segs {
		prev := (i + len(segs) - 1) % len(segs)
		if slices.Contains(discs[:], i) || slices.Contains(discs[:], prev) {
			continue
		}
		a, oka := wholeRimLine(segs[prev])
		b, okb := wholeRimLine(seg)
		if !oka || !okb || a.End != b.Start {
			continue
		}
		left, right := faces[fmt.Sprintf("side(0,%d)", prev)], faces[fmt.Sprintf("side(0,%d)", i)]
		if left == nil || right == nil || left == right {
			continue
		}
		for _, loop := range left.Loops {
			for _, co := range loop.CoEdges {
				e := co.Edge
				if rim, ok := e.Curve.(surfacegeom.Circle3); ok && rim == circle && slices.Contains(e.Faces, right) {
					return i, true
				}
			}
		}
	}
	return 0, false
}

func wholeRimLine(seg sectionrecord.CurveSegment) (sectionrecord.LineSeg, bool) {
	line, ok := seg.(sectionrecord.LineSeg)
	return line, ok && line.TStart == 0 && line.TEnd == 1
}

// rewriteJunction reverses the two void walls to read their material-side
// corner. The three vertices make a triangle containing the exact blend. Its
// feet must stay strictly inside the walls, and the smaller triangle ending
// at the feet must clear the rest of the meridian (coplanar-contact §29.6).
func rewriteJunction(ctx context.Context, rp revolveplan.Payload, segs []sectionrecord.CurveSegment, next int,
	discs [2]int, earlierMove float64, corner CornerBlend) ([]sectionrecord.CurveSegment, int, float64, bool, error) {
	prev := (next + len(segs) - 1) % len(segs)
	a, oka := wholeRimLine(segs[prev])
	b, okb := wholeRimLine(segs[next])
	q := a.End
	if !oka || !okb || q != b.Start || proofarith.Orient2Sign(b.End.U, b.End.V, q.U, q.V, a.Start.U, a.Start.V) <= 0 {
		return nil, 0, 0, false, nil
	}

	whole := func(a, b sectionrecord.Point2) sectionrecord.LineSeg {
		return sectionrecord.LineSeg{Start: a, End: b, TEnd: 1}
	}
	loop := sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
		whole(b.End, q), whole(q, a.Start), whole(a.Start, b.End),
	}}
	loops, err := offset2d.ProfileCornerLoopsBudget(proofbound.NewWorkBudget(ctx), momentinput.Profile{Outer: loop})
	if err != nil || len(loops) != 1 {
		return nil, 0, 0, false, err
	}
	ci := slices.IndexFunc(loops[0].Walks, func(w survey2d.SideWalk) bool { return w.StartU == q.U && w.StartV == q.V })
	if ci < 0 {
		return nil, 0, 0, false, nil
	}
	blend, charge, ok := corner(loop, loops[0].Walks, ci, 0)
	if !ok {
		return nil, 0, 0, false, nil
	}
	margin := proofbound.AbsSumUpper(charge, earlierMove)
	fits := func(end sectionrecord.Point2, cut float64) bool {
		limit := proofarith.FloatRat(proofbound.AbsSumUpper(cut, margin))
		length2 := proofarith.RatSquaredDistance3(q.U, q.V, 0, end.U, end.V, 0)
		return limit != nil && length2 != nil && new(big.Rat).Mul(limit, limit).Cmp(length2) < 0
	}
	patch := [3]sectionrecord.Point2{q, blend.FA, blend.FB}
	if !fits(b.End, blend.CutbackA) || !fits(a.Start, blend.CutbackB) ||
		!junctionInsideCaps(rp, discs, patch, margin) || !junctionPatchApart(segs, prev, next, patch, margin) {
		return nil, 0, 0, false, nil
	}
	var joint sectionrecord.CurveSegment
	switch s := blend.Connector.(type) {
	case sectionrecord.LineSeg:
		joint = whole(s.End, s.Start)
	case sectionrecord.ArcSeg:
		s.TStart, s.TEnd = s.TEnd, s.TStart
		joint = s
	default:
		return nil, 0, 0, false, nil
	}
	out := slices.Clone(segs)
	out[prev], out[next] = whole(a.Start, blend.FB), whole(blend.FA, b.End)
	return slices.Insert(out, next, joint), next, charge, true, nil
}

// junctionInsideCaps keeps the edit off the axis and on the original side
// of each opening plane. The projected margin uses the L1 norm as an upper
// bound on the length of the axis direction.
func junctionInsideCaps(rp revolveplan.Payload, discs [2]int, patch [3]sectionrecord.Point2, margin float64) bool {
	rat := proofarith.FloatRat
	dU, dV := rat(rp.Ax.DU), rat(rp.Ax.DV)
	axisU, axisV := rat(rp.Ax.AU), rat(rp.Ax.AV)
	distance := rat(proofbound.ProductUpper(margin, proofbound.AbsSumUpper(rp.Ax.DU, rp.Ax.DV)))
	if distance == nil {
		return false
	}
	axial := func(p sectionrecord.Point2) *big.Rat {
		return new(big.Rat).Add(new(big.Rat).Mul(rat(p.U), dU), new(big.Rat).Mul(rat(p.V), dV))
	}
	radial := func(p sectionrecord.Point2) *big.Rat {
		u, v := new(big.Rat).Sub(rat(p.U), axisU), new(big.Rat).Sub(rat(p.V), axisV)
		return new(big.Rat).Sub(new(big.Rat).Mul(u, dV), new(big.Rat).Mul(v, dU))
	}
	clearsLevel := func(a, b *big.Rat, side int) bool {
		gap := new(big.Rat).Sub(a, b)
		return gap.Sign() == side && gap.Abs(gap).Cmp(distance) > 0
	}
	zero, side := new(big.Rat), radial(patch[0]).Sign()
	for _, point := range patch {
		if !clearsLevel(radial(point), zero, side) {
			return false
		}
	}
	for _, disc := range discs {
		if disc < 0 {
			continue
		}
		line, ok := wholeRimLine(rp.Profile.Outer.Segments[disc])
		if !ok || axial(line.Start).Cmp(axial(line.End)) != 0 {
			return false
		}
		level := axial(line.Start)
		side := axial(patch[0]).Cmp(level)
		for _, point := range patch {
			if !clearsLevel(axial(point), level, side) {
				return false
			}
		}
	}
	return true
}

// junctionPatchApart is a conservative disjoint-box test. For a circular
// wall the entire supporting circle is enough to bound its meridian arc.
func junctionPatchApart(segs []sectionrecord.CurveSegment, prev, next int, patch [3]sectionrecord.Point2, margin float64) bool {
	loU := math.Nextafter(min(patch[0].U, patch[1].U, patch[2].U)-margin, math.Inf(-1))
	hiU := math.Nextafter(max(patch[0].U, patch[1].U, patch[2].U)+margin, math.Inf(1))
	loV := math.Nextafter(min(patch[0].V, patch[1].V, patch[2].V)-margin, math.Inf(-1))
	hiV := math.Nextafter(max(patch[0].V, patch[1].V, patch[2].V)+margin, math.Inf(1))
	for i, seg := range segs {
		if i == prev || i == next {
			continue
		}
		var left, right, low, high float64
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			if min(s.TStart, s.TEnd) < 0 || max(s.TStart, s.TEnd) > 1 {
				return false
			}
			left, right = min(s.Start.U, s.End.U), max(s.Start.U, s.End.U)
			low, high = min(s.Start.V, s.End.V), max(s.Start.V, s.End.V)
		case sectionrecord.ArcSeg:
			r2 := proofarith.RatSquaredDistance3(s.Center.U, s.Center.V, 0, s.Start.U, s.Start.V, 0)
			if r2 == nil {
				return false
			}
			r := proofbound.RatSqrtUp(r2)
			left = math.Nextafter(s.Center.U-r, math.Inf(-1))
			right = math.Nextafter(s.Center.U+r, math.Inf(1))
			low = math.Nextafter(s.Center.V-r, math.Inf(-1))
			high = math.Nextafter(s.Center.V+r, math.Inf(1))
		default:
			return false
		}
		if !(hiU < left || right < loU || hiV < low || high < loV) {
			return false
		}
	}
	return true
}
