package facedeparture

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// GapReader is GapOf for a decad.Face, installed by the root package at load time.
var GapReader func(face any, written surfacegeom.Surface) (float64, bool)

// Gap is GapOf for face, a decad.Face. It proves nothing before the root package has installed GapReader.
func Gap(face any, written surfacegeom.Surface) (float64, bool) {
	if GapReader == nil {
		return 0, false
	}
	return GapReader(face, written)
}

// GapOf bounds, in millimetres, how far the true patch of f, its edges and its vertices lie from what a file states that
// writes f on the surface written, with the curves and vertices f holds: TagGapOf for the patch and, for the
// edge that is worst, how far its true curve and vertices lie off the held ones and those off written. ok is
// false where one of them has no proof (agent-docs/step-export-design.md "Geometry contract").
//
// A planar patch needs no surface of its own: it lies in the hull of its boundary, so it leaves written by no more than
// that does.
func GapOf(f *topo.Face, written surfacegeom.Surface) (float64, bool) {
	if f.DenotationMayDiffer && f.ChordAllow == 0 || f.ChordAllow < 0 {
		return 0, false
	}
	boundary, proven, ok := boundaryGap(f, written)
	// An edge whose builder states no bound for its curve has no proof here.
	if !ok || !proven {
		return 0, false
	}
	bulge := float64(f.ChordAllow)
	if _, plane := written.(surfacegeom.Plane); plane {
		return proofbound.AbsSumUpper(boundary, bulge, f.AxialDelta, f.ExtentDelta), true
	}
	patch, ok := TagGapOf(f)
	if !ok {
		return 0, false
	}
	placed := 0.0
	if written != f.Surface {
		// A cone wall is written from one of its rims (export): that shifts it by how far the rim lies off the tag.
		if placed, _, ok = boundaryGap(f, f.Surface); !ok {
			return 0, false
		}
	}
	return proofbound.AbsSumUpper(patch, boundary, placed, bulge), true
}

// boundaryGap bounds how far the true edges and vertices of f lie off s. proven is false where an edge's builder states no
// bound for its curve.
func boundaryGap(f *topo.Face, s surfacegeom.Surface) (gap float64, proven, ok bool) {
	proven = true
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			held, ok := curveGap(ce.Edge, s)
			if !ok {
				return 0, false, false
			}
			stated, bounded := statedGap(ce.Edge)
			proven = proven && bounded
			gap = max(gap, proofbound.AbsSumUpper(held, stated))
		}
	}
	return gap, proven, !math.IsNaN(gap)
}

// statedGap is how far e's builder states its true curve and vertices from the held ones, and whether it states the curve.
func statedGap(e *topo.Edge) (float64, bool) {
	gap := 0.0
	for _, v := range [...]*topo.Vertex{e.Start, e.End} {
		bound, ok := millimetres(v.Bound)
		if !ok {
			return math.Inf(1), false
		}
		gap = max(gap, bound)
	}
	if e.CurveBounded {
		gap = max(gap, e.CurveBound)
	}
	_, line := e.Curve.(surfacegeom.Line3)
	return gap, e.CurveBounded || line && !e.LengthUnbounded
}

// TagGapOf bounds, in millimetres, how far the true patch of f, a curved face, lies from its tag, over the patch. A face
// that a mesh Boolean kept lies on its operand face's surface, the record's where it carries one, and its normal bounds
// speak of the held triangles past TagDeparture (agent-docs/faceted-source-retention-design.md §2, §3.3), so none of them
// is a departure here. It asks in this order:
//   - f's revolve record, exactly equal to the tag or compared with it (recordGapOf);
//   - the boundary, for a cylinder or cone bounded all round: every generator of the true patch ends on it twice, so it
//     leaves the tag by at most twice what its ends do, the second time for the sag between their azimuths;
//   - nothing stated at all, which says the tag is the face's own geometry up to the rounding of its placement. That
//     placed the vertices too, so the worst of their bounds twice over, and one more rounding, cover it.
//
// ok is false where none of them applies.
func TagGapOf(f *topo.Face) (float64, bool) {
	turned := f.NormalBound != 0 || f.HeldNormalBound != 0
	carried, ok := carriedGap(f)
	if !ok {
		return 0, false
	}
	shift := proofbound.AbsSumUpper(f.AxialDelta, f.ExtentDelta, carried)
	if f.RetainedTag {
		turned = f.Denoted == nil && f.TagDeparture != 0
	}
	if f.Denoted != nil && !turned {
		if TagIsRecord(f) {
			return shift, true
		}
		if gap, ok := recordGapOf(f); ok {
			return proofbound.AbsSumUpper(gap, shift), true
		}
	}
	boundary, proven, ok := boundaryGap(f, f.Surface)
	if ok && proven && boundedAllRound(f) {
		return proofbound.ProductUpper(2, boundary), true
	}
	if turned || f.Denoted != nil || shift != 0 && !f.RetainedTag {
		return 0, false
	}
	m, ok := meridianOf(f.Surface)
	if !ok {
		return 0, false
	}
	worst := 0.0
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			for _, v := range [...]*topo.Vertex{ce.Edge.Start, ce.Edge.End} {
				if v == nil {
					return 0, false
				}
				bound, ok := millimetres(v.Bound)
				if !ok {
					return 0, false
				}
				worst = max(worst, bound)
			}
		}
	}
	return proofbound.AbsSumUpper(worst, worst, shift, 0x1p-50*(m.origin.Len()+m.reach)), true
}

// carriedGap bounds how far the surface that a mesh Boolean states for f's true patch beside its tag lies from the tag:
// a fillet's carrier, or a cylinder of another radius on the same axis. ok is false for a statement it cannot compare.
func carriedGap(f *topo.Face) (float64, bool) {
	gap := 0.0
	if c := f.FilletCarrier; c != nil {
		if c.Surface != f.Surface || !(c.Distance >= 0) {
			return 0, false
		}
		gap = c.Distance
	}
	if c, stated := f.TrueCylinder().Of(f.Surface); stated {
		tag := f.TrueCylinder().Tag
		held, okHeld := millimetres(tag.Radius)
		radius, okRadius := millimetres(c.Radius)
		if !okHeld || !okRadius || c.Origin != tag.Origin || c.Axis != tag.Axis {
			return 0, false
		}
		gap = proofbound.AbsSumUpper(gap, math.Nextafter(math.Abs(held-radius), math.Inf(1)))
	}
	return gap, true
}

// boundedAllRound reports whether f is a cylinder or cone patch whose generators all end on its boundary, which one lone
// circle does not give: that patch ends in its tip.
func boundedAllRound(f *topo.Face) bool {
	switch f.Surface.(type) {
	case surfacegeom.Cylinder, surfacegeom.Cone:
	default:
		return false
	}
	return len(f.Loops) > 1 || len(f.Loops) == 1 && len(f.Loops[0].CoEdges) > 1
}

// ratUp is q as a float at or above it.
func ratUp(q *big.Rat) float64 { return proofbound.RatFloatUp(q) }
