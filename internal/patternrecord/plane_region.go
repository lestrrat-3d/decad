package patternrecord

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/sketch/geom"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

type FitSplineSeg = sectionrecord.FitSplineSeg

// PreparedRegion is a region beside what placing it reads from the region alone:
// its extent and the exact spans of its fit splines. Copies of one section share
// it, so each placement computes only what its own map changes. It is read-only
// after PrepareRegion, and the region must not change while it is in use.
type PreparedRegion struct {
	region Region
	ext    regionBounds
	// fits holds the exact spans of every fit spline, in segment order, the outer loop first.
	fits [][]geom.ExactFitSpan
}

// MovePlaneRegion re-records every segment of a region through the exact
// in-plane map pm, keeping each segment's kind, sense and range. It returns
// the moved region beside an upper bound on how far any point of the moved
// record sits from the exact image of the source curve it records: the larger
// endpoint charge for a line, the centre charge plus the radius' scale
// deviation for a circle, and for an arc three times its largest point charge
// plus twice the scale deviation of its radius. A fit spline is charged by
// the exact distance between its refit cubics and the image of its source
// cubics (fitMoveCharge).
//
// The map is a similarity (NewPlaneMap), so the image of a line is a line and
// the image of a circle or arc is a circle or arc. A segment kind with no such
// image is ErrUnsupported.
func MovePlaneRegion(budget *proofbound.WorkBudget, region Region, pm PlaneMap) (Region, float64, error) {
	prepared, err := PrepareRegion(region)
	if err != nil {
		return Region{}, 0, err
	}
	return prepared.Move(budget, pm)
}

// Move is MovePlaneRegion of the prepared region.
func (p PreparedRegion) Move(budget *proofbound.WorkBudget, pm PlaneMap) (Region, float64, error) {
	return p.move(budget.Step, pm)
}

// Segments counts the segments Move steps its budget for.
func (p PreparedRegion) Segments() uint64 {
	n := len(p.region.Outer.Segments)
	for _, hole := range p.region.Holes {
		n += len(hole.Segments)
	}
	return uint64(n)
}

// MovePaid is Move for a caller that has already charged Segments steps to its
// budget. It shares nothing it writes, so calls may run at once.
func (p PreparedRegion) MovePaid(pm PlaneMap) (Region, float64, error) {
	return p.move(func() error { return nil }, pm)
}

func (p PreparedRegion) move(step func() error, pm PlaneMap) (Region, float64, error) {
	region, ext, fits := p.region, p.ext, p.fits
	normal := pm.NormalCharge(ext.u, ext.v)
	if limit := OffPlaneLimit * ext.scale(pm); normal > limit {
		return Region{}, 0, fmt.Errorf(`%w: the placed section sits %g mm off the reference plane, past the %g mm a placement's rounding explains`,
			decaderr.ErrUnsupported, normal, limit)
	}
	ext.defect = proofbound.ProductUpper(pm.Defect, ext.u+ext.v)
	mv := pm.Motion()
	delta := 0.0
	moveLoop := func(loop LoopRecord) (LoopRecord, error) {
		out := make([]CurveSegment, len(loop.Segments))
		for i, seg := range loop.Segments {
			if err := step(); err != nil {
				return LoopRecord{}, err
			}
			var spans []geom.ExactFitSpan
			if _, ok := seg.(FitSplineSeg); ok {
				spans, fits = fits[0], fits[1:]
			}
			moved, charge, err := movePlaneSegment(seg, spans, pm, mv, ext.defect)
			if err != nil {
				return LoopRecord{}, err
			}
			out[i], delta = moved, max(delta, charge)
		}
		return LoopRecord{Segments: out}, nil
	}
	outer, err := moveLoop(region.Outer)
	if err != nil {
		return Region{}, 0, err
	}
	out := Region{Outer: outer}
	for _, hole := range region.Holes {
		moved, err := moveLoop(hole)
		if err != nil {
			return Region{}, 0, err
		}
		out.Holes = append(out.Holes, moved)
	}
	return out, proofbound.AbsSumUpper(delta, normal), nil
}

// NormalCharge is Move's off-plane term over the region's extent
// widened by margin mm on each in-plane axis: an upper bound on how far any
// point within margin of the region, placed by pm, sits off the reference plane
// along its normal (agent-docs/prism-boolean-design.md Part P §2).
func (p PreparedRegion) NormalCharge(pm PlaneMap, margin float64) float64 {
	return pm.NormalCharge(proofbound.AbsSumUpper(p.ext.u, margin), proofbound.AbsSumUpper(p.ext.v, margin))
}

// movePlaneSegment moves one segment. spans are the exact spans of seg when it is
// a fit spline, and are unused otherwise.
func movePlaneSegment(seg CurveSegment, spans []geom.ExactFitSpan, pm PlaneMap, mv PointMotion, defect float64) (CurveSegment, float64, error) {
	pts := func(in ...Point2) ([]Point2, float64, error) {
		moved := make([]Point2, len(in))
		worst := 0.0
		for k, p := range in {
			m, e, err := mv(p)
			if err != nil {
				return nil, 0, err
			}
			moved[k], worst = m, math.Max(worst, e)
		}
		return moved, worst, nil
	}
	switch s := seg.(type) {
	case LineSeg:
		p, e, err := pts(s.Start, s.End)
		if err != nil {
			return nil, 0, err
		}
		s.Start, s.End = p[0], p[1]
		return s, e, nil
	case ArcSeg:
		radius := math.Max(dist2(s.Center, s.Start), dist2(s.Center, s.End))
		p, e, err := pts(s.Center, s.Start, s.End)
		if err != nil {
			return nil, 0, err
		}
		s.Center, s.Start, s.End = p[0], p[1], p[2]
		scale := proofbound.ProductUpper(2, proofbound.ProductUpper(radius, pm.ScaleDeviation()))
		return s, proofbound.AbsSumUpper(proofbound.ProductUpper(3, e), proofbound.ProductUpper(4, defect), scale), nil
	case CircleSeg:
		r, err := s.Radius.In(units.Millimeter)
		if err != nil {
			return nil, 0, err
		}
		p, e, err := pts(s.Center)
		if err != nil {
			return nil, 0, err
		}
		s.Center = p[0]
		return s, proofbound.AbsSumUpper(e, proofbound.ProductUpper(r, pm.ScaleDeviation()), proofbound.ProductUpper(2, defect)), nil
	case FitSplineSeg:
		moved := make([]Point2, len(s.Fit))
		for k, p := range s.Fit {
			m, _, err := mv(p)
			if err != nil {
				return nil, 0, err
			}
			moved[k] = m
		}
		charge, err := fitMoveCharge(spans, moved, pm)
		if err != nil {
			return nil, 0, err
		}
		s.Fit = moved
		return s, charge, nil
	default:
		return nil, 0, fmt.Errorf(`%w: a %T segment has no exact plane motion`, decaderr.ErrUnsupported, seg)
	}
}

// dist2 is a float upper-leaning distance between two held points, used only
// to size a charge term that the caller multiplies by a tiny scale deviation.
func dist2(a, b Point2) float64 {
	return math.Nextafter(math.Hypot(a.U-b.U, a.V-b.V), math.Inf(1))
}

// fitMoveCharge bounds the distance between the refit spline through moved and
// the image under pm of the spline whose exact spans are ss, in both directions. Both are
// piecewise cubics with exact rational coefficients (geom.FitInterpolant's
// ExactSpans), matched span for span at equal local parameter u. Every moved
// point sits within the motion's rounding of the image of its source point, so
// the two share a span count. The difference of a matched pair is a cubic in u
// whose Bernstein coefficients enclose it, so
// max over u of its length is at most the root of the sum of the largest
// squared coordinate coefficients. That bound is the Hausdorff distance's upper
// bound for the pairing: it is an enclosure the caller adds to the record's
// displacement, and it admits nothing.
func fitMoveCharge(ss []geom.ExactFitSpan, moved []Point2, pm PlaneMap) (float64, error) {
	qs, err := fitExactSpans(moved)
	if err != nil {
		return 0, fmt.Errorf(`the moved section: %w`, err)
	}
	if len(ss) == 0 || len(ss) != len(qs) {
		return 0, fmt.Errorf(`%w: the moved fit spline does not keep the source's %d spans`, decaderr.ErrUnsupported, len(ss))
	}
	worst := new(big.Rat)
	for j := range ss {
		var dx, dy [4]*big.Rat
		for k := range dx {
			ix := proofbound.RatAdd(proofbound.RatMul(pm.A[0][0], ss[j].X[k]), proofbound.RatMul(pm.A[0][1], ss[j].Y[k]))
			iy := proofbound.RatAdd(proofbound.RatMul(pm.A[1][0], ss[j].X[k]), proofbound.RatMul(pm.A[1][1], ss[j].Y[k]))
			if k == 0 {
				ix, iy = proofbound.RatAdd(ix, pm.T[0]), proofbound.RatAdd(iy, pm.T[1])
			}
			dx[k] = new(big.Rat).Sub(qs[j].X[k], ix)
			dy[k] = new(big.Rat).Sub(qs[j].Y[k], iy)
		}
		mx, my := bernsteinMax(dx), bernsteinMax(dy)
		sq := proofbound.RatAdd(proofbound.RatMul(mx, mx), proofbound.RatMul(my, my))
		if sq.Cmp(worst) > 0 {
			worst = sq
		}
	}
	return proofbound.RatSqrtUp(worst), nil
}

// fitExactSpans returns the exact cubic spans of the fit spline through fit.
func fitExactSpans(fit []Point2) ([]geom.ExactFitSpan, error) {
	held := make([][2]float64, len(fit))
	for i, p := range fit {
		held[i] = [2]float64{p.U, p.V}
	}
	fi, err := geom.NewFitInterpolant(held)
	if err != nil {
		return nil, fmt.Errorf(`%w: the fit spline has no interpolant: %s`, decaderr.ErrUnsupported, err)
	}
	spans, err := fi.ExactSpans()
	if err != nil {
		return nil, fmt.Errorf(`%w: %s`, decaderr.ErrUnsupported, err)
	}
	return spans, nil
}

// bernsteinMax is the largest absolute Bernstein coefficient of the cubic
// c0 + c1 u + c2 u² + c3 u³ on [0, 1], an upper bound of |cubic| there.
func bernsteinMax(c [4]*big.Rat) *big.Rat {
	third := big.NewRat(1, 3)
	b0 := c[0]
	b1 := proofbound.RatAdd(c[0], proofbound.RatMul(c[1], third))
	b2 := proofbound.RatAdd(c[0], proofbound.RatMul(c[1], big.NewRat(2, 3)), proofbound.RatMul(c[2], third))
	b3 := proofbound.RatAdd(c[0], c[1], c[2], c[3])
	best := new(big.Rat)
	for _, b := range []*big.Rat{b0, b1, b2, b3} {
		if a := new(big.Rat).Abs(b); a.Cmp(best) > 0 {
			best = a
		}
	}
	return best
}

// OffPlaneLimit is how far, relative to the section's extent plus the map's
// translation plus one millimetre, the image of a section may sit off the
// reference plane before MovePlaneRegion refuses it. A placement matrix and a
// frame are exact to a few float steps (2⁻⁵³ each), which is below the limit by
// a wide margin, so a larger distance names a tilted or lifted placement. The
// limit only refuses: a distance it admits is charged in full.
const OffPlaneLimit = 0x1p-44

// regionBounds bounds a region: |u| ≤ u and |v| ≤ v over every point of every segment.
type regionBounds struct {
	u, v   float64
	defect float64
}

// scale is the magnitude the placement's rounding grows with: the region's
// extent, the map's translation and one millimetre.
func (e regionBounds) scale(pm PlaneMap) float64 {
	t0, _ := pm.T[0].Float64()
	t1, _ := pm.T[1].Float64()
	return 1 + e.u + e.v + math.Abs(t0) + math.Abs(t1)
}

// PrepareRegion reads the extent and exact fit spans of region. A segment kind
// with no exact plane motion is ErrUnsupported.
func PrepareRegion(region Region) (PreparedRegion, error) {
	var e regionBounds
	var fits [][]geom.ExactFitSpan
	grow := func(u, v float64) {
		e.u, e.v = math.Max(e.u, math.Abs(u)), math.Max(e.v, math.Abs(v))
	}
	for _, loop := range append([]LoopRecord{region.Outer}, region.Holes...) {
		for _, seg := range loop.Segments {
			switch s := seg.(type) {
			case LineSeg:
				grow(s.Start.U, s.Start.V)
				grow(s.End.U, s.End.V)
			case ArcSeg:
				r := math.Max(dist2(s.Center, s.Start), dist2(s.Center, s.End))
				grow(math.Abs(s.Center.U)+r, math.Abs(s.Center.V)+r)
			case CircleSeg:
				r, err := s.Radius.In(units.Millimeter)
				if err != nil {
					return PreparedRegion{}, err
				}
				grow(math.Abs(s.Center.U)+r, math.Abs(s.Center.V)+r)
			case FitSplineSeg:
				spans, err := fitExactSpans(s.Fit)
				if err != nil {
					return PreparedRegion{}, err
				}
				fits = append(fits, spans)
				for _, span := range spans {
					grow(proofbound.RatFloatUp(bernsteinMax(span.X)), proofbound.RatFloatUp(bernsteinMax(span.Y)))
				}
			default:
				return PreparedRegion{}, fmt.Errorf(`%w: a %T segment has no exact plane motion`, decaderr.ErrUnsupported, seg)
			}
		}
	}
	return PreparedRegion{region: region, ext: e, fits: fits}, nil
}

// PlacementScale is the magnitude a placement's rounding grows with for the
// region under pm (see OffPlaneLimit).
func (p PreparedRegion) PlacementScale(pm PlaneMap) float64 { return p.ext.scale(pm) }
