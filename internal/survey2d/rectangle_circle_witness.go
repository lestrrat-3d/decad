package survey2d

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// RectangleCircleWitness proves that a disk larger than the requested wall
// fits a rectangular section, its corners sharp or rounded by quarter arcs,
// with circular holes. It tries nine exact-rational grid centers. A failed
// search leaves the complete inradius survey to decide.
// radiusInMM converts the recorded radius and its conversion displacement.
func RectangleCircleWitness(budget *proofbound.WorkBudget, holesRecord []sectionrecord.LoopRecord,
	loops [][]SideWalk, thickness, thicknessDelta, tol float64,
	radiusInMM func(units.Value) (float64, float64, error)) (bool, error) {
	if len(loops) == 0 {
		return false, nil
	}
	rect, ok := roundedRectangle(loops[0])
	if !ok {
		return false, nil
	}
	type circle struct{ x, y, radius *big.Rat }
	holes := make([]circle, 0, len(loops)-1)
	for i, loop := range loops[1:] {
		if len(loop) != 1 || i >= len(holesRecord) || len(holesRecord[i].Segments) != 1 {
			return false, nil
		}
		segment, ok := holesRecord[i].Segments[0].(sectionrecord.CircleSeg)
		if !ok || segment.CCW {
			return false, nil
		}
		w := loop[0].SegmentWalk
		if w.Kind != WalkCircular || !w.Closed || w.RadiusBound != 0 ||
			proofbound.IsNonFinite(w.CU) || proofbound.IsNonFinite(w.CV) || proofbound.IsNonFinite(w.Radius) || w.Radius <= 0 {
			return false, nil
		}
		radius, radiusDelta, err := radiusInMM(segment.Radius)
		if err != nil {
			return false, err
		}
		if radius != w.Radius || proofbound.IsNonFinite(radiusDelta) {
			return false, nil
		}
		radiusUpper := new(big.Rat).Add(proofarith.FloatRat(radius), proofarith.FloatRat(radiusDelta))
		holes = append(holes, circle{proofarith.FloatRat(w.CU), proofarith.FloatRat(w.CV), radiusUpper})
	}
	xlo, xhi := proofarith.FloatRat(rect.minU), proofarith.FloatRat(rect.maxU)
	ylo, yhi := proofarith.FloatRat(rect.minV), proofarith.FloatRat(rect.maxV)
	width := new(big.Rat).Sub(xhi, xlo)
	height := new(big.Rat).Sub(yhi, ylo)
	upper := new(big.Rat).Set(width)
	if height.Cmp(upper) < 0 {
		upper.Set(height)
	}
	upper.Quo(upper, big.NewRat(2, 1))
	if upper.Cmp(big.NewRat(1, 1)) < 0 {
		upper.SetInt64(1)
	}
	// Inradius is at most half the rectangle's narrower side. This threshold
	// therefore includes the full tolerance margin even though the true
	// inradius has not been computed.
	need := new(big.Rat).Add(proofarith.FloatRat(thickness), proofarith.FloatRat(thicknessDelta))
	need.Add(need, new(big.Rat).Mul(proofarith.FloatRat(tol), upper))
	quarters := [...]*big.Rat{big.NewRat(1, 4), big.NewRat(1, 2), big.NewRat(3, 4)}
	for _, u := range quarters {
		x := new(big.Rat).Add(xlo, new(big.Rat).Mul(width, u))
		for _, v := range quarters {
			if err := WallBudgetStep(budget); err != nil {
				return false, err
			}
			y := new(big.Rat).Add(ylo, new(big.Rat).Mul(height, v))
			fits := true
			for _, edge := range []*big.Rat{
				new(big.Rat).Sub(x, xlo), new(big.Rat).Sub(xhi, x),
				new(big.Rat).Sub(y, ylo), new(big.Rat).Sub(yhi, y),
			} {
				if edge.Cmp(need) <= 0 {
					fits = false
					break
				}
			}
			if !fits {
				continue
			}
			for _, corner := range rect.corners {
				if err := WallBudgetStep(budget); err != nil {
					return false, err
				}
				if !corner.clearOf(x, y, need) {
					fits = false
					break
				}
			}
			if !fits {
				continue
			}
			for _, hole := range holes {
				if err := WallBudgetStep(budget); err != nil {
					return false, err
				}
				dx, dy := new(big.Rat).Sub(x, hole.x), new(big.Rat).Sub(y, hole.y)
				distance2 := new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy))
				separation := new(big.Rat).Add(hole.radius, need)
				if distance2.Cmp(new(big.Rat).Mul(separation, separation)) <= 0 {
					fits = false
					break
				}
			}
			if fits {
				return true, WallBudgetErr(budget)
			}
		}
	}
	return false, WallBudgetErr(budget)
}

// roundedRect is the bounding box of an outer loop that roundedRectangle
// accepted, with the box of each of its corner arcs.
type roundedRect struct {
	minU, minV, maxU, maxV float64
	corners                []cornerBox
}

// cornerBox is the closed box a corner arc lies in: the arc's center and its
// two ends span it, and everything the arc cuts off the rectangle is inside.
type cornerBox struct{ minU, minV, maxU, maxV float64 }

// clearOf reports that the disk of radius need about (x, y) misses the box.
func (b cornerBox) clearOf(x, y, need *big.Rat) bool {
	gap := func(at *big.Rat, lo, hi float64) *big.Rat {
		if d := new(big.Rat).Sub(proofarith.FloatRat(lo), at); d.Sign() > 0 {
			return d
		}
		if d := new(big.Rat).Sub(at, proofarith.FloatRat(hi)); d.Sign() > 0 {
			return d
		}
		return new(big.Rat)
	}
	du, dv := gap(x, b.minU, b.maxU), gap(y, b.minV, b.maxV)
	distance2 := new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv))
	return distance2.Cmp(new(big.Rat).Mul(need, need)) > 0
}

// roundedRectangle accepts an outer loop made of lines along the four sides of
// its bounding box and quarter arcs, each joining two adjacent sides and
// reaching less than half of either. A disk inside the box that misses every
// arc's box is then inside the loop.
func roundedRectangle(outer []SideWalk) (roundedRect, bool) {
	var r roundedRect
	if len(outer) < 4 || len(outer) > 8 {
		return r, false
	}
	r.minU, r.maxU = outer[0].StartU, outer[0].StartU
	r.minV, r.maxV = outer[0].StartV, outer[0].StartV
	for _, side := range outer {
		w := side.SegmentWalk
		if w.StartBound != (proofbound.WalkEndBound{}) || w.EndBound != (proofbound.WalkEndBound{}) {
			return r, false
		}
		r.minU, r.maxU = math.Min(r.minU, math.Min(w.StartU, w.EndU)), math.Max(r.maxU, math.Max(w.StartU, w.EndU))
		r.minV, r.maxV = math.Min(r.minV, math.Min(w.StartV, w.EndV)), math.Max(r.maxV, math.Max(w.StartV, w.EndV))
	}
	if !(r.minU < r.maxU && r.minV < r.maxV) ||
		proofbound.IsNonFinite(r.minU) || proofbound.IsNonFinite(r.maxU) ||
		proofbound.IsNonFinite(r.minV) || proofbound.IsNonFinite(r.maxV) {
		return r, false
	}
	onU := func(u float64) bool { return u == r.minU || u == r.maxU }
	onV := func(v float64) bool { return v == r.minV || v == r.maxV }
	var sides uint8
	for _, side := range outer {
		w := side.SegmentWalk
		switch w.Kind {
		case WalkLine:
			var bit uint8
			switch {
			case w.StartU == w.EndU && w.StartU == r.minU:
				bit = 1
			case w.StartU == w.EndU && w.StartU == r.maxU:
				bit = 2
			case w.StartV == w.EndV && w.StartV == r.minV:
				bit = 4
			case w.StartV == w.EndV && w.StartV == r.maxV:
				bit = 8
			default:
				return r, false
			}
			if sides&bit != 0 {
				return r, false
			}
			sides |= bit
		case WalkCircular:
			// atU is the end on a vertical side, atV the end on a horizontal one.
			atU, atV := [2]float64{w.StartU, w.StartV}, [2]float64{w.EndU, w.EndV}
			if atU[1] != w.CV {
				atU, atV = atV, atU
			}
			if w.Closed || atU[1] != w.CV || atV[0] != w.CU || !onU(atU[0]) || !onV(atV[1]) ||
				!(math.Abs(w.Th1-w.Th0) < math.Pi) ||
				!(2*math.Abs(atU[0]-w.CU) < r.maxU-r.minU) || !(2*math.Abs(atV[1]-w.CV) < r.maxV-r.minV) {
				return r, false
			}
			r.corners = append(r.corners, cornerBox{
				math.Min(w.CU, atU[0]), math.Min(w.CV, atV[1]),
				math.Max(w.CU, atU[0]), math.Max(w.CV, atV[1]),
			})
		default:
			return r, false
		}
	}
	return r, sides == 15
}
