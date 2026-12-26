package survey2d

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// A disk of at most 4*Tol radius cannot be told from the rounding of a
// degenerate solve, so Validate never measures one: it drops the disk beside a
// corner and leaves the survey undecided elsewhere. Two rules here keep that
// apart from real walls. crowded finds an edge's end that nearly touches another
// edge, whether or not a disk shows it. noTriple drops the disks three items
// cannot have, so that rounding alone leaves no survey undecided.

// crowdReach is, in units of Tol, how near to an edge the end of another counts
// as nearly touching it. A dropped disk is at most 8*Tol wide.
const crowdReach = 16

// crowded reports an edge's end within crowdReach*Tol of an edge that does not
// end there, or where more than two edges end. Two edges less than a tiny disk
// apart are nearest at an end of one of them, or face each other at a critical
// disk of their pair, away from every corner. An arc that turns back to its own
// end, or is itself that small, counts too.
//
// The caps of a partial turn are no edges of the section. Where a disk that both
// touch spans, the thinnest one lies at the section's lowest point, so that point
// too must be proven to leave the caps farther apart.
func (k *WallKernel) crowded(budget *proofbound.WorkBudget) (bool, error) {
	reach, same := crowdReach*k.Tol, 0x1p-48*k.Scale
	if k.WedgeSpans {
		room := proofbound.BoundedMul(proofbound.ExactScalar(k.lowest(same)), k.WedgeS)
		if proofbound.AdmitAbove(room, reach) != proofbound.SurvAdmit {
			return true, nil
		}
	}
	for i, e := range k.Elems {
		if e.Kind == SurveyArc && e.Rr <= 4*reach {
			return true, nil
		}
		if e.Closed {
			continue
		}
		lo, hi := e.ArcRange()
		if e.Kind == SurveyArc && (hi-lo)*e.Rr >= 2*math.Pi*e.Rr-2*reach {
			return true, nil
		}
		for _, p := range e.ends() {
			here := 1
			for j, o := range k.Elems {
				if err := WallBudgetStep(budget); err != nil {
					return false, err
				}
				if i == j {
					continue
				}
				if d, _, _ := o.Nearest(p[0], p[1], 0); d > reach {
					continue
				}
				if o.Closed {
					return true, nil
				}
				ends := o.ends()
				slack := same + e.RrBound + o.RrBound
				if math.Hypot(ends[0][0]-p[0], ends[0][1]-p[1]) > slack && math.Hypot(ends[1][0]-p[0], ends[1][1]-p[1]) > slack {
					return true, nil
				}
				if here++; here > 2 {
					return true, nil
				}
			}
		}
	}
	return false, nil
}

// lowest is a lower bound of the section's height above the axis. slack covers
// the rounding of an arc's computed points.
func (k *WallKernel) lowest(slack float64) float64 {
	low := math.Inf(1)
	for _, e := range k.Elems {
		if e.Kind == SurveyLine {
			low = min(low, e.Ay, e.By)
			continue
		}
		off := slack + e.RrBound
		if e.ArcContains(-math.Pi / 2) {
			low = min(low, e.Qy-e.Rr-off)
		}
		if !e.Closed {
			ends := e.ends()
			low = min(low, ends[0][1]-off, ends[1][1]-off)
		}
	}
	return low
}

// ends is the element's two end points. An arc's are computed.
func (e SurveyElem) ends() [2][2]float64 {
	if e.Kind == SurveyLine {
		return [2][2]float64{{e.Ax, e.Ay}, {e.Bx, e.By}}
	}
	at := func(th float64) [2]float64 { return [2]float64{e.Qx + e.Rr*math.Cos(th), e.Qy + e.Rr*math.Sin(th)} }
	return [2][2]float64{at(e.Th0), at(e.Th1)}
}

// tripleItem is an item of TripleEquations as a straight piece from a to b, which
// for a corner are the same point. plain is false for an arc and for the wedge.
type tripleItem struct {
	a, b          [2]float64
	corner, plain bool
}

func (k *WallKernel) tripleItems(n int) []tripleItem {
	items := make([]tripleItem, n)
	for i, e := range k.Elems {
		if e.Kind == SurveyLine {
			items[i] = tripleItem{a: [2]float64{e.Ax, e.Ay}, b: [2]float64{e.Bx, e.By}, plain: true}
		}
	}
	for i, v := range k.Verts {
		items[len(k.Elems)+i] = tripleItem{a: v, b: v, corner: true, plain: true}
	}
	return items
}

// noTriple reports a tiny disk that the three items cannot have. It answers only
// for straight edges and corners.
//
// Two straight edges in different directions and the corner where both end touch
// no common disk: a disk through a point of a line touches that line only there,
// and it has one tangent there. The solve is a double root at radius zero, whose
// rounding puts the disk clear of the corner.
//
// Any two things that a disk touches are at most its diameter apart. Edges whose
// lines meet in one point while the edges lie elsewhere fail that.
func (k *WallKernel) noTriple(items [3]tripleItem, r, rBound float64) bool {
	for _, it := range items {
		if !it.plain {
			return false
		}
	}
	for i, v := range items {
		e, f := items[(i+1)%3], items[(i+2)%3]
		if v.corner && !e.corner && !f.corner && (v.a == e.a || v.a == e.b) && (v.a == f.a || v.a == f.b) && crossing(e, f) {
			return true
		}
	}
	most := 2*math.Max(r+rBound, 0) + k.Tol
	for i := range items {
		if pieceDistance(items[i], items[(i+1)%3]) > most {
			return true
		}
	}
	return false
}

// crossing reports that the directions of two pieces are proven to differ.
func crossing(e, f tripleItem) bool {
	diff := func(b, a float64) proofbound.BoundedScalar {
		return proofbound.BoundedSub(proofbound.ExactScalar(b), proofbound.ExactScalar(a))
	}
	ex, ey, fx, fy := diff(e.b[0], e.a[0]), diff(e.b[1], e.a[1]), diff(f.b[0], f.a[0]), diff(f.b[1], f.a[1])
	return proofbound.AdmitMagnitudeAbove(proofbound.BoundedSub(proofbound.BoundedMul(ex, fy), proofbound.BoundedMul(ey, fx)), 0) == proofbound.SurvAdmit
}

// pieceDistance is the distance of two straight pieces. Its rounding is some
// units of 2^-52 of the section's size, far below the Tol its caller adds.
func pieceDistance(e, f tripleItem) float64 {
	side := func(p tripleItem, q [2]float64) float64 {
		return (p.b[0]-p.a[0])*(q[1]-p.a[1]) - (p.b[1]-p.a[1])*(q[0]-p.a[0])
	}
	if !e.corner && !f.corner && side(e, f.a)*side(e, f.b) < 0 && side(f, e.a)*side(f, e.b) < 0 {
		return 0
	}
	to := func(p tripleItem, q [2]float64) float64 {
		dx, dy := p.b[0]-p.a[0], p.b[1]-p.a[1]
		u := 0.0
		if l := dx*dx + dy*dy; l > 0 {
			u = math.Max(0, math.Min(1, ((q[0]-p.a[0])*dx+(q[1]-p.a[1])*dy)/l))
		}
		return math.Hypot(p.a[0]+u*dx-q[0], p.a[1]+u*dy-q[1])
	}
	return min(to(e, f.a), to(e, f.b), to(f, e.a), to(f, e.b))
}
