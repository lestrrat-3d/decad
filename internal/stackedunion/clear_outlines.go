package stackedunion

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// outlineClearance is the gap, relative to the largest coordinate or radius of
// the pair, under which two boundary segments are not read as clear.
const outlineClearance = 1e-6

// outline is one boundary segment as outlinesClear reads it: a straight segment
// from a to b, or the whole circle of radius r about a.
type outline struct {
	a, b   [2]float64
	r      float64
	circle bool
}

// outlinesClear reports whether every boundary segment of va stays clear of
// every one of vb in the plane, and their outer loops reach a common box: a tube
// standing on a face, its rims inside the face's outline. Operands of more than
// gatedArrangementSegments segments together are not read, and the error is the
// context's. It is the second way
// into a holed union, beside a shared carrier (holedCandidate). Like that one it
// computes in decad to choose the route alone: the scenes decide what the build
// states, and prepareHoled drops a pair taken this way where one of them reads a
// shared span. An arc counts as its whole circle, so a pair it passes is clear.
func outlinesClear(budget *proofbound.WorkBudget, va, vb Operand) (bool, error) {
	a, boxA, ok := outlinesOf(va)
	if !ok {
		return false, nil
	}
	b, boxB, ok := outlinesOf(vb)
	if !ok || len(a)+len(b) > gatedArrangementSegments {
		return false, nil
	}
	scale := 1.0
	for axis := range 2 {
		if !(boxA[0][axis] <= boxB[1][axis] && boxB[0][axis] <= boxA[1][axis]) {
			return false, nil
		}
		for _, v := range []float64{boxA[0][axis], boxA[1][axis], boxB[0][axis], boxB[1][axis]} {
			scale = math.Max(scale, math.Abs(v))
		}
	}
	gap := outlineClearance * scale
	for _, p := range a {
		if err := budget.Err(); err != nil {
			return false, err
		}
		for _, q := range b {
			if boxesApart(p, q, gap) {
				continue
			}
			if !clearOf(p, q, gap) {
				return false, nil
			}
		}
	}
	return true, nil
}

// boxesApart reports whether the boxes of p and q stay more than gap apart.
func boxesApart(p, q outline, gap float64) bool {
	for axis := range 2 {
		pLo, pHi := p.span(axis)
		qLo, qHi := q.span(axis)
		if pLo > qHi+gap || qLo > pHi+gap {
			return true
		}
	}
	return false
}

// span is the interval s covers on axis.
func (s outline) span(axis int) (float64, float64) {
	if s.circle {
		return s.a[axis] - s.r, s.a[axis] + s.r
	}
	return math.Min(s.a[axis], s.b[axis]), math.Max(s.a[axis], s.b[axis])
}

// outlinesOf lists the boundary segments of every region of op and the box they
// lie in, low corner then high. It reports false for a segment that is neither
// straight nor circular.
func outlinesOf(op Operand) ([]outline, [2][2]float64, bool) {
	var out []outline
	inf := math.Inf(1)
	around := [2][2]float64{{inf, inf}, {-inf, -inf}}
	include := func(p [2]float64, r float64) {
		for axis := range 2 {
			around[0][axis] = math.Min(around[0][axis], p[axis]-r)
			around[1][axis] = math.Max(around[1][axis], p[axis]+r)
		}
	}
	for _, slab := range op.Slabs {
		for _, region := range slab.Regions {
			for _, loop := range append([]sectionrecord.LoopRecord{region.Outer}, region.Holes...) {
				for _, seg := range loop.Segments {
					if line, ok := seg.(sectionrecord.LineSeg); ok {
						s := outline{a: [2]float64{line.Start.U, line.Start.V}, b: [2]float64{line.End.U, line.End.V}}
						include(s.a, 0)
						include(s.b, 0)
						out = append(out, s)
						continue
					}
					w, err := boundarywalk.WalkOf(seg, nil)
					if err != nil || !w.IsCircular() {
						return nil, around, false
					}
					s := outline{a: [2]float64{w.CU, w.CV}, r: w.Radius, circle: true}
					include(s.a, s.r)
					out = append(out, s)
				}
			}
		}
	}
	return out, around, len(out) != 0
}

// clearOf reports whether p and q stay more than gap apart.
func clearOf(p, q outline, gap float64) bool {
	switch {
	case p.circle && q.circle:
		d := math.Hypot(p.a[0]-q.a[0], p.a[1]-q.a[1])
		return d > p.r+q.r+gap || d < math.Abs(p.r-q.r)-gap
	case q.circle:
		p, q = q, p
		fallthrough
	case p.circle:
		far := math.Max(math.Hypot(q.a[0]-p.a[0], q.a[1]-p.a[1]), math.Hypot(q.b[0]-p.a[0], q.b[1]-p.a[1]))
		return segmentDistance(p.a, q.a, q.b) > p.r+gap || far < p.r-gap
	}
	side := func(a, b, c [2]float64) float64 {
		return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
	}
	if side(p.a, p.b, q.a)*side(p.a, p.b, q.b) < 0 && side(q.a, q.b, p.a)*side(q.a, q.b, p.b) < 0 {
		return false
	}
	return segmentDistance(p.a, q.a, q.b) > gap && segmentDistance(p.b, q.a, q.b) > gap &&
		segmentDistance(q.a, p.a, p.b) > gap && segmentDistance(q.b, p.a, p.b) > gap
}

// segmentDistance is the distance from p to the segment from a to b.
func segmentDistance(p, a, b [2]float64) float64 {
	du, dv := b[0]-a[0], b[1]-a[1]
	length := du*du + dv*dv
	t := 0.0
	if length > 0 {
		t = math.Max(0, math.Min(1, ((p[0]-a[0])*du+(p[1]-a[1])*dv)/length))
	}
	return math.Hypot(p[0]-a[0]-t*du, p[1]-a[1]-t*dv)
}
