package sectionclip

import (
	"cmp"
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectioncert"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

// ExtrudedSection sections a record of walls along world axes
// (extrudedRegions). hit is false where it does not answer.
func ExtrudedSection(ctx context.Context, bp breprecord.Payload, plane r3.Frame) (*sketch.Sketch, []*sketch.Profile, bool) {
	regions, delta, hit := extrudedRegions(ctx, bp, plane)
	if !hit {
		return nil, nil, false
	}
	var s *sketch.Sketch
	var profiles []*sketch.Profile
	var err error
	if delta == 0 {
		s, profiles, err = ReconstructExactSections(ctx, regions, plane)
	} else {
		s, profiles, err = sectioncert.ReconstructBoundedRegions(ctx, regions, plane, delta)
	}
	return s, profiles, err == nil
}

// extrudedRegions traces a cardinal section of an undisplaced record of lines and
// axis-ended quarter circles, whose curved walls all stand along signed world
// axes (section-design, Cardinal slices of rounded walls). The returned bound is
// the distance the section's ends lie from the denoted ones; it is zero where
// every crossing of a circle is representable.
func extrudedRegions(ctx context.Context, bp breprecord.Payload, plane r3.Frame) ([]profileRecord, float64, bool) {
	basis := bp.Xform.Basis()
	if !cardinalAxes(basis.EX, basis.EY, basis.EZ) || !cardinalAxes(plane.U(), plane.V(), plane.N()) ||
		bp.InsetRim || bp.CarrierCharge != 0 || bp.SectionPair != nil || bp.RoundedShell != nil ||
		len(bp.LoopBands) != 0 || len(bp.Junctions) != 0 || bp.BoxBevel != nil || bp.BossShell != nil ||
		bp.PocketShell != nil || bp.SidePocket != nil {
		return nil, 0, false
	}
	t := extrudedTrace{
		budget: proofbound.NewWorkBudget(ctx), plane: plane,
		next: make(map[planePoint]extrudedPiece),
	}
	for _, f := range bp.Faces {
		if t.budget.Step() != nil || f.Delta != 0 || f.Z0Delta != 0 || f.Z1Delta != 0 || f.WallLine != nil ||
			f.HasRimCuts() || !cardinalAxes(f.Frame.U(), f.Frame.V(), f.Frame.N()) || !t.face(f, bp.Xform) {
			return nil, 0, false
		}
	}
	return t.regions(ctx)
}

// extrudedPiece is one directed piece of the section, and points sampled along
// it for the nesting test alone.
type extrudedPiece struct {
	segment curveSegment
	end     planePoint
	samples []planePoint
}

type extrudedTrace struct {
	budget *proofbound.WorkBudget
	plane  r3.Frame
	next   map[planePoint]extrudedPiece
	starts []planePoint
	delta  float64
}

func (t *extrudedTrace) add(start planePoint, piece extrudedPiece) bool {
	if _, seen := t.next[start]; seen || start == piece.end {
		return false
	}
	t.next[start] = piece
	t.starts = append(t.starts, start)
	return true
}

// faceAxes states one face in plane coordinates: origin is the face's local
// (0,0,0), and columns the plane U, V and N images of local u, v and z. Every
// column is a signed unit vector, so each plane coordinate reads one local one.
type faceAxes struct {
	origin  [3]proof.Dyadic
	columns [3][3]float64
}

// axis returns the plane axis local coordinate i runs along, and its sense.
func (a faceAxes) axis(i int) (int, float64) {
	for j, v := range a.columns[i] {
		if v != 0 {
			return j, v
		}
	}
	return 0, 0
}

// at is the exact plane coordinate j of the local value c along local axis i.
func (a faceAxes) at(j int, sense, c float64) proof.Dyadic {
	return proof.DyAdd(a.origin[j], proof.DyOfFinite(sense*c))
}

// point places a local point of the face, and fails unless its two plane
// coordinates are representable.
func (a faceAxes) point(u, v, z float64) (planePoint, bool) {
	var out [2]float64
	for j := range 2 {
		q := a.origin[j]
		for i, c := range [3]float64{u, v, z} {
			q = proof.DyAdd(q, proof.DyOfFinite(a.columns[i][j]*c))
		}
		x, exact := q.Float64()
		if !exact {
			return planePoint{}, false
		}
		out[j] = x
	}
	return planePoint{U: out[0], V: out[1]}, true
}

// side is the sign of the local value c along local axis i past the plane.
func (a faceAxes) side(i int, c float64) int {
	j, sense := a.axis(i)
	if j != 2 {
		return 0
	}
	return a.at(j, sense, c).Sign()
}

func (t *extrudedTrace) axes(f breprecord.Face, tr r3.Transform) faceAxes {
	origin := proof.DvSub(proof.DvTransform(tr, proof.DyVec(f.Frame.Origin())), proof.DyVec(t.plane.Origin()))
	frame := [3]r3.Vec{t.plane.U(), t.plane.V(), t.plane.N()}
	var a faceAxes
	for j, axis := range frame {
		a.origin[j] = proof.DvDot(origin, proof.DyVec(axis))
		for i, local := range [3]r3.Vec{f.Frame.U(), f.Frame.V(), f.Frame.N()} {
			a.columns[i][j] = tr.ApplyDir(local).Dot(axis)
		}
	}
	return a
}

func (t *extrudedTrace) face(f breprecord.Face, tr r3.Transform) bool {
	a := t.axes(f, tr)
	across, _ := a.axis(2) // the plane axis the face's normal runs along
	if f.Region != nil {
		if across == 2 {
			return a.side(2, f.Z0) != 0 // a flat face in the plane has no section
		}
		sense := 1.0
		if !f.Outward {
			sense = -1
		}
		k := 0
		if j, _ := a.axis(1); j == 2 {
			k = 1
		}
		var hits []extrudedHit
		for _, loop := range append([]loopRecord{f.Region.Outer}, f.Region.Holes...) {
			for _, seg := range loop.Segments {
				found, ok := t.cross(a, seg, k, f.Z0)
				if !ok {
					return false
				}
				hits = append(hits, found...)
			}
		}
		return t.pairHits(a, f, hits, k, sense)
	}
	if across == 2 {
		lo, hi := a.side(2, f.Z0), a.side(2, f.Z1)
		if lo == 0 || hi == 0 {
			return false
		}
		return lo == hi || t.whole(a, f)
	}
	k := 0
	if j, _ := a.axis(1); j == 2 {
		k = 1
	}
	hits, ok := t.cross(a, f.Wall, k, f.Z0)
	if !ok {
		return false
	}
	j, sense := a.axis(2)
	z0, exact0 := a.at(j, sense, f.Z0).Float64()
	z1, exact1 := a.at(j, sense, f.Z1).Float64()
	// The wall's outward normal at a crossing runs along the face's other
	// axis, and planeN x normal is the walk direction with material on its left.
	normal := a.columns[1-k]
	for _, h := range hits {
		low, high := h.point, h.point
		var rise float64
		if j == 0 {
			low.U, high.U, rise = z0, z1, -normal[1]*h.outward
		} else {
			low.V, high.V, rise = z0, z1, normal[0]*h.outward
		}
		if rise*(z1-z0) < 0 {
			low, high = high, low
		}
		if !exact0 || !exact1 || !t.add(low, extrudedPiece{segment: lineSeg{Start: low, End: high, TEnd: 1}, end: high}) {
			return false
		}
	}
	return true
}

// extrudedHit is one crossing of a segment with the plane: its point at the
// level it was read at, the coordinate along the cutting line, that
// coordinate's bound, and the sense of the segment's outward normal along the
// face's other local axis.
type extrudedHit struct {
	point   planePoint
	along   float64
	bound   float64
	outward float64
}

// cross finds where the segment meets the plane, which holds local coordinate k
// fixed. A segment end on the plane, or a segment in it, fails.
func (t *extrudedTrace) cross(a faceAxes, seg curveSegment, k int, z float64) ([]extrudedHit, bool) {
	if t.budget.Step() != nil {
		return nil, false
	}
	other := 1 - k
	oj, osense := a.axis(other)
	if oj == 2 {
		return nil, false
	}
	// hit builds one crossing from the exact other coordinate's interval.
	hit := func(value proofbound.RatInterval, outward float64) (extrudedHit, bool) {
		zj, zsense := a.axis(2)
		base := a.origin[oj].Rat()
		placed := proofbound.IntervalAdd(proofbound.PointInterval(base), value)
		held, _ := placed.Lo.Float64()
		bound := proofbound.IntervalFloatError(placed, held)
		level, exact := a.at(zj, zsense, z).Float64()
		if !exact || proofbound.IsNonFinite(held) || proofbound.IsNonFinite(bound) {
			return extrudedHit{}, false
		}
		var p [3]float64
		p[oj], p[zj] = held, level
		t.delta = max(t.delta, bound)
		return extrudedHit{point: planePoint{U: p[0], V: p[1]}, along: held, bound: bound, outward: outward}, true
	}
	local := func(p planePoint) (float64, float64) {
		if k == 0 {
			return p.U, p.V
		}
		return p.V, p.U
	}
	rat := func(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
	signed := func(x *big.Rat) *big.Rat { return x.Mul(x, rat(osense)) }
	switch s := seg.(type) {
	case lineSeg:
		if !naturalRange(s.TStart, s.TEnd) || (s.Start.U == s.End.U) == (s.Start.V == s.End.V) {
			return nil, false
		}
		from, to := s.Start, s.End
		if s.TStart == 1 {
			from, to = to, from
		}
		x, c := local(from)
		y, _ := local(to)
		sx, sy := a.side(k, x), a.side(k, y)
		if sx == 0 || sy == 0 {
			return nil, false
		}
		if sx == sy {
			return nil, true
		}
		// The material lies on the walk's left: outward is (dv, -du).
		outward := float64(cmp.Compare(y, x))
		if k == 0 {
			outward = -outward
		}
		h, ok := hit(proofbound.PointInterval(signed(rat(c))), outward)
		return []extrudedHit{h}, ok
	case arcSeg:
		q, ok := quarterArc(s)
		if !ok {
			return nil, false
		}
		ck, co := local(s.Center)
		endK := ck + q.sense[k]*q.radius
		sc, se := a.side(k, ck), a.side(k, endK)
		if sc == 0 || se == 0 {
			return nil, false
		}
		if sc == se {
			return nil, true
		}
		j, sense := a.axis(k)
		d := new(big.Rat).Neg(a.at(j, sense, ck).Rat())
		d.Mul(d, rat(sense))
		r := rat(q.radius)
		root, ok := proofbound.IntervalSqrt(proofbound.PointInterval(
			new(big.Rat).Sub(new(big.Rat).Mul(r, r), new(big.Rat).Mul(d, d))))
		if !ok {
			return nil, false
		}
		value := proofbound.PointInterval(signed(rat(co)))
		if q.sense[other]*osense > 0 {
			value = proofbound.IntervalAdd(value, root)
		} else {
			value = proofbound.IntervalSub(value, root)
		}
		// A walk that goes round the centre anticlockwise keeps the material
		// inside the circle, so outward is away from the centre.
		outward := q.sense[other]
		if s.TStart == 1 {
			outward = -outward
		}
		h, ok := hit(value, outward)
		return []extrudedHit{h}, ok
	default:
		return nil, false
	}
}

func (t *extrudedTrace) pairHits(a faceAxes, f breprecord.Face, hits []extrudedHit, k int, sense float64) bool {
	if len(hits)%2 != 0 {
		return false
	}
	slices.SortFunc(hits, func(x, y extrudedHit) int { return cmp.Compare(x.along, y.along) })
	for i := 1; i < len(hits); i++ {
		if !(hits[i].along-hits[i-1].along > proofbound.AbsSumUpper(hits[i].bound, hits[i-1].bound)) {
			return false
		}
	}
	// The walk direction is planeN × the face's outward normal.
	normal := a.columns[2]
	dir := planePoint{U: -normal[1] * sense, V: normal[0] * sense}
	for i := 0; i < len(hits); i += 2 {
		from, to := hits[i].point, hits[i+1].point
		if dir.U*(to.U-from.U)+dir.V*(to.V-from.V) < 0 {
			from, to = to, from
		}
		if !t.add(from, extrudedPiece{segment: lineSeg{Start: from, End: to, TEnd: 1}, end: to}) {
			return false
		}
	}
	return true
}

// whole adds a wall the plane cuts across its height: the section is the wall's
// own segment, walked with the material on its left as seen down the plane.
func (t *extrudedTrace) whole(a faceAxes, f breprecord.Face) bool {
	// det is the sense of the face's (u, v) turn as seen down the plane normal.
	det := a.columns[0][0]*a.columns[1][1] - a.columns[0][1]*a.columns[1][0]
	place := func(p planePoint) (planePoint, bool) { return a.point(p.U, p.V, 0) }
	switch s := f.Wall.(type) {
	case lineSeg:
		if !naturalRange(s.TStart, s.TEnd) {
			return false
		}
		from, to := s.Start, s.End
		if s.TStart == 1 {
			from, to = to, from
		}
		p, okP := place(from)
		q, okQ := place(to)
		if det < 0 {
			p, q = q, p
		}
		return okP && okQ && t.add(p, extrudedPiece{segment: lineSeg{Start: p, End: q, TEnd: 1}, end: q})
	case arcSeg:
		quarter, ok := quarterArc(s)
		if !ok {
			return false
		}
		start, end := s.Start, s.End
		forward := s.TStart == 0
		if !forward {
			start, end = end, start
		}
		p, okP := place(start)
		q, okQ := place(end)
		c, okC := place(s.Center)
		if !okP || !okQ || !okC {
			return false
		}
		// A reflecting placement turns the circle over and turns the walk round
		// with it, so the walk keeps its circular sense between swapped ends.
		if det < 0 {
			p, q = q, p
		}
		arc := arcSeg{Center: c, Start: p, End: q, TEnd: 1}
		if !forward {
			arc = arcSeg{Center: c, Start: q, End: p, TStart: 1}
		}
		return t.add(p, extrudedPiece{segment: arc, end: q, samples: quarterSamples(c, p, q, quarter.radius)})
	default:
		return false
	}
}

type quarter struct {
	radius float64
	sense  [2]float64 // the signs of the arc's points from its centre
}

// quarterArc reads a quarter circle whose ends stand on the two axes through
// its centre, at one exactly representable radius.
func quarterArc(s arcSeg) (quarter, bool) {
	du0, dv0 := s.Start.U-s.Center.U, s.Start.V-s.Center.V
	du1, dv1 := s.End.U-s.Center.U, s.End.V-s.Center.V
	exact := func(d, p, c float64) bool { return proofbound.ExactSumRound(d, p, -c) == 0 }
	if !naturalRange(s.TStart, s.TEnd) || !exact(du0, s.Start.U, s.Center.U) || !exact(dv0, s.Start.V, s.Center.V) ||
		!exact(du1, s.End.U, s.Center.U) || !exact(dv1, s.End.V, s.Center.V) {
		return quarter{}, false
	}
	var su, sv float64
	switch {
	case dv0 == 0 && du1 == 0 && math.Abs(du0) == math.Abs(dv1):
		su, sv = du0, dv1
	case du0 == 0 && dv1 == 0 && math.Abs(dv0) == math.Abs(du1):
		su, sv = du1, dv0
	default:
		return quarter{}, false
	}
	// Counter-clockwise from Start to End, the shorter way round.
	if !(du0*dv1-dv0*du1 > 0) {
		return quarter{}, false
	}
	return quarter{radius: math.Abs(su), sense: [2]float64{math.Copysign(1, su), math.Copysign(1, sv)}}, true
}

// quarterSamples are points along the quarter from p to q, for nesting alone.
func quarterSamples(c, p, q planePoint, radius float64) []planePoint {
	const n = 8
	out := make([]planePoint, 0, n-1)
	for i := 1; i < n; i++ {
		s, co := math.Sincos(float64(i) * math.Pi / (2 * n))
		out = append(out, planePoint{
			U: c.U + co*(p.U-c.U) + s*(q.U-c.U),
			V: c.V + co*(p.V-c.V) + s*(q.V-c.V),
		})
	}
	return out
}

func naturalRange(t0, t1 float64) bool { return (t0 == 0 && t1 == 1) || (t0 == 1 && t1 == 0) }

// regions chains the pieces into closed loops and groups them into regions.
func (t *extrudedTrace) regions(ctx context.Context) ([]profileRecord, float64, bool) {
	var loops []loopRecord
	var polygons [][]r3.Vec
	for _, start := range t.starts {
		if _, ok := t.next[start]; !ok {
			continue
		}
		var loop loopRecord
		var polygon []r3.Vec
		for p := start; ; {
			piece, ok := t.next[p]
			if !ok || t.budget.Step() != nil {
				return nil, 0, false
			}
			delete(t.next, p)
			polygon = append(polygon, r3.Vec{X: p.U, Y: p.V})
			for _, s := range piece.samples {
				polygon = append(polygon, r3.Vec{X: s.U, Y: s.V})
			}
			loop.Segments = append(loop.Segments, piece.segment)
			if piece.end == start {
				break
			}
			p = piece.end
		}
		polygons = append(polygons, polygon)
		loops = append(loops, loop)
	}
	groups, err := meshslice.Regions(ctx, r3.Vec{}, r3.Vec{Z: 1}, r3.Vec{X: 1}, polygons)
	if err != nil || len(groups) == 0 {
		return nil, 0, false
	}
	out := make([]profileRecord, len(groups))
	used := 0
	for i, g := range groups {
		out[i].Outer = loops[g.Outer]
		for _, h := range g.Holes {
			out[i].Holes = append(out[i].Holes, loops[h])
		}
		used += 1 + len(g.Holes)
	}
	return out, t.delta, used == len(loops)
}
