package rimbevel

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/rimoffset"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// MaxStations is the most stations a ring may hold. A longer outline is declined.
const MaxStations = 8192

// Input is a straight prism of Outline over [Z0, Z1] of Frame, with the rim of the cap at Z0, at Z1 or at both chamfered
// by Setback. Offset is Outline moved by Setback into the material, and Matches pairs the two. Holes are round holes
// through the prism, each a whole circle. The caller has proven Outline and Offset simple loops, Offset inside Outline,
// and the holes apart from one another inside Offset.
type Input struct {
	Frame           r3.Frame
	Z0, Z1, Setback float64
	Start, End      bool
	Outline, Offset []sectionrecord.CurveSegment
	Matches         []rimoffset.Match
	Holes           []sectionrecord.CircleSeg
	Target          float64 // the bound the mesh aims for
}

// Mesh is the chamfered prism's boundary. Face numbers each triangle's face: segment j's wall is j, the caps at Z0 and Z1
// follow the walls, then the hole walls in order, and then come the bevels, segment by segment, those of the start rim first. Every point of the true
// boundary lies within Bound of the held facets and every held point within Bound of the true boundary. Volume bounds the
// symmetric difference of the two solids and Area the difference of the two areas, over any union of faces.
type Mesh struct {
	Verts               []r3.Vec
	Tris                [][3]int
	Face                []int
	Faces               int
	Bound, Volume, Area float64
}

// declined is a refusal of this construction, which leaves the caller its other route.
func declined(what string) error {
	return fmt.Errorf(`%w: the rim bevel is not meshed directly: %s`, decaderr.ErrUnsupported, what)
}

// column is one station of every ring: a point of each curve, curve 0 the outline and curve 1 the offset, and what bounds
// the second derivative of each over the cell from here to the next station.
type column struct {
	segment int
	at      [2]sectionrecord.Point2
	bend    [2]float64
}

// Build meshes in. An error that wraps ErrUnsupported declines the input.
func Build(ctx context.Context, in Input) (*Mesh, error) {
	outline, err := loopSpans(in.Outline)
	if err != nil {
		return nil, err
	}
	offset, err := loopSpans(in.Offset)
	if err != nil {
		return nil, err
	}
	var cols []column
	round := 0.0
	for _, m := range in.Matches {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if m.In.Span >= len(outline[m.Segment]) || m.Away.Span >= len(offset[m.Segment]) {
			return nil, declined("a spline drops one of its fit points")
		}
		a, b := outline[m.Segment][m.In.Span], offset[m.Segment][m.Away.Span]
		n := cellCount(a, b, m, in.Setback, in.Target)
		if len(cols)+n > MaxStations {
			return nil, declined("the outline needs too many stations")
		}
		for i := range n {
			lo, hi := cut(m.In, i, n), cut(m.In, i+1, n)
			lo2, hi2 := cut(m.Away, i, n), cut(m.Away, i+1, n)
			c := column{segment: m.Segment, bend: [2]float64{a.bend(lo, hi), b.bend(lo2, hi2)}}
			if !unfolded(a.at(lo), a.at(hi), b.at(lo2), b.at(hi2), c.bend[0], c.bend[1]) {
				return nil, declined("the bevel may fold over itself")
			}
			for k, p := range [2]point{a.at(lo), b.at(lo2)} {
				q, off := p.held()
				c.at[k], round = q, max(round, off)
			}
			cols = append(cols, c)
		}
	}
	holes, off, err := holeRings(ctx, in, len(cols))
	if err != nil {
		return nil, err
	}
	round = max(round, off)
	return assemble(ctx, in, cols, holes, round)
}

// loopSpans reads the spans of every segment and checks that the loop's segments join exactly.
func loopSpans(loop []sectionrecord.CurveSegment) ([][]span, error) {
	work := freeform.NewFreeformWork()
	out := make([][]span, len(loop))
	for i, seg := range loop {
		var err error
		if out[i], err = readSpans(seg, work); err != nil {
			return nil, err
		}
		if len(out[i]) == 0 {
			return nil, declined("a segment has no span")
		}
	}
	for i, spans := range out {
		next := out[(i+1)%len(out)]
		if spans[len(spans)-1][3] != next[0][0] {
			return nil, declined("two segments do not share their joint")
		}
	}
	return out, nil
}

// cut returns the end of cell i of the n equal cells of r, exact at both ends.
func cut(r rimoffset.Range, i, n int) float64 {
	if i == n {
		return r.Hi
	}
	return r.Lo + (r.Hi-r.Lo)*float64(i)/float64(n)
}

// cellCount chooses how many cells m is cut into so that a cell's departure stays near target. Both the chord depth and
// the out-of-plane twist fall with the square of the count. It only chooses: assemble proves the bound of what it gets.
func cellCount(a, b span, m rimoffset.Match, setback, target float64) int {
	n := 1
	for tries := 0; tries < 8 && n <= MaxStations; tries++ {
		worst := 0.0
		for i := range n {
			lo, hi, lo2, hi2 := cut(m.In, i, n), cut(m.In, i+1, n), cut(m.Away, i, n), cut(m.Away, i+1, n)
			var c [4]r3.Vec
			for k, q := range [4]point{a.at(lo), a.at(hi), b.at(lo2), b.at(hi2)} {
				h, _ := q.held()
				c[k] = r3.Vec{X: h.U, Y: h.V, Z: setback * float64(1-k/2)}
			}
			worst = max(worst, max(a.bend(lo, hi), b.bend(lo2, hi2))/8+diagonalGap(c[0], c[1], c[2], c[3]))
		}
		if worst <= target {
			return n
		}
		n = max(n+1, int(math.Ceil(float64(n)*min(math.Sqrt(worst/target), 64))))
	}
	return n
}

// ring is one level of the mesh: the outline or its offset, at a height of the frame.
type ring struct {
	curve int
	level float64
}

func assemble(ctx context.Context, in Input, cols []column, holes []holeRing, round float64) (*Mesh, error) {
	rings := []ring{{level: in.Z0}, {level: in.Z1}}
	if in.Start {
		rings = append([]ring{{curve: 1, level: in.Z0}, {level: in.Z0 + in.Setback}}, rings[1])
	}
	if in.End {
		rings = append(rings[:len(rings)-1], ring{level: in.Z1 - in.Setback}, ring{curve: 1, level: in.Z1})
	}
	n := len(cols)
	caps := len(in.Outline)
	m := &Mesh{Faces: caps + 2 + len(holes)}
	f := in.Frame
	lift := 0.0
	hold := func(q sectionrecord.Point2, z float64) {
		v := f.Origin().Add(f.U().Scale(q.U)).Add(f.V().Scale(q.V)).Add(f.N().Scale(z))
		lift = max(lift, proofbound.ExactFrameLiftRound(f, r3.Identity(), q.U, q.V, z, v))
		m.Verts = append(m.Verts, v)
	}
	for _, r := range rings {
		for i := range cols {
			hold(cols[i].at[r.curve], r.level)
		}
	}
	// Each hole holds its ring at Z0 and then its ring at Z1.
	bases := make([]int, len(holes))
	for h, ring := range holes {
		bases[h] = len(m.Verts)
		for _, z := range [2]float64{in.Z0, in.Z1} {
			for _, q := range ring.at {
				hold(q, z)
			}
		}
	}
	// An inner ring's level is a rounded sum: the exact one lies within a spacing of it. Curve distances are read in the
	// frame's own coordinates, and a frame orthonormal to rounding stretches them by less than stretch.
	level := intervaljet.Up(math.Abs(in.Z0)+math.Abs(in.Z1)+in.Setback) * 0x1p-52
	const stretch = 1 + 0x1p-40
	round = proofbound.AbsSumUpper(proofbound.ProductUpper(round, stretch), lift, level)

	if err := holesClear(ctx, in.Holes, cols, round); err != nil {
		return nil, err
	}
	acc := &tally{m: m, round: round}
	for k := range len(rings) - 1 {
		lo, hi := rings[k], rings[k+1]
		face := 0
		if lo.curve != hi.curve {
			face = m.Faces
			m.Faces += caps
		}
		for i := range cols {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			j := (i + 1) % n
			a0, a1, b0, b1 := k*n+i, k*n+j, (k+1)*n+i, (k+1)*n+j
			m.Tris = append(m.Tris, [3]int{a0, a1, b1}, [3]int{a0, b1, b0})
			m.Face = append(m.Face, face+cols[i].segment, face+cols[i].segment)
			bendLo := proofbound.ProductUpper(cols[i].bend[lo.curve], stretch)
			bendHi := proofbound.ProductUpper(cols[i].bend[hi.curve], stretch)
			if err := acc.cell([4]int{a0, a1, b0, b1}, bendLo, bendHi, k == 0, k == len(rings)-2); err != nil {
				return nil, err
			}
		}
	}
	for h, ring := range holes {
		count := len(ring.at)
		for i := range ring.at {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			j := (i + 1) % count
			a0, a1, b0, b1 := bases[h]+i, bases[h]+j, bases[h]+count+i, bases[h]+count+j
			m.Tris = append(m.Tris, [3]int{a0, a1, b1}, [3]int{a0, b1, b0})
			m.Face = append(m.Face, caps+2+h, caps+2+h)
			bend := proofbound.ProductUpper(ring.bend[i], stretch)
			if err := acc.cell([4]int{a0, a1, b0, b1}, bend, bend, true, true); err != nil {
				return nil, err
			}
		}
	}
	for _, end := range []bool{false, true} {
		r, base, face := rings[0], 0, caps
		if end {
			r, base, face = rings[len(rings)-1], (len(rings)-1)*n, caps+1
		}
		// at[i] is the vertex that pts[i] stands for.
		pts, at, loop := make([]sectionrecord.Point2, n), make([]int, n), make([]int, n)
		for i := range cols {
			pts[i], at[i], loop[i] = cols[i].at[r.curve], base+i, i
		}
		loops := [][]int{loop}
		for h, ring := range holes {
			first := bases[h]
			if end {
				first += len(ring.at)
			}
			loop := make([]int, len(ring.at))
			for i, q := range ring.at {
				loop[i] = len(pts)
				pts, at = append(pts, q), append(at, first+i)
			}
			loops = append(loops, loop)
		}
		tris, err := triangulation.Triangulate(ctx, pts, loops)
		if err != nil {
			return nil, err
		}
		for _, t := range tris {
			// The ears were cut in the plane. Lifting rounds their corners, which can turn a sliver over.
			a, b, c := m.Verts[at[t[0]]], m.Verts[at[t[1]]], m.Verts[at[t[2]]]
			if !(intervaljet.Dot3V(intervaljet.Cross3V(minus3(b, a), minus3(c, a)), points3(f.N())).Lo > 0) {
				return nil, declined("a cap triangle is too thin to keep its side")
			}
			if !end {
				t[1], t[2] = t[2], t[1]
			}
			t = [3]int{at[t[0]], at[t[1]], at[t[2]]}
			m.Tris = append(m.Tris, t)
			m.Face = append(m.Face, face)
		}
	}
	return m, acc.finish(caps)
}
