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
// by Setback. Offset is Outline moved by Setback into the material, and Matches pairs the two.
type Input struct {
	Frame           r3.Frame
	Z0, Z1, Setback float64
	Start, End      bool
	Outline, Offset []sectionrecord.CurveSegment
	Matches         []rimoffset.Match
	Target          float64 // the bound the mesh aims for
}

// Mesh is the chamfered prism's boundary. Label is each triangle's face: StartCap, EndCap, segment j's wall as j, or
// segment j's bevel as Bevel(j, end). Every point of the true boundary lies within Bound of the held facets and every
// held point within Bound of the true boundary. Volume bounds the symmetric difference of the two solids and Area the
// difference of the two areas, over the whole boundary and over any union of faces.
type Mesh struct {
	Verts               []r3.Vec
	Tris                [][3]int
	Label               []int
	Bound, Volume, Area float64
	Segments            int
}

// StartCap and EndCap label the two caps.
const (
	StartCap = -1
	EndCap   = -2
)

// Bevel labels the bevel of segment j at the start cap or, when end is set, at the end cap.
func (m *Mesh) Bevel(j int, end bool) int {
	if end {
		return 2*m.Segments + j
	}
	return m.Segments + j
}

// declined is a refusal of this construction, which leaves the caller its other route.
func declined(what string) error {
	return fmt.Errorf(`%w: the rim bevel is not meshed directly: %s`, decaderr.ErrUnsupported, what)
}

// column is one station of every ring: a point of the outline, its mate on the offset, and what the cell from it to the
// next station states about the two curves.
type column struct {
	in, away         sectionrecord.Point2
	segment          int
	bendIn, bendAway float64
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
			p, dp := a.at(lo).held()
			q, dq := b.at(lo2).held()
			round = max(round, dp, dq)
			cols = append(cols, column{in: p, away: q, segment: m.Segment, bendIn: a.bend(lo, hi), bendAway: b.bend(lo2, hi2)})
		}
	}
	if len(cols) < 3 {
		return nil, declined("the outline has no ring of stations")
	}
	return assemble(ctx, in, cols, round)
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
	switch i {
	case 0:
		return r.Lo
	case n:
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
	away  bool
	level float64
}

func assemble(ctx context.Context, in Input, cols []column, round float64) (*Mesh, error) {
	rings := []ring{{level: in.Z0}, {level: in.Z1}}
	if in.Start {
		rings = append([]ring{{away: true, level: in.Z0}, {level: in.Z0 + in.Setback}}, rings[1])
	}
	if in.End {
		rings = append(rings[:len(rings)-1], ring{level: in.Z1 - in.Setback}, ring{away: true, level: in.Z1})
	}
	n := len(cols)
	m := &Mesh{Segments: len(in.Outline)}
	f := in.Frame
	lift := 0.0
	for _, r := range rings {
		for i := range cols {
			q := cols[i].at(r.away)
			v := f.Origin().Add(f.U().Scale(q.U)).Add(f.V().Scale(q.V)).Add(f.N().Scale(r.level))
			lift = max(lift, proofbound.ExactFrameLiftRound(f, r3.Identity(), q.U, q.V, r.level, v))
			m.Verts = append(m.Verts, v)
		}
	}
	// An inner ring's level is a rounded sum: the exact one lies within a spacing of it. Curve distances are read in the
	// frame's own coordinates, and a frame orthonormal to rounding stretches them by less than stretch.
	level := intervaljet.Up(math.Abs(in.Z0)+math.Abs(in.Z1)+in.Setback) * 0x1p-52
	const stretch = 1 + 0x1p-40
	round = proofbound.AbsSumUpper(proofbound.ProductUpper(round, stretch), lift, level)

	acc := &tally{m: m, round: round}
	for k := range len(rings) - 1 {
		lo, hi := rings[k], rings[k+1]
		for i := range cols {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			j := (i + 1) % n
			a0, a1, b0, b1 := k*n+i, k*n+j, (k+1)*n+i, (k+1)*n+j
			label := cols[i].segment
			if lo.away != hi.away {
				label = m.Bevel(label, hi.away)
			}
			m.Tris = append(m.Tris, [3]int{a0, a1, b1}, [3]int{a0, b1, b0})
			m.Label = append(m.Label, label, label)
			bendLo := proofbound.ProductUpper(cols[i].bend(lo.away), stretch)
			bendHi := proofbound.ProductUpper(cols[i].bend(hi.away), stretch)
			if err := acc.cell([4]int{a0, a1, b0, b1}, bendLo, bendHi, k == 0, k == len(rings)-2); err != nil {
				return nil, err
			}
		}
	}
	for _, end := range []bool{false, true} {
		r, base, label := rings[0], 0, StartCap
		if end {
			r, base, label = rings[len(rings)-1], (len(rings)-1)*n, EndCap
		}
		pts, idx := make([]sectionrecord.Point2, n), make([]int, n)
		for i := range cols {
			pts[i], idx[i] = cols[i].at(r.away), i
		}
		tris, err := triangulation.Triangulate(ctx, pts, [][]int{idx})
		if err != nil {
			return nil, err
		}
		out := f.N()
		if !end {
			out = out.Scale(-1)
		}
		for _, t := range tris {
			if !end {
				t[1], t[2] = t[2], t[1]
			}
			t = [3]int{base + t[0], base + t[1], base + t[2]}
			// The ears were cut in the plane. Lifting rounds their corners, which can turn a sliver over.
			a, b, c := m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]]
			if !(intervaljet.Dot3V(intervaljet.Cross3V(minus3(b, a), minus3(c, a)), points3(out)).Lo > 0) {
				return nil, declined("a cap triangle is too thin to keep its side")
			}
			m.Tris = append(m.Tris, t)
			m.Label = append(m.Label, label)
		}
	}
	return m, acc.finish(ctx)
}

func (c column) at(away bool) sectionrecord.Point2 {
	if away {
		return c.away
	}
	return c.in
}

func (c column) bend(away bool) float64 {
	if away {
		return c.bendAway
	}
	return c.bendIn
}
