package brepwallmesh

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// WallMesh is one swept face's chording: its rim polylines at z0 and z1 as
// mesh vertex indices in walk order (closed for a whole circle), its largest
// sagitta, and the chord-versus-arc charges tessellation §5 reads.
type WallMesh struct {
	// Cols holds one vertex column per rim sample, ascending from z0 to z1,
	// and Levels each column's heights: a side line's column stops at its
	// own splits alone, so the neighbouring face across it meets exactly the
	// side pieces' vertices, and every interior column at every split of
	// either side. Bottom and Top are the rims, each column's first and last
	// vertex.
	Cols        [][]int
	Levels      [][]float64
	Bottom, Top []int
	// CutCol is the column at each cut of a wall whose rims are cut into
	// pieces (breprecord.Face.WallCells), nil for any other wall.
	CutCol      map[sectionrecord.Point2]int
	Sag         float64
	WallSlack   float64
	CapSlack    float64
	SegmentArea float64
}

// ChordWall chords one swept face's wall with tessellation.SampleLoop
// over its one walk and places its rim samples at both levels. An open wall's
// polyline ends at its walk's end; a whole circle's closes on its first
// sample. Each end sample is charged the bound from its held point to the
// point the wall's record denotes there (boundarywalk.DenotedStartBound and
// DenotedEndBound), which adds an arc's radial residual at its natural t = 1
// end; addVertex keeps the largest bound any use places at one vertex.
// imposed, when non-nil, replaces the chording with the samples a route L band
// states for this wall (tessellation.ImposeBandWall); the wall's own end is still appended.
// countFloor is the wall's smallest chord count (CountFloors), 0 for none.
// stationBound is stationbound.ChordStationBoundFunc's, shared by a body's walls.
func ChordWall[F any](ctx context.Context, f breprecord.Face, w survey2d.SegmentWalk, e brepgeom.Embed, face F, chord float64,
	work *freeform.FreeformWork, imposed *tessellation.ChordSamples[F], countFloor int,
	stationBound func(sectionrecord.CurveSegment, int, int, float64, float64) proofbound.WalkEndBound,
	addVertex func([3]float64, proofbound.WalkEndBound) int) (WallMesh, error) {
	walk := survey2d.SideWalk{SegmentWalk: w, Segs: []int{0}}
	var sampled tessellation.ChordSamples[F]
	cutCol := map[sectionrecord.Point2]int(nil)
	switch cells := f.WallCells(w); {
	case imposed != nil && cells != nil:
		return WallMesh{}, fmt.Errorf(`%w: a chamfer band beside a wall whose rim is cut into pieces is not meshed`, decaderr.ErrUnsupported)
	case imposed != nil:
		sampled = *imposed
	case cells != nil:
		// Each cell is chorded as a wall of its own, so every cut is a column.
		cutCol = map[sectionrecord.Point2]int{}
		var before sectionrecord.CurveSegment
		var beforeWalk survey2d.SegmentWalk
		for i, cell := range cells {
			cw, err := boundarywalk.WalkOf(cell, work)
			if err != nil {
				return WallMesh{}, err
			}
			part, err := tessellation.SampleLoopWithCountFloor[F]([]survey2d.SideWalk{{SegmentWalk: cw, Segs: []int{0}}}, []sectionrecord.CurveSegment{cell}, chord,
				f.Z1-f.Z0, work, proofbound.NewWorkBudget(ctx), func(survey2d.SideWalk) (F, error) { return face, nil },
				stationBound, func(survey2d.SideWalk) int { return countFloor }, 0)
			if err != nil {
				return WallMesh{}, err
			}
			if i > 0 {
				// The cut is the end of the cell before it too.
				end := boundarywalk.DenotedEndBound(before, beforeWalk)
				part.BoundOf[0] = proofbound.WalkEndBound{U: math.Max(part.BoundOf[0].U, end.U), V: math.Max(part.BoundOf[0].V, end.V)}
			}
			cutCol[part.Samples[0]] = len(sampled.Samples)
			sampled.Samples = append(sampled.Samples, part.Samples...)
			sampled.BoundOf = append(sampled.BoundOf, part.BoundOf...)
			sampled.MaxSag = math.Max(sampled.MaxSag, part.MaxSag)
			sampled.WallSlack = proofbound.AbsSumUpper(sampled.WallSlack, part.WallSlack)
			sampled.CapSlack = proofbound.AbsSumUpper(sampled.CapSlack, part.CapSlack)
			sampled.SegmentArea = proofbound.AbsSumUpper(sampled.SegmentArea, part.SegmentArea)
			before, beforeWalk = cell, cw
		}
		if w.Closed {
			end := boundarywalk.DenotedEndBound(before, beforeWalk)
			sampled.BoundOf[0] = proofbound.WalkEndBound{U: math.Max(sampled.BoundOf[0].U, end.U), V: math.Max(sampled.BoundOf[0].V, end.V)}
		}
	default:
		var err error
		sampled, err = tessellation.SampleLoopWithCountFloor[F]([]survey2d.SideWalk{walk}, []sectionrecord.CurveSegment{f.Wall}, chord,
			f.Z1-f.Z0, work, proofbound.NewWorkBudget(ctx), func(survey2d.SideWalk) (F, error) { return face, nil },
			stationBound, func(survey2d.SideWalk) int { return countFloor }, 0)
		if err != nil {
			return WallMesh{}, err
		}
	}
	samples, bounds := sampled.Samples, sampled.BoundOf
	if !w.Closed {
		samples = append(samples, sectionrecord.Point2{U: w.EndU, V: w.EndV})
		bounds = append(bounds, boundarywalk.DenotedEndBound(f.Wall, w))
	}
	if cutCol != nil && !w.Closed {
		cutCol[samples[len(samples)-1]] = len(samples) - 1
	}
	wm := WallMesh{CutCol: cutCol, Sag: sampled.MaxSag, WallSlack: sampled.WallSlack, CapSlack: sampled.CapSlack,
		SegmentArea: sampled.SegmentArea}
	// Each side line's column holds a vertex at its own splits alone, so the
	// side pieces' vertices are the wall's own and the face across the side
	// line meets no vertex it does not hold; the interior columns hold every
	// split of either side, and tessellation.ZipColumns closes the strips between.
	levelsOf := func(splits ...[]brepgeom.Split) []float64 {
		out := []float64{f.Z0}
		for _, side := range splits {
			for _, sp := range side {
				out = append(out, sp.Z)
			}
		}
		out = append(out, f.Z1)
		slices.Sort(out)
		return slices.Compact(out)
	}
	every := levelsOf(f.Side0, f.Side1)
	for j, p := range samples {
		levels := every
		switch {
		case w.Closed:
		case j == 0:
			levels = levelsOf(f.Side0)
		case j == len(samples)-1:
			levels = levelsOf(f.Side1)
		}
		col := make([]int, 0, len(levels))
		for _, z := range levels {
			col = append(col, addVertex(e.Canon(p.U, p.V, z), bounds[j]))
		}
		wm.Cols = append(wm.Cols, col)
		wm.Levels = append(wm.Levels, levels)
		wm.Bottom = append(wm.Bottom, col[0])
		wm.Top = append(wm.Top, col[len(col)-1])
	}
	if w.Closed {
		wm.Cols = append(wm.Cols, wm.Cols[0])
		wm.Levels = append(wm.Levels, wm.Levels[0])
		wm.Bottom = append(wm.Bottom, wm.Bottom[0])
		wm.Top = append(wm.Top, wm.Top[0])
	}
	return wm, nil
}

// RimRun is the vertices of the rim's piece that u walks, in the wall's walk
// order: the whole of rim, Bottom or Top, for a rim of one edge.
func (wm WallMesh) RimRun(rim []int, u brepgeom.Use) []int {
	if u.Piece == 0 {
		return rim
	}
	from := wm.CutCol[sectionrecord.Point2{U: u.Walk.StartU, V: u.Walk.StartV}]
	to := wm.CutCol[sectionrecord.Point2{U: u.Walk.EndU, V: u.Walk.EndV}]
	if to > from {
		return rim[from : to+1]
	}
	// A whole circle's piece over the walk's start: rim ends on its first vertex.
	return append(slices.Clone(rim[from:len(rim)-1]), rim[:to+1]...)
}

// WallClearance refuses a mesh whose chorded walls could cross where the
// analytic walls do not: every two walls sweeping along one reference axis over
// overlapping intervals, and sharing no endpoint, must clear each other by
// more than their summed sagittae plus the section's rounding floor — the
// per-slab loop clearance the stacked tessellator proves, read per wall pair.
// Each open wall polyline is walked out and back so the loop clearance reader
// measures exactly its own chords.
func WallClearance(ctx context.Context, bp breprecord.Payload, btopo *breprecord.Topology, walls map[int]WallMesh, canon [][3]float64) error {
	type wallLine struct {
		axis   int
		lo, hi float64
		pts    []sectionrecord.Point2
		sag    float64
	}
	var lines []wallLine
	for fi, f := range bp.Faces {
		wm, ok := walls[fi]
		if !ok {
			continue
		}
		e := btopo.Embeds[fi]
		k := e.Axis[2]
		lo, hi := e.Sign[2]*f.Z0, e.Sign[2]*f.Z1
		if lo > hi {
			lo, hi = hi, lo
		}
		line := wallLine{axis: k, lo: lo, hi: hi, sag: wm.Sag}
		for _, vi := range wm.Bottom {
			c := canon[vi]
			var p [2]float64
			n := 0
			for i, x := range c {
				if i != k {
					p[n] = x
					n++
				}
			}
			line.pts = append(line.pts, sectionrecord.Point2{U: p[0], V: p[1]})
		}
		lines = append(lines, line)
	}
	for i := range lines {
		for j := i + 1; j < len(lines); j++ {
			if err := ctx.Err(); err != nil {
				return err
			}
			a, b := lines[i], lines[j]
			if a.axis != b.axis || math.Max(a.lo, b.lo) >= math.Min(a.hi, b.hi) {
				continue
			}
			ends := []sectionrecord.Point2{a.pts[0], a.pts[len(a.pts)-1]}
			if slices.Contains(ends, b.pts[0]) || slices.Contains(ends, b.pts[len(b.pts)-1]) {
				continue
			}
			pts := append(slices.Clone(a.pts), b.pts...)
			if err := tessellation.RequireLoopClearance(ctx, pts,
				[][]int{tessellation.OutAndBack(0, len(a.pts)), tessellation.OutAndBack(len(a.pts), len(b.pts))},
				[]float64{a.sag, b.sag}); err != nil {
				return err
			}
		}
	}
	return nil
}

// errorSlices is the number of cells ErrorCells makes of one chord's sliver.
// The sliver runs the wall's whole height, and a tool that crosses the wall
// meets only a part of it.
const errorSlices = 8

// ErrorCells locates the volume between a circular wall and its chords. The
// sliver between one chord's facet and its arc has one section over the wall's
// whole height, and ChordWall's stations divide the arc evenly, so every sliver
// has the same share of SegmentArea. verts are the mesh's vertices and reach is
// how far a held vertex and a wall level lie from the true ones. ok is false for
// a wall of another class or with one chord; its error stays unlocated.
func (wm WallMesh) ErrorCells(budget *proofbound.WorkBudget, wall sectionrecord.CurveSegment, verts []r3.Vec, height, reach float64) ([]topo.ErrorCell, bool, error) {
	switch wall.(type) {
	case sectionrecord.CircleSeg, sectionrecord.ArcSeg:
	default:
		return nil, false, nil
	}
	n := len(wm.Cols) - 1
	if n < 2 || wm.CutCol != nil { // cut walls chord each cell evenly, not the wall
		return nil, false, nil
	}
	share := proofbound.ProductUpper(height, proofbound.DivUpper(wm.SegmentArea, float64(n)))
	by := proofbound.AbsSumUpper(proofbound.ProductUpper(2, wm.Sag), reach)
	cells := make([]topo.ErrorCell, 0, n*errorSlices)
	for j := range n {
		var err error
		cells, err = topo.AppendSliver(budget, cells, verts[wm.Bottom[j]], verts[wm.Bottom[j+1]], verts[wm.Top[j]], verts[wm.Top[j+1]], by, share, errorSlices)
		if err != nil {
			return nil, false, err
		}
	}
	return cells, true, nil
}
