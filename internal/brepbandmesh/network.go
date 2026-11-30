package brepbandmesh

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepfilletmesh"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/partialband"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file meshes a loop network's fillet bands (agent-docs/modify-design.md
// Part V §6, Part L §7.1). Each band is laid out as columns, each a side
// sample paired with its cap sample, as a partial band is
// (partialband.PartialBandLayout), so its rings, strips, motion and patch
// bounds are the partial band's. A network band adds three things:
//
//   - a guest walk has no column: its edge is the touched face's cap contour,
//     which the owner walk's side columns take vertex for vertex, keyed by the
//     guest face's recorded cap contour corners;
//   - a sphere owner corner is LF9's sphere over a virtual side arc, the
//     junction, of radius r about the corner's cap contour foot: its columns
//     run along the arc with every cap sample at that foot;
//   - the sphere end band's column at the junction takes the owner's arc
//     stations as its interior ring vertices, so the junction is one set of
//     mesh vertices; the end band's ring count is the junction's station
//     count.

// networkShare is one sphere end column whose interior rings are the owner's
// junction stations.
type networkShare struct {
	col, junction int
}

// network is a loop network band's mesh layout beyond its columns.
type network struct {
	// sideCanon holds the reference coordinates of a side sample that is the
	// touched face's cap contour corner, by column.
	sideCanon map[int][3]float64
	// arc holds, per junction this band owns, its arc columns from the
	// arriving walk's side end to the leaving walk's.
	arc map[int][]int
	// shares lists this band's sphere end columns.
	shares []networkShare
	// capWalk is each walk's cap contour segment index, for OpenPolys.
	capWalk []int
	// sideShares are this band's junction walks whose side samples are an
	// earlier band's moved terminal column (Part V §7).
	sideShares []sideShare
	// imposed is the samples this band's circular walks give the swept
	// walls beside them.
	imposed []imposedWall
}

// sideShare is one junction walk's columns, in walk order, which take the
// ring vertices of earlier band's terminal column col.
type sideShare struct {
	cols      []int
	band, col int
}

// imposedWall is the side samples a circular walk imposes on the swept wall
// beside it, so the wall's rim and the band's side ring are one set of
// vertices.
type imposedWall struct {
	face    int
	samples tessellation.ChordSamples[*topo.Face]
}

// junctionCount is the station count of a loop network's junctions at radius
// r: the larger of the side arc's chord count at a quarter of the chord and
// the meridian ring count, so both bands that meet there take one count. The
// octant curves both ways, so beside its meridian and side arc sagittas its
// cells charge a height bound of the same order; a quarter keeps the three
// within one and a half chords, as a circular walk's patch is
// (agent-docs/modify-design.md Part L §7.1, Part V §6).
func junctionCount(r, chord float64) int {
	n := tessellation.FilletRingCount(r, chord)
	for tessellation.ChordSagitta(r, math.Pi/2, n) > chord/4 && n < tessellation.MaxFilletRings {
		n++
	}
	return n
}

// capWalks is each walk's cap contour segment index in F's rewritten loop,
// the order the cap contour holds them: a walk's segment (none for an LF9
// walk) and then the connector arc of the corner after it.
func capWalks(fr breprecord.FilletLoopRead, r float64) ([]int, []int) {
	n := len(fr.Walks)
	wall, arc := make([]int, n), make([]int, n)
	at := 0
	for i := range n {
		wall[i], arc[(i+1)%n] = -1, -1
		if !filletband.SphereWalk(fr.Walks[i], r) {
			wall[i] = at
			at++
		}
		if fr.Joins[(i+1)%n].Arc {
			arc[(i+1)%n] = at
			at++
		}
	}
	return wall, arc
}

// chordNetwork lays out loop network band bi.
func chordNetwork(ctx context.Context, bp breprecord.Payload, btopo *breprecord.Topology, bi int, chord float64) (Band, error) {
	b := bp.LoopBands[bi]
	f := bp.Faces[b.Face]
	r := b.Setback.Dc
	budget := proofbound.NewWorkBudget(ctx)
	work := freeform.NewFreeformWork()
	walkOf := func(seg sectionrecord.CurveSegment) (survey2d.SegmentWalk, error) {
		return boundarywalk.WalkOf(seg, work)
	}
	fr, err := breprecord.FilletLoopOf(budget, b.Orig, r, b.Setback.DcDelta, f.Role, work)
	if err != nil {
		return Band{}, err
	}
	n := len(fr.Walks)
	if n != len(b.Orig.Segments) {
		return Band{}, fmt.Errorf(`%w: loop network band %d's loop coalesces two recorded walks`, decaderr.ErrUnsupported, bi)
	}
	contour := f.RegionLoop(b.Loop).Segments
	wallSeg, arcSeg := capWalks(fr, r)
	e := btopo.Embeds[b.Face]
	sideZ, sideDelta := b.SideLevel(f)
	layout := &partialband.PartialBandLayout{ArcCols: map[int][]int{}}
	net := &network{sideCanon: map[int][3]float64{}, arc: map[int][]int{}, capWalk: wallSeg}
	walkCols := make([][2]int, n)
	walkColumns, walkSag := make([][]int, n), make([]float64, n)
	cut := func(k int) bool {
		c := b.CornerRole(k)
		return c == breprecord.CornerSphere || c == breprecord.CornerSphereEnd
	}
	for i, w := range fr.Walks {
		walkCols[i] = [2]int{-1, -1}
		if b.WalkRole(i) != breprecord.WalkOwn {
			continue
		}
		if wallSeg[i] < 0 || wallSeg[i] >= len(contour) {
			return Band{}, fmt.Errorf(`%w: loop network band %d's walk %d has no cap contour segment the tessellator chords`, decaderr.ErrUnsupported, bi, i)
		}
		capView, err := walkOf(contour[wallSeg[i]])
		if err != nil {
			return Band{}, err
		}
		if w.IsCircular() {
			cols, sag, samples, err := net.circularColumns(bp, btopo, bi, i, w, b.Orig.Segments[i], contour[wallSeg[i]], capView, sideZ, chord, layout)
			if err != nil {
				return Band{}, err
			}
			walkCols[i] = [2]int{cols[0], cols[len(cols)-1]}
			walkColumns[i], walkSag[i] = cols, sag
			// The cap contour's arc on F takes these cap samples
			// (OpenPolys reads ArcCols' cap ring).
			layout.ArcCols[wallSeg[i]] = cols
			if samples != nil {
				net.imposed = append(net.imposed, *samples)
			}
			layout.Walks = append(layout.Walks, partialband.PartialBandWalk{Index: i, Cols: cols, Sag: sag})
			continue
		}
		tu, tv := w.EndU-w.StartU, w.EndV-w.StartV
		l := math.Hypot(tu, tv)
		tu, tv = tu/l, tv/l
		start := sectionrecord.Point2{U: w.StartU, V: w.StartV}
		end := sectionrecord.Point2{U: w.EndU, V: w.EndV}
		// Each product is rounded on its own, so arm64 cannot fuse it.
		if cut(i) {
			start = sectionrecord.Point2{U: w.StartU + float64(r*tu), V: w.StartV + float64(r*tv)}
		}
		if cut((i + 1) % n) {
			end = sectionrecord.Point2{U: w.EndU - float64(r*tu), V: w.EndV - float64(r*tv)}
		}
		c0, c1 := len(layout.Columns), len(layout.Columns)+1
		layout.Columns = append(layout.Columns,
			partialband.PartialBandColumn{Side: start, Cap: sectionrecord.Point2{U: capView.StartU, V: capView.StartV}},
			partialband.PartialBandColumn{Side: end, Cap: sectionrecord.Point2{U: capView.EndU, V: capView.EndV}})
		walkCols[i] = [2]int{c0, c1}
		walkColumns[i] = []int{c0, c1}
		layout.Walks = append(layout.Walks, partialband.PartialBandWalk{Index: i, Cols: []int{c0, c1}})
		// A walk beside a touched face runs along that face's cap contour:
		// its side samples are that contour's recorded corners.
		if _, ok, err := bp.SideKey(btopo.Embeds, bi, i, walkOf); err != nil {
			return Band{}, err
		} else if !ok {
			corners, guestDelta, err := guestCorners(ctx, bp, btopo, bi, i, walkOf, work)
			if err != nil {
				return Band{}, err
			}
			for j, col := range [2]int{c0, c1} {
				want := e.Canon(layout.Columns[col].Side.U, layout.Columns[col].Side.V, sideZ)
				got := corners[0]
				if dist(corners[1], want) < dist(corners[0], want) {
					got = corners[1]
				}
				if dist(got, want) > 1e-6 {
					return Band{}, fmt.Errorf(`%w: loop network band %d's walk %d does not end on the touched face's cap contour corner %d`, decaderr.ErrUnsupported, bi, i, j)
				}
				local := e.Local(got)
				layout.Columns[col].Side = sectionrecord.Point2{U: local[0], V: local[1]}
				// The corner is the guest face's cap contour corner, within
				// that face's section and level displacements.
				layout.Columns[col].SideBound = proofbound.WalkEndBound{U: guestDelta, V: guestDelta}
				net.sideCanon[col] = got
			}
		}
	}
	junctions := junctionCount(r, chord)
	for i := range n {
		if walkCols[i][0] < 0 {
			continue
		}
		cols := walkCols[i]
		patch := len(layout.PatchSag)
		for j := range len(walkColumns[i]) - 1 {
			layout.Cells = append(layout.Cells, tessellation.FilletCell{C0: walkColumns[i][j], C1: walkColumns[i][j+1], Patch: patch})
		}
		layout.PatchSag = append(layout.PatchSag, walkSag[i])
		k := (i + 1) % n
		switch {
		case b.CornerRole(k) == breprecord.CornerSphere:
			if walkCols[k][0] < 0 {
				return Band{}, fmt.Errorf(`%w: loop network band %d's sphere corner %d has no leaving walk`, decaderr.ErrUnsupported, bi, k)
			}
			ji := -1
			for jj, j := range bp.Junctions {
				if j.Kind == breprecord.JunctionSphere && j.Side.Band == bi && j.Side.Corner == k {
					ji = jj
				}
			}
			if ji < 0 {
				return Band{}, fmt.Errorf(`%w: loop network band %d's sphere corner %d has no junction`, decaderr.ErrUnsupported, bi, k)
			}
			pole := layout.Columns[cols[1]].Cap
			from, to := layout.Columns[cols[1]].Side, layout.Columns[walkCols[k][0]].Side
			// Each product is rounded on its own (an explicit float64
			// conversion), as in tessellation.CircularStation, so no target
			// that fuses a multiply-add (arm64, amd64 at GOAMD64=v3) rounds
			// these stations differently from one that does not.
			fu, fv, tu, tv := from.U-pole.U, from.V-pole.V, to.U-pole.U, to.V-pole.V
			a0 := math.Atan2(fv, fu)
			sweep := math.Atan2(float64(fu*tv)-float64(fv*tu), float64(fu*tu)+float64(fv*tv))
			arc := []int{cols[1]}
			for j := 1; j < junctions; j++ {
				theta := a0 + sweep*float64(j)/float64(junctions)
				arc = append(arc, len(layout.Columns))
				layout.Columns = append(layout.Columns, partialband.PartialBandColumn{
					Side: sectionrecord.Point2{U: pole.U + float64(r*math.Cos(theta)), V: pole.V + float64(r*math.Sin(theta))},
					Cap:  pole,
					// The station's held point lies within its rounding of the
					// arc, and the arc's centre, the cap contour foot, within
					// F's section displacement of the denoted centre.
					SideBound: arcStationBound(pole, r, f.Delta, b.Setback.DcDelta),
				})
			}
			arc = append(arc, walkCols[k][0])
			net.arc[ji] = arc
			patch := len(layout.PatchSag)
			for j := range len(arc) - 1 {
				layout.Cells = append(layout.Cells, tessellation.FilletCell{C0: arc[j], C1: arc[j+1], Patch: patch})
			}
			layout.PatchSag = append(layout.PatchSag, tessellation.ChordSagitta(r, math.Pi/2, junctions))
		case fr.Loop.Corners[k] == filletband.Reflex:
			if walkCols[k][0] < 0 || arcSeg[k] < 0 || arcSeg[k] >= len(contour) {
				return Band{}, fmt.Errorf(`%w: loop network band %d's reflex corner %d has no connector`, decaderr.ErrUnsupported, bi, k)
			}
			segment := contour[arcSeg[k]]
			arcWalk, err := walkOf(segment)
			if err != nil {
				return Band{}, err
			}
			count, sag, err := tessellation.ChordCount(arcWalk, chord/2, 1)
			if err != nil {
				return Band{}, err
			}
			corner := fr.Walks[k]
			conn := []int{cols[1]}
			for j := 1; j < count; j++ {
				point := tessellation.CircularStation(arcWalk, j, count)
				conn = append(conn, len(layout.Columns))
				layout.Columns = append(layout.Columns, partialband.PartialBandColumn{
					Side: sectionrecord.Point2{U: corner.StartU, V: corner.StartV}, Cap: point,
					CapBound: stationbound.ChordStationBound(segment, j, count, point.U, point.V)})
			}
			conn = append(conn, walkCols[k][0])
			layout.ArcCols[arcSeg[k]] = conn
			patch := len(layout.PatchSag)
			for j := range len(conn) - 1 {
				layout.Cells = append(layout.Cells, tessellation.FilletCell{C0: conn[j], C1: conn[j+1], Patch: patch})
			}
			layout.PatchSag = append(layout.PatchSag, sag)
		}
	}
	rings := tessellation.FilletRingCount(b.Setback.AxialUpper(), chord)
	for ji, j := range bp.Junctions {
		if j.Kind != breprecord.JunctionSphere || j.End.Band != bi {
			continue
		}
		col := walkCols[j.End.Walk][j.End.End]
		if col < 0 {
			return Band{}, fmt.Errorf(`%w: loop network band %d's third edge has no column`, decaderr.ErrUnsupported, bi)
		}
		net.shares = append(net.shares, networkShare{col: col, junction: ji})
		rings = junctions
	}
	return Band{band: b, face: f, cbp: b.TessView(f, bp.Xform), start: b.MatSign(f) > 0,
		sideZ: sideZ, sideDelta: sideDelta, partial: layout, network: net,
		fillet: &brepfilletmesh.Rings{Count: rings}}, nil
}

// arcStationBound bounds a junction station's distance from the denoted arc
// per coordinate: the pole plus r times a math.Cos or math.Sin at an angle
// computed from two math.Atan2 readings, so the angle, the trigonometric
// value, the product and the sum each round, every term charged generously
// at r·2⁻⁴⁹ and |pole|·2⁻⁵², beside the pole's own displacement delta and the
// radius's conversion bound rDelta, which moves the denoted arc in F's plane.
func arcStationBound(pole sectionrecord.Point2, r, delta, rDelta float64) proofbound.WalkEndBound {
	u := proofbound.AbsSumUpper(math.Abs(r)*0x1p-49, math.Abs(pole.U)*0x1p-52, delta, rDelta)
	v := proofbound.AbsSumUpper(math.Abs(r)*0x1p-49, math.Abs(pole.V)*0x1p-52, delta, rDelta)
	return proofbound.WalkEndBound{U: u, V: v}
}

// dist is the distance between two reference-coordinate points, read only
// to identify which recorded corner is which.
func dist(a, b [3]float64) float64 {
	return r3.NewVec(a[0], a[1], a[2]).Sub(r3.NewVec(b[0], b[1], b[2])).Len()
}

// guestCorners are the reference coordinates of the two cap contour corners
// of the guest walk on the same edge as band bi's walk i, the touched face's
// recorded cap contour segment for that walk, beside that face's section and
// level displacements.
func guestCorners(ctx context.Context, bp breprecord.Payload, btopo *breprecord.Topology, bi, i int,
	walkOf func(sectionrecord.CurveSegment) (survey2d.SegmentWalk, error), work *freeform.FreeformWork) ([2][3]float64, float64, error) {
	b := bp.LoopBands[bi]
	w, err := walkOf(b.Orig.Segments[i])
	if err != nil {
		return [2][3]float64{}, 0, err
	}
	own, _ := brepgeom.CurveKey(btopo.Embeds[b.Face], w, bp.Faces[b.Face].Z0)
	for gi, g := range bp.LoopBands {
		if gi == bi {
			continue
		}
		for j := range g.Walks {
			if g.WalkRole(j) != breprecord.WalkGuest {
				continue
			}
			gw, err := walkOf(g.Orig.Segments[j])
			if err != nil {
				return [2][3]float64{}, 0, err
			}
			gf := bp.Faces[g.Face]
			if key, _ := brepgeom.CurveKey(btopo.Embeds[g.Face], gw, gf.Z0); key != own {
				continue
			}
			fr, err := breprecord.FilletLoopOf(proofbound.NewWorkBudget(ctx), g.Orig, g.Setback.Dc, g.Setback.DcDelta, gf.Role, work)
			if err != nil {
				return [2][3]float64{}, 0, err
			}
			wall, _ := capWalks(fr, g.Setback.Dc)
			contour := gf.RegionLoop(g.Loop).Segments
			if wall[j] < 0 || wall[j] >= len(contour) {
				return [2][3]float64{}, 0, fmt.Errorf(`%w: loop network band %d's guest walk %d has no cap contour segment`, decaderr.ErrUnsupported, gi, j)
			}
			cw, err := walkOf(contour[wall[j]])
			if err != nil {
				return [2][3]float64{}, 0, err
			}
			ge := btopo.Embeds[g.Face]
			return [2][3]float64{ge.Canon(cw.StartU, cw.StartV, gf.Z0), ge.Canon(cw.EndU, cw.EndV, gf.Z0)},
				proofbound.AbsSumUpper(gf.Delta, gf.Z0Delta), nil
		}
	}
	return [2][3]float64{}, 0, fmt.Errorf(`%w: loop network band %d's walk %d has no guest walk on its edge`, decaderr.ErrUnsupported, bi, i)
}

// placeNetworkRings places a network band's interior rings: each sphere end
// column takes the owning band's junction stations, in order from its side
// sample to its cap sample, and every other column is interpolated.
func (bc *Band) placeNetworkRings(bands []Band, e brepgeom.Embed,
	addVertex func([3]float64, proofbound.WalkEndBound) int) error {
	preset := map[int][]int{}
	n := bc.fillet.Count
	for _, share := range bc.network.shares {
		owner := -1
		for oi := range bands {
			if bands[oi].network != nil {
				if _, ok := bands[oi].network.arc[share.junction]; ok {
					owner = oi
				}
			}
		}
		if owner < 0 || bands[owner].sideV == nil {
			return fmt.Errorf(`%w: a loop network junction's owning band is not placed before its sphere end band`, decaderr.ErrUnsupported)
		}
		arc := bands[owner].network.arc[share.junction]
		if len(arc) != n+1 {
			return fmt.Errorf(`%w: a loop network junction holds %d stations for %d rings`, decaderr.ErrUnsupported, len(arc), n+1)
		}
		stations := make([]int, n+1)
		for k, col := range arc {
			stations[k] = bands[owner].sideV[col]
		}
		side, capV := bc.sideV[share.col], bc.capV[share.col]
		switch {
		case stations[0] == side && stations[n] == capV:
		case stations[n] == side && stations[0] == capV:
			for k := range stations {
				stations[k] = bands[owner].sideV[arc[n-k]]
			}
		default:
			return fmt.Errorf(`%w: a loop network junction's ends are not its sphere end column's side and cap samples`, decaderr.ErrUnsupported)
		}
		preset[share.col] = stations
	}
	return bc.fillet.PlacePartialPreset(bc.filletInput(), bc.partial, e, addVertex, preset)
}

// circularColumns lays out circular walk i of band bi: count + 1 columns, a
// side sample on the walk's circle at the side level and a cap sample on the
// concentric cap contour arc at the same fraction of their sweeps, each end
// the recorded walk's or cap segment's own end. A junction walk (the earlier
// band's terminal arc, Part V §7) takes the earlier band's ring count, since
// its side samples are that band's moved terminal column; any other walk
// takes the side walk's chord count, the count a partial band's LF9 side
// takes, and imposes its side samples on a swept wall beside it.
func (net *network) circularColumns(bp breprecord.Payload, btopo *breprecord.Topology, bi, i int, w survey2d.SideWalk,
	sideSeg, capSeg sectionrecord.CurveSegment, capView survey2d.SegmentWalk, sideZ, chord float64,
	layout *partialband.PartialBandLayout) ([]int, float64, *imposedWall, error) {
	if !capView.IsCircular() || capView.Closed || w.Closed {
		return nil, 0, nil, fmt.Errorf(`%w: loop network band %d's circular walk %d has no open concentric cap arc`, decaderr.ErrUnsupported, bi, i)
	}
	share := -1
	terminal := -1
	for _, j := range bp.Junctions {
		if j.Kind == breprecord.JunctionTerminal && j.Side.Band == bi && j.Side.Walk == i {
			share, terminal = j.End.Band, j.End.Terminal
		}
	}
	var count int
	if share >= 0 {
		count = tessellation.FilletRingCount(bp.LoopBands[share].Setback.AxialUpper(), chord)
	} else {
		var err error
		count, _, err = tessellation.ChordCount(w.SegmentWalk, chord, tessellation.ChordWalkMin(w.SegmentWalk))
		if err != nil {
			return nil, 0, nil, err
		}
	}
	sweep := math.Abs(w.Th1 - w.Th0)
	sag := math.Max(tessellation.ChordSagitta(w.Radius, sweep, count), tessellation.ChordSagitta(capView.Radius, sweep, count))
	cols := make([]int, count+1)
	sidePts := make([]sectionrecord.Point2, count+1)
	sideBounds := make([]proofbound.WalkEndBound, count+1)
	for j := range cols {
		var side, capP sectionrecord.Point2
		var sb, cb proofbound.WalkEndBound
		switch j {
		default:
			side, capP = tessellation.CircularStation(w.SegmentWalk, j, count), tessellation.CircularStation(capView, j, count)
			sb = stationbound.ChordStationBound(sideSeg, j, count, side.U, side.V)
			cb = stationbound.ChordStationBound(capSeg, j, count, capP.U, capP.V)
		case 0:
			side, capP = sectionrecord.Point2{U: w.StartU, V: w.StartV}, sectionrecord.Point2{U: capView.StartU, V: capView.StartV}
			sb, cb = boundarywalk.DenotedStartBound(sideSeg, w.SegmentWalk), boundarywalk.DenotedStartBound(capSeg, capView)
		case count:
			side, capP = sectionrecord.Point2{U: w.EndU, V: w.EndV}, sectionrecord.Point2{U: capView.EndU, V: capView.EndV}
			sb, cb = boundarywalk.DenotedEndBound(sideSeg, w.SegmentWalk), boundarywalk.DenotedEndBound(capSeg, capView)
		}
		cols[j] = len(layout.Columns)
		layout.Columns = append(layout.Columns, partialband.PartialBandColumn{Side: side, Cap: capP, SideBound: sb, CapBound: cb})
		sidePts[j], sideBounds[j] = side, sb
	}
	if share >= 0 {
		net.sideShares = append(net.sideShares, sideShare{cols: cols, band: share, col: terminal})
		return cols, sag, nil, nil
	}
	// The swept wall beside the walk takes these side samples as its rim's
	// (tessellation.ImposeBandWall), as a full band's wall does.
	walkOf := func(seg sectionrecord.CurveSegment) (survey2d.SegmentWalk, error) {
		return boundarywalk.WalkOf(seg, nil)
	}
	key, ok, err := bp.SideKey(btopo.Embeds, bi, i, walkOf)
	if err != nil || !ok {
		return cols, sag, nil, err
	}
	for _, ui := range btopo.Open {
		u := btopo.Uses[ui]
		if u.Key != key || !brepgeom.IsRim(u.Part) {
			continue
		}
		b := bp.LoopBands[bi]
		wall := bp.Faces[u.Face]
		samples, err := tessellation.ImposeBandWall[*topo.Face](tessellation.BandWallInput{
			FaceEmbed: btopo.Embeds[b.Face], WallEmbed: btopo.Embeds[u.Face],
			WallSegment: wall.Wall, WallWalk: btopo.Walls[u.Face],
			WalkIndex: 0, SideLevel: sideZ, WallHeight: wall.Z1 - wall.Z0,
			Counts: []int{count, 0}, SideStarts: []int{0, count}, SidePoints: sidePts,
			SideBounds: sideBounds, SideSag: []float64{tessellation.ChordSagitta(w.Radius, sweep, count), 0},
		})
		if err != nil {
			return nil, 0, nil, fmt.Errorf("loop network band %d: %w", bi, err)
		}
		return cols, sag, &imposedWall{face: u.Face, samples: samples}, nil
	}
	return cols, sag, nil, nil
}

// shiftTerminals moves a partial band's terminal columns that a later loop
// fillet moved into the body (agent-docs/modify-design.md Part V §7): the
// side sample moves the shift along its walk, exactly, since the walk is
// straight along an axis; the cap sample is already the trimmed cap contour's
// end. Each such column is recorded for the later band's junction walk.
func (bc *Band) shiftTerminals(bp breprecord.Payload, btopo *breprecord.Topology) error {
	b := bc.band
	for k, t := range b.Terminals {
		if !(t.Shift > 0) {
			continue
		}
		line, ok := b.Orig.Segments[t.Walk].(sectionrecord.LineSeg)
		if !ok {
			return fmt.Errorf(`%w: a shifted terminal's walk is not straight`, decaderr.ErrUnsupported)
		}
		e, f := btopo.Embeds[b.Face], bp.Faces[b.Face]
		tf, te := bp.Faces[t.Face], btopo.Embeds[t.Face]
		atStart := te.Local(e.Canon(line.Start.U, line.Start.V, f.Z0))[2] == tf.Z0
		if !atStart && te.Local(e.Canon(line.End.U, line.End.V, f.Z0))[2] != tf.Z0 {
			return fmt.Errorf(`%w: a shifted terminal lies at neither end of its walk`, decaderr.ErrUnsupported)
		}
		du, dv := line.End.U-line.Start.U, line.End.V-line.Start.V
		su, sv := math.Copysign(nonZero(du), du), math.Copysign(nonZero(dv), dv)
		for _, walk := range bc.partial.Walks {
			if walk.Index != t.Walk {
				continue
			}
			col := walk.Cols[len(walk.Cols)-1]
			step := -t.Shift
			if atStart {
				col, step = walk.Cols[0], t.Shift
			}
			side := &bc.partial.Columns[col].Side
			side.U, side.V = side.U+su*step, side.V+sv*step
			if bc.terminalCols == nil {
				bc.terminalCols = map[int]int{}
			}
			bc.terminalCols[k] = col
		}
		if _, ok := bc.terminalCols[k]; !ok {
			return fmt.Errorf(`%w: a shifted terminal's walk has no column`, decaderr.ErrUnsupported)
		}
	}
	return nil
}

// nonZero is 1 for a nonzero x and 0 for zero.
func nonZero(x float64) float64 {
	if x == 0 {
		return 0
	}
	return 1
}

// sideOverride gives each junction walk's side samples the ring vertices of
// the earlier band's moved terminal column, side first: the junction is one
// set of mesh vertices (Part V §7). The earlier band is placed first; its
// column's ring count is the walk's sample count. The column runs from its
// side sample to its cap sample, and the walk from its start, so the order
// is read from which of the column's ends lies nearer the walk's start (an
// identification only; both ends are recorded vertices).
func (net *network) sideOverride(bands []Band, layout *partialband.PartialBandLayout, e brepgeom.Embed, sideZ float64,
	btopo *breprecord.Topology) (map[int]int, error) {
	out := map[int]int{}
	for _, share := range net.sideShares {
		eb := &bands[share.band]
		col, ok := eb.terminalCols[share.col]
		if !ok || eb.fillet == nil || len(eb.fillet.RingV) != len(share.cols) {
			return nil, fmt.Errorf(`%w: a terminal junction's samples do not match the earlier band's rings`, decaderr.ErrUnsupported)
		}
		n := len(share.cols) - 1
		ee := btopo.Embeds[eb.band.Face]
		sidePt := eb.partial.Columns[col].Side
		capPt := eb.partial.Columns[col].Cap
		sideEnd := ee.Canon(sidePt.U, sidePt.V, eb.sideZ)
		capEnd := ee.Canon(capPt.U, capPt.V, eb.face.Z0)
		start := layout.Columns[share.cols[0]].Side
		at := e.Canon(start.U, start.V, sideZ)
		fromSide := dist(at, sideEnd) <= dist(at, capEnd)
		for j, c := range share.cols {
			k := j
			if !fromSide {
				k = n - j
			}
			out[c] = eb.fillet.RingV[k][col]
		}
	}
	return out, nil
}
