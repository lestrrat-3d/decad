// Package brepbandmesh is the brep tessellator (agent-docs/prism-boolean-design.md Part G
// §4.4): Tessellate meshes a brep body's walls and planar faces, audits the
// mesh and sums its occupied-volume proof. The rest of the package reads a
// route L body's bands (agent-docs/modify-design.md Part G Table DG's DG3). Each
// band is chorded as the cap-loop chamfer chords its own loop
// (internal/capblend): ONE count per wall walk of the receiver's loop, shared
// by the cap contour on the loop's face, the band's patch and the side contour
// — the rim at the side level of the wall beside the loop
// (agent-docs/tessellation-reach-design.md §7). The count is imposed on that wall as
// its sample points, so the wall's rim at the side level and the band's side
// ring are the same mesh vertices, and capblend.EmitBand writes the band's
// strip and its departure terms.
package brepbandmesh

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepfilletmesh"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/partialband"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Band is one band's chording: the cap-blend loop record capblend.ChordLoop
// resolves over the receiver's loop in F's frame, the topology use of each
// side-contour piece, and the mesh vertices of both rings once placed.
type Band struct {
	band        breprecord.LoopBand
	face        breprecord.Face
	cbp         capblend.Payload
	lm          capblend.LoopMesh
	start       bool
	bossShell   bool
	pocketShell bool
	// sideZ and sideDelta are the side level and its displacement.
	sideZ, sideDelta float64
	// sideUse is walk i's side-contour use (topology.open).
	sideUse []int
	// sideV and capV are the mesh vertices of the side ring at the side level
	// and of the cap contour ring at F's level.
	sideV, capV []int
	// seamV holds the seam vertices of a chamfer band's trimmed wall strips.
	seamV []int
	// fillet holds a fillet band's interior rings (internal/brepfilletmesh/),
	// nil for a chamfer band.
	fillet  *brepfilletmesh.Rings
	partial *partialband.PartialBandLayout
	// network is a loop network band's layout beyond its columns
	// (network.go), nil for every other band.
	network *network
	// terminalCols maps a partial band's shifted terminal to its column,
	// whose rings a later band's side samples take (Part V §7).
	terminalCols map[int]int
	// curved marks LF8 seams at the start of each walk. Their interior ring
	// positions follow offset-carrier intersections instead of affine ends.
	curved []bool
	// near is the local reach of each corner (filletband.Loop.LocalReach),
	// nil when the band has no LF5′ corner and no radial step
	// (agent-docs/modify-design.md Part L §5.7).
	near []float64
}

func (bc *Band) filletInput() brepfilletmesh.Input {
	return brepfilletmesh.Input{
		Band: bc.band, Face: bc.face, Payload: bc.cbp, Loop: &bc.lm,
		Start: bc.start, SideZ: bc.sideZ, SideDelta: bc.sideDelta, SideV: bc.sideV, CapV: bc.capV,
		Curved: bc.curved, Near: bc.near, RootAxis: bc.bossShell,
	}
}

// Chord chords every band of the record and imposes each wall walk's count
// on the face beside it. The result maps a swept face's index to the samples
// its wall must take. Two whole-loop bands that reach one wall both take the
// larger count (chordFullBands), and the later one takes the earlier one's
// points there. Any other two must agree by themselves, or
// the body refuses. A fillet band adds its interior ring count
// (agent-docs/modify-design.md Part L §7.1). A boss shell appends one band for each
// boss after the record's own bands, and a pocket shell appends one.
func Chord(ctx context.Context, bp breprecord.Payload, btopo *breprecord.Topology, chord float64) ([]Band, map[int]tessellation.ChordSamples[*topo.Face], error) {
	return chordBands(ctx, bp, btopo, chord, false)
}

// stripBands chords the record again with capblend.StripLoop's strips on its
// whole-loop chamfer bands. It answers false, and the caller's bands stand, when
// no band takes strips, when the bands then disagree on a shared wall, or when a
// band could charge more than it does in bands.
func stripBands(ctx context.Context, in meshInput, bands []Band) ([]Band, map[int]tessellation.ChordSamples[*topo.Face], bool) {
	whole := func(bi int) bool {
		b := &bands[bi]
		return bi < len(in.bp.LoopBands) && b.fillet == nil && b.partial == nil && b.network == nil
	}
	wanted := false
	for bi := range bands {
		wanted = wanted || whole(bi) && capblend.WantsStrips(bands[bi].cbp, &bands[bi].lm, in.budget)
	}
	if !wanted {
		return nil, nil, false
	}
	strips, imposed, err := chordBands(ctx, in.bp, in.btopo, in.budget, true)
	if err != nil || len(strips) != len(bands) {
		return nil, nil, false
	}
	changed := false
	for bi := range bands {
		if !whole(bi) {
			continue
		}
		b, lm := &bands[bi], &strips[bi].lm
		switch {
		case lm.HasStrips():
			// The band may share a wall whose count another band raised, so it is
			// held to b again rather than to the loop it was tried on.
			if !capblend.StripsTighter(b.cbp, &b.lm, lm) {
				return nil, nil, false
			}
			changed = true
		case !slices.Equal(b.lm.Count, lm.Count):
			return nil, nil, false // more index-paired cells can cost more area slack
		}
	}
	return strips, imposed, changed
}

// chordBands is Chord, with trimmed wall strips where strips is set.
func chordBands(ctx context.Context, bp breprecord.Payload, btopo *breprecord.Topology, chord float64, strips bool) ([]Band, map[int]tessellation.ChordSamples[*topo.Face], error) {
	if len(bp.LoopBands) == 0 && bp.BossShell == nil && bp.PocketShell == nil {
		return nil, nil, nil
	}
	junctionBand := map[int]struct{}{}
	for _, j := range bp.Junctions {
		if j.Kind == breprecord.JunctionTerminal {
			junctionBand[j.Side.Band] = struct{}{}
		}
	}
	openAt := map[brepgeom.EdgeKey]int{}
	for _, ui := range btopo.Open {
		openAt[btopo.Uses[ui].Key] = ui
	}
	budget := proofbound.NewWorkBudget(ctx)
	work := freeform.NewFreeformWork()
	bands := make([]Band, len(bp.LoopBands))
	imposed := map[int]tessellation.ChordSamples[*topo.Face]{}
	networkWall := map[int]bool{}
	for bi, b := range bp.LoopBands {
		if err := b.Validate(bp, bi); err != nil {
			return nil, nil, err
		}
	}
	isNetwork := func(bi int) bool {
		_, ok := junctionBand[bi]
		return ok || bp.LoopBands[bi].Walks != nil
	}
	full, err := chordFullBands(ctx, budget, work, bp, btopo, openAt, isNetwork, chord, strips)
	if err != nil {
		return nil, nil, err
	}
	for bi, b := range bp.LoopBands {
		f := bp.Faces[b.Face]
		cbp := b.TessView(f, bp.Xform)
		if isNetwork(bi) {
			bc, err := chordNetwork(ctx, bp, btopo, bi, chord)
			if err != nil {
				return nil, nil, err
			}
			for _, w := range bc.network.imposed {
				if prior, ok := imposed[w.face]; ok {
					if len(prior.Samples) != len(w.samples.Samples) {
						return nil, nil, fmt.Errorf(`%w: two bands chord the wall of face %d at different counts`, decaderr.ErrUnsupported, w.face)
					}
					continue
				}
				imposed[w.face], networkWall[w.face] = w.samples, true
			}
			bands[bi] = bc
			continue
		}
		if b.Selected != nil {
			var bc Band
			var err error
			if b.Kind == breprecord.BandFillet {
				bc, err = chordPartialFillet(ctx, b, f, cbp, chord)
				if err == nil {
					err = bc.shiftTerminals(bp, btopo)
				}
			} else {
				bc, err = chordPartialChamfer(ctx, b, f, cbp, chord)
			}
			if err != nil {
				return nil, nil, err
			}
			if err := bc.sharePartialWalls(bp, btopo, openAt, imposed, networkWall, bi); err != nil {
				return nil, nil, err
			}
			bands[bi] = bc
			continue
		}
		lm := full[bi].lm
		sideZ, sideDelta := b.SideLevel(f)
		bc := Band{band: b, face: f, cbp: cbp, lm: lm, start: b.MatSign(f) > 0, sideZ: sideZ, sideDelta: sideDelta, sideUse: full[bi].sideUse}
		e := btopo.Embeds[b.Face]
		for i, ui := range bc.sideUse {
			u := btopo.Uses[ui]
			if !brepgeom.IsRim(u.Part) {
				continue
			}
			wallFace := bp.Faces[u.Face]
			wall := tessellation.BandWallInput{
				FaceEmbed: e, WallEmbed: btopo.Embeds[u.Face],
				WallSegment: wallFace.Wall, WallWalk: btopo.Walls[u.Face],
				WalkIndex: i, SideLevel: sideZ, WallHeight: wallFace.Z1 - wallFace.Z0,
				Counts: lm.Count, SideStarts: lm.SideStart, SidePoints: lm.SidePts,
				SideBounds: lm.SideBound, SideSag: lm.SideSag,
			}
			if err := shareWall(imposed, networkWall, u.Face, bi, wall); err != nil {
				return nil, nil, err
			}
		}
		if b.Kind == breprecord.BandFillet {
			across := full[bi].across
			bc.curved, bc.near = across.curved, across.near
			bc.fillet = &brepfilletmesh.Rings{Count: across.rings}
		}
		bands[bi] = bc
	}
	if bp.BossShell != nil {
		shell := bp.BossShell
		outers, inners := shell.Bosses()
		for i, outer := range outers {
			b := breprecord.LoopBand{Face: shell.LedgeFace, Loop: i, Orig: outer.Outer,
				Setback: capblend.Setback{Dc: shell.T, Ds: shell.T}, Sigma: 1, Kind: breprecord.BandFillet}
			region := inners[i]
			f := breprecord.Face{Frame: shell.Frame, Region: &region, Z0: shell.InterfaceZ, Z1: shell.InterfaceZ,
				Outward: false, Role: "bossShellBand"}
			cbp := b.TessView(f, bp.Xform)
			lm, err := capblend.ChordLoop(ctx, budget, cbp, 0, b.Orig, chord, work)
			if err != nil {
				return nil, nil, err
			}
			sideZ, sideDelta := b.SideLevel(f)
			// The root band's straight walks run from one root corner's miter
			// to the next in a single cell, so the cell twist, not the
			// sagitta, sets its ring count.
			rings, err := brepfilletmesh.TwistRingCount(&lm, b.Setback.AxialUpper(), chord)
			if err != nil {
				return nil, nil, err
			}
			bc := Band{band: b, face: f, cbp: cbp, lm: lm, start: false,
				sideZ: sideZ, sideDelta: sideDelta, bossShell: true,
				fillet: &brepfilletmesh.Rings{Count: rings}}
			if len(shell.Rounds) != 0 {
				// The upper cavity wall starts on the band's smaller circle.
				// Impose the band's count and stations on that wall so the
				// quarter torus and cylinder have one shared rim mesh.
				e := btopo.Embeds[shell.LedgeFace]
				seg := region.Outer.Segments[0]
				w, err := boundarywalk.WalkOf(seg, nil)
				if err != nil {
					return nil, nil, err
				}
				key, _ := brepgeom.CurveKey(e, w, shell.InterfaceZ)
				ui, ok := openAt[key]
				if !ok || !brepgeom.IsRim(btopo.Uses[ui].Part) {
					return nil, nil, fmt.Errorf(`%w: round boss shell cap ring has no cavity wall`, decaderr.ErrUnsupported)
				}
				face := btopo.Uses[ui].Face
				samples, err := tessellation.ImposeBandWall[*topo.Face](tessellation.BandWallInput{
					FaceEmbed: e, WallEmbed: btopo.Embeds[face],
					WallSegment: bp.Faces[face].Wall, WallWalk: btopo.Walls[face],
					WalkIndex: 0, SideLevel: shell.InterfaceZ,
					WallHeight: bp.Faces[face].Z1 - bp.Faces[face].Z0,
					Counts:     lm.Count, SideStarts: lm.SideStart,
					SidePoints: slices.Clone(lm.CapPts), SideBounds: lm.CapBound,
					SideSag: lm.CapSag,
				})
				if err != nil {
					return nil, nil, err
				}
				imposed[face] = samples
			}
			bands = append(bands, bc)
		}
	}
	if bp.PocketShell != nil {
		shell := bp.PocketShell
		bandChord := chord
		if shell.Round != nil {
			// The whole-circle torus adds azimuth, meridian, and cell-twist
			// departures to one patch bound. Give each part of that sum room
			// inside the caller's chord tolerance.
			bandChord = chord / 4
		}
		for _, site := range shell.Sites() {
			b := breprecord.LoopBand{Face: site.FloorFace, Loop: 0, Orig: site.Rounded.Outer,
				Setback: capblend.Setback{Dc: shell.T, Ds: shell.T}, Sigma: 1, Kind: breprecord.BandFillet}
			region := shell.CapProfile(site)
			f := breprecord.Face{Frame: shell.Frame, Region: &region, Z0: shell.LowerZ, Z1: shell.LowerZ,
				Outward: shell.CapOutward(), Role: "pocketShellBand"}
			cbp := b.TessView(f, bp.Xform)
			lm, err := capblend.ChordLoop(ctx, budget, cbp, 0, b.Orig, bandChord, work)
			if err != nil {
				return nil, nil, err
			}
			sideZ, sideDelta := b.SideLevel(f)
			bc := Band{band: b, face: f, cbp: cbp, lm: lm, start: b.MatSign(f) > 0,
				sideZ: sideZ, sideDelta: sideDelta, pocketShell: true,
				fillet: &brepfilletmesh.Rings{Count: tessellation.FilletRingCount(b.Setback.AxialUpper(), bandChord)}}
			e := btopo.Embeds[b.Face]
			for i, w := range lm.Walks {
				key, _ := brepgeom.CurveKey(e, w.SegmentWalk, sideZ)
				ui, ok := openAt[key]
				if !ok {
					return nil, nil, fmt.Errorf(`%w: blind-pocket shell side ring is not a boundary of the record`, decaderr.ErrUnsupported)
				}
				bc.sideUse = append(bc.sideUse, ui)
				u := btopo.Uses[ui]
				if !brepgeom.IsRim(u.Part) {
					continue
				}
				wallFace := bp.Faces[u.Face]
				samples, err := tessellation.ImposeBandWall[*topo.Face](tessellation.BandWallInput{
					FaceEmbed: e, WallEmbed: btopo.Embeds[u.Face],
					WallSegment: wallFace.Wall, WallWalk: btopo.Walls[u.Face],
					WalkIndex: i, SideLevel: sideZ, WallHeight: wallFace.Z1 - wallFace.Z0,
					Counts: lm.Count, SideStarts: lm.SideStart, SidePoints: slices.Clone(lm.SidePts),
					SideBounds: lm.SideBound, SideSag: lm.SideSag,
				})
				if err != nil {
					return nil, nil, fmt.Errorf("blind-pocket shell band: %w", err)
				}
				imposed[u.Face] = samples
			}
			bands = append(bands, bc)
		}
	}
	return bands, imposed, nil
}

// chordPartialChamfer uses one side/cap column at each end of a selected
// straight walk, and columns at equal angles on an arc's two rims. Every cell
// is flat: a strip's own plane, or two parallel chords of one cone.
func chordPartialChamfer(ctx context.Context, b breprecord.LoopBand, f breprecord.Face,
	cbp capblend.Payload, chord float64) (Band, error) {
	work := freeform.NewFreeformWork()
	side, err := capblend.OneLoopCornerLoop(proofbound.NewWorkBudget(ctx), b.Orig, work)
	if err != nil {
		return Band{}, err
	}
	partial, err := partialband.PartialFilletLayout(side.Walks, b.Orig.Segments,
		f.RegionLoop(b.Loop).Segments, b.Selected, b.CapWalk, b.CapArc,
		b.Setback.Dc, chord, work)
	if err != nil {
		return Band{}, err
	}
	sideZ, sideDelta := b.SideLevel(f)
	return Band{band: b, face: f, cbp: cbp, partial: partial,
		start: b.MatSign(f) > 0, sideZ: sideZ, sideDelta: sideDelta}, nil
}

// chordPartialFillet adapts the recorded band to its internal sample layout.
func chordPartialFillet(ctx context.Context, b breprecord.LoopBand, f breprecord.Face,
	cbp capblend.Payload, chord float64) (Band, error) {
	budget := proofbound.NewWorkBudget(ctx)
	work := freeform.NewFreeformWork()
	side, err := capblend.OneLoopCornerLoop(budget, b.Orig, work)
	if err != nil {
		return Band{}, err
	}
	contour := f.RegionLoop(b.Loop)
	partial, err := partialband.PartialFilletLayout(side.Walks, b.Orig.Segments,
		contour.Segments, b.Selected, b.CapWalk, b.CapArc, b.Setback.Dc, chord, work)
	if err != nil {
		return Band{}, err
	}
	sideZ, sideDelta := b.SideLevel(f)
	return Band{band: b, face: f, cbp: cbp, start: b.MatSign(f) > 0,
		sideZ: sideZ, sideDelta: sideDelta,
		fillet: &brepfilletmesh.Rings{Count: tessellation.FilletRingCount(b.Setback.AxialUpper(), chord)}, partial: partial}, nil
}

// sharePartialWalls imposes selected band bi's side samples on the wall beside each arc it walks, as a whole-loop band
// does. The band and the wall would otherwise compute one station two ways, which can differ in the last bit.
func (bc *Band) sharePartialWalls(bp breprecord.Payload, btopo *breprecord.Topology, openAt map[brepgeom.EdgeKey]int,
	imposed map[int]tessellation.ChordSamples[*topo.Face], networkWall map[int]bool, bi int) error {
	e := btopo.Embeds[bc.band.Face]
	for _, walk := range bc.partial.Walks {
		side, count := bc.partial.Side[walk.Index], len(walk.Cols)-1
		if count < 2 || !side.IsCircular() {
			continue // no station between the ends
		}
		key, _ := brepgeom.CurveKey(e, side.SegmentWalk, bc.sideZ)
		ui, ok := openAt[key]
		if !ok || !brepgeom.IsRim(btopo.Uses[ui].Part) {
			continue
		}
		points := make([]sectionrecord.Point2, count+1)
		bounds := make([]proofbound.WalkEndBound, count+1)
		for k, c := range walk.Cols {
			points[k], bounds[k] = bc.partial.Columns[c].Side, bc.partial.Columns[c].SideBound
		}
		face := btopo.Uses[ui].Face
		wall := bp.Faces[face]
		// The band's one walk is a ring of two: its stations, then its end.
		err := shareWall(imposed, networkWall, face, bi, tessellation.BandWallInput{
			FaceEmbed: e, WallEmbed: btopo.Embeds[face],
			WallSegment: wall.Wall, WallWalk: btopo.Walls[face],
			WalkIndex: 0, SideLevel: bc.sideZ, WallHeight: wall.Z1 - wall.Z0,
			Counts: []int{count, 0}, SideStarts: []int{0, count}, SidePoints: points, SideBounds: bounds,
			SideSag: []float64{tessellation.ChordSagitta(side.Radius, math.Abs(side.Th1-side.Th0), count), 0},
		})
		if err != nil {
			return err
		}
		for k, c := range walk.Cols {
			bc.partial.Columns[c].Side, bc.partial.Columns[c].SideBound = points[k], bounds[k]
		}
	}
	return nil
}

// shareWall imposes whole-loop band bi's side ring on the wall of face, or, where another whole-loop band imposed the wall
// first, gives band bi that band's points. A wall a network band imposed only has to agree on the count.
func shareWall(imposed map[int]tessellation.ChordSamples[*topo.Face], networkWall map[int]bool, face, bi int, wall tessellation.BandWallInput) error {
	samples, err := tessellation.ImposeBandWall[*topo.Face](wall)
	if err != nil {
		return fmt.Errorf("chamfer band %d: %w", bi, err)
	}
	prior, ok := imposed[face]
	switch {
	case !ok:
		imposed[face] = samples
	case len(prior.Samples) != len(samples.Samples):
		return fmt.Errorf(`%w: two chamfer bands chord the wall of face %d at different counts`, decaderr.ErrUnsupported, face)
	case !networkWall[face]:
		if err := tessellation.TakeBandWall(wall, prior); err != nil {
			return fmt.Errorf("chamfer band %d: %w", bi, err)
		}
	}
	return nil
}

// fullBand is one whole-loop band's chording and the topology use of each side-contour piece.
type fullBand struct {
	lm      capblend.LoopMesh
	sideUse []int
	across  filletAcross
}

// filletAcross is what a whole-loop fillet band settles before its loop is chorded: how many strips run across the edge, which
// corners are curved miters, and the loop's own reach. It is zero for a chamfer.
type filletAcross struct {
	rings  int
	curved []bool
	near   []float64
}

// filletAcrossOf reads band bi's filletAcross for one chord. A curved miter asks for more strips where it is long.
func filletAcrossOf(budget *proofbound.WorkBudget, work *freeform.FreeformWork, bi int, b breprecord.LoopBand, role string, chord float64) (filletAcross, error) {
	if b.Kind != breprecord.BandFillet {
		return filletAcross{}, nil
	}
	fr, err := breprecord.FilletLoopOf(budget, b.Orig, b.Setback.Dc, b.Setback.DcDelta, role, work)
	if err != nil {
		return filletAcross{}, err
	}
	rIv, err := filletband.RadiusInterval(b.Setback.Dc, b.RadiusDelta())
	if err != nil {
		return filletAcross{}, err
	}
	out := filletAcross{
		rings:  tessellation.FilletRingCount(b.Setback.AxialUpper(), chord),
		curved: make([]bool, len(fr.Walks)),
		near:   fr.Loop.LocalReach(rIv),
	}
	for k, class := range fr.Loop.Corners {
		if class != filletband.CurvedMiter {
			continue
		}
		out.curved[k] = true
		prev := fr.Walks[(k+len(fr.Walks)-1)%len(fr.Walks)]
		length, ok := filletband.CurvedMiterLength(prev, fr.Walks[k], b.Setback.AxialUpper())
		if !ok {
			return filletAcross{}, fmt.Errorf(`%w: fillet band %d's curved miter has no length enclosure`, decaderr.ErrUnsupported, bi)
		}
		needed := math.Ceil(2 * proofbound.RatFloatUp(length.Hi) / chord)
		if proofbound.IsNonFinite(needed) || needed > 4096 {
			return filletAcross{}, fmt.Errorf(`%w: fillet band %d's curved miter exceeds the mesh ring budget`, decaderr.ErrUnsupported, bi)
		}
		out.rings = max(out.rings, int(needed))
	}
	return out, nil
}

// chordFullBands chords the record's whole-loop bands, by their index. Two of them may reach one wall, as a pocket's mouth
// and its floor do at each rounded corner, and their arcs on the flat faces differ in radius, so they may ask for different
// counts. The wall then takes the larger count, and a band that asked for less is chorded again with it. A wall's count
// changes no other wall of the band, so once is enough (agent-docs/modify-design.md Part L §7.1).
func chordFullBands(ctx context.Context, budget *proofbound.WorkBudget, work *freeform.FreeformWork, bp breprecord.Payload, btopo *breprecord.Topology,
	openAt map[brepgeom.EdgeKey]int, isNetwork func(int) bool, chord float64, strips bool) (map[int]fullBand, error) {
	full := map[int]fullBand{}
	chordBand := func(b breprecord.LoopBand, rings int, least []int) (capblend.LoopMesh, error) {
		cbp := b.TessView(bp.Faces[b.Face], bp.Xform)
		lm, err := chordFullBand(ctx, budget, work, bp, b, cbp, chord, rings, least)
		if err == nil && strips {
			if fine, ok := capblend.StripLoop(ctx, cbp, &lm, chord); ok {
				return fine, nil
			}
		}
		return lm, err
	}
	most := map[int]int{} // the largest count asked of each wall face
	for bi, b := range bp.LoopBands {
		if b.Selected != nil || isNetwork(bi) {
			continue
		}
		f := bp.Faces[b.Face]
		across, err := filletAcrossOf(budget, work, bi, b, f.Role, chord)
		if err != nil {
			return nil, err
		}
		lm, err := chordBand(b, across.rings, nil)
		if err != nil {
			return nil, err
		}
		band := fullBand{lm: lm, sideUse: make([]int, len(lm.Walks)), across: across}
		sideZ, _ := b.SideLevel(f)
		for i, w := range lm.Walks {
			key, _ := brepgeom.CurveKey(btopo.Embeds[b.Face], w.SegmentWalk, sideZ)
			ui, ok := openAt[key]
			if !ok {
				return nil, fmt.Errorf(`%w: chamfer band %d's side contour is not a boundary of the record`, decaderr.ErrUnsupported, bi)
			}
			band.sideUse[i] = ui
			if u := btopo.Uses[ui]; brepgeom.IsRim(u.Part) {
				most[u.Face] = max(most[u.Face], lm.Count[i])
			}
		}
		full[bi] = band
	}
	for bi, b := range bp.LoopBands {
		band, ok := full[bi]
		if !ok {
			continue
		}
		least, short := slices.Clone(band.lm.Count), false
		for i, ui := range band.sideUse {
			if u := btopo.Uses[ui]; brepgeom.IsRim(u.Part) && most[u.Face] > least[i] {
				least[i], short = most[u.Face], true
			}
		}
		if !short {
			continue
		}
		var err error
		if band.lm, err = chordBand(b, band.across.rings, least); err != nil {
			return nil, err
		}
		full[bi] = band
	}
	return full, nil
}

// chordFullBand chords one whole-loop band. A fillet's patch strays across the edge and along the loop, so where the whole
// chord along the loop would add up to more than the chord, the loop gets what the strips across the edge leave of it. A band
// that fits as it is keeps its samples. So does one that would pass the station limit, and one on a record with a band of
// another kind, which chooses its counts alone and may share a wall with this one.
func chordFullBand(ctx context.Context, budget *proofbound.WorkBudget, work *freeform.FreeformWork, bp breprecord.Payload, b breprecord.LoopBand, cbp capblend.Payload, chord float64, rings int, least []int) (capblend.LoopMesh, error) {
	lm, err := capblend.ChordLoopAtLeast(ctx, budget, cbp, 0, b.Orig, chord, least, work)
	if err != nil || b.Kind != breprecord.BandFillet || !onlyWholeLoops(bp) {
		return lm, err
	}
	rest := math.Nextafter(chord-brepfilletmesh.MeridianSagitta(b.Setback.AxialUpper(), rings), math.Inf(-1))
	if !(rest > 0) || loopSagitta(&lm) <= rest {
		return lm, nil
	}
	finer, err := capblend.ChordLoopAtLeast(ctx, budget, cbp, 0, b.Orig, rest, least, work)
	if errors.Is(err, freeform.ErrTooManyChords) {
		return lm, nil
	}
	return finer, err
}

// loopSagitta is the largest sagitta a fillet patch of the loop is charged along the loop.
func loopSagitta(lm *capblend.LoopMesh) float64 {
	most := 0.0
	for i, w := range lm.Walks {
		if w.IsCircular() {
			most = max(most, lm.SideSag[i], lm.CapSag[i])
		}
		if lm.Joins != nil && lm.Joins[i].Arc {
			most = max(most, lm.ArcSag[i])
		}
	}
	return most
}

// onlyWholeLoops reports that every band of the record is a whole-loop band, so that chordFullBands settles every count two
// of them share.
func onlyWholeLoops(bp breprecord.Payload) bool {
	return bp.PocketShell == nil && bp.BossShell == nil &&
		!slices.ContainsFunc(bp.LoopBands, func(b breprecord.LoopBand) bool { return b.Selected != nil || b.Walks != nil }) &&
		!slices.ContainsFunc(bp.Junctions, func(j breprecord.BandJunction) bool { return j.Kind == breprecord.JunctionTerminal })
}
