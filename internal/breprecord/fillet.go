package breprecord

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismextent"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is route L's fillet arm (agent-docs/modify-design.md Part L, "loop-fillet
// §N" below): the corner classes of Table LF and SF1's refusal
// (FilletLoopRead), the pipe band's faces, edges and roles (attachFilletBand),
// its strip terms in the body's mass sums (§5.3), the receiver's faces
// restored for those sums (filletRestored), and the band's extent along a
// direction (§5.4). internal/filletband owns every closed form.

// FilletLoopRead is one fillet band's loop as Table LF reads it: the
// coalesced walks of orig, the cap contour's joins at the radius, and the
// band's patches in its own order (filletband.Loop.Pieces).
type FilletLoopRead struct {
	Loop   filletband.Loop
	Walks  []survey2d.SideWalk
	Joins  []offset2d.Join
	Pieces []filletband.Piece
}

// FilletLoopOf classifies every corner of loop, walked with face F's material
// on its left, for a fillet of radius r with conversion bound rDelta
// (loop-fillet §4 step 2). The class is the exact sign of the turn the
// record's own coordinates take there (filletband.Turn): a right turn the cap
// contour closes with a connector arc is LF6; a left turn between two straight
// walks the contour mitres is LF4; a tangent join capband.JoinIsG1 proves on
// the recorded segments, which the contour reads as a G1 foot, is LF5, and a
// join the contour reads as G1 that capband.NearTangentCorner admits is LF5′
// (loop-fillet §5.5). A sharp left turn involving a circular walk is LF8 when
// its offset locus is regular. A class that disagrees with the contour join,
// a cusp, or a near-tangent join or wall that near-tangent rule refuses is
// SF1. A loop of one whole circle (LF7) has no corner. role names F in the
// refusal.
func FilletLoopOf(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord, r, rDelta float64, role string, work *freeform.FreeformWork) (FilletLoopRead, error) {
	cl, err := capblend.OneLoopCornerLoop(budget, loop, work)
	if err != nil {
		return FilletLoopRead{}, err
	}
	read, joins, pieces, bad, why, err := filletband.ReadLoop(budget, loop, cl.Walks, r, rDelta, offset2d.ShellTol)
	if err != nil {
		return FilletLoopRead{}, err
	}
	if bad >= 0 {
		n := len(cl.Walks)
		if why != "" {
			why = ": " + why
		}
		return FilletLoopRead{}, fmt.Errorf(`%w: a fillet of a complete loop of brep face %s has no supported join at corner (%s, %s) between recorded segments %d and %d%s (loop-fillet SF1)`,
			decaderr.ErrUnsupported, role, selectorquery.RenderCoord(cl.Walks[bad].StartU), selectorquery.RenderCoord(cl.Walks[bad].StartV),
			cl.Walks[(bad+n-1)%n].Segs[len(cl.Walks[(bad+n-1)%n].Segs)-1], cl.Walks[bad].Segs[0], why)
	}
	return FilletLoopRead{Loop: read, Walks: cl.Walks, Joins: joins, Pieces: pieces}, nil
}

// suppliedFilletCapWalls pairs the contour's edges with the original walks.
// A collapsed inward arc has no cap edge; its two neighbouring edges share
// the pole vertex at the arc's recorded centre.
func suppliedFilletCapWalls(co []topo.CoEdge, walks []survey2d.SideWalk, joins []offset2d.Join, r float64) (capblend.SuppliedCapEdges, error) {
	n := len(walks)
	out := capblend.SuppliedCapEdges{Wall: make([]*topo.Edge, n), Arc: make([]*topo.Edge, n)}
	next := 0
	take := func() (*topo.Edge, error) {
		if next >= len(co) || !co[next].Forward {
			return nil, fmt.Errorf(`%w: a fillet band's cap contour does not match its walks`, decaderr.ErrUnsupported)
		}
		e := co[next].Edge
		next++
		return e, nil
	}
	for i := range walks {
		if !filletband.Collapsed(walks, i, r) {
			e, err := take()
			if err != nil {
				return capblend.SuppliedCapEdges{}, err
			}
			out.Wall[i] = e
		}
		j := (i + 1) % n
		if !joins[j].Arc {
			continue
		}
		e, err := take()
		if err != nil {
			return capblend.SuppliedCapEdges{}, err
		}
		out.Arc[j] = e
	}
	if next != len(co) {
		return capblend.SuppliedCapEdges{}, fmt.Errorf(`%w: a fillet band's cap contour has extra edges`, decaderr.ErrUnsupported)
	}
	return out, nil
}

// heldOf is an enclosure's held float beside the bound that reaches every
// value of it.
func heldOf(iv proofbound.RatInterval) (float64, float64) {
	held := brepgeom.Held(iv)
	return held, proofbound.IntervalFloatError(iv, held)
}

// attachFilletBand builds fillet band bi of the record (loop-fillet §4 step 4
// to 6): one patch per walk of orig and one per LF6 corner, in the band's own
// order, each carrying filletLoop(f,l,p). A walk's patch is bounded by its
// side contact edge on the trimmed wall (side), the end curve at the corner
// after it, its cap contact edge on F (cap) reversed, and the end curve at
// the corner before it: an LF4 corner's end curve is one Ellipse3 the two
// cylinders share, an LF5 join's one Arc3 meridian, an LF8 join's one
// FilletMiter3 intersection, and an LF6 corner's two Arc3 meridians at its
// connector arc's ends pA and pB, the horn torus
// between them closing on the corner's own side vertex. Every vertex is one
// the record's band boundary edges already placed (openEdges): the cap
// contour's at F's level, carrying F's section displacement, and the loop's
// corners at the side level. Each patch's outward normal is read off its own
// NormalAt at its cap contact against F's outward side, then turned over for
// a band that fills (sigma +1). Every contact edge and meridian is a tangent
// junction and takes the band's sense; an LF4 ellipse takes the loop
// corner's, which is the same.
//
// The band's mass terms are the strip's (loop-fillet §5.3): 3·σ·V_strip and
// σ·M_strip, mapped from F's frame onto the reference axes by F's signed
// permutation e, and the patches' summed areas. The patches' flux is never
// integrated: measureBody reads the record restored (filletRestored)
// in their place.
func attachFilletBand(ctx context.Context, alloc topo.Alloc, body *topo.Body, ref provenance.Producer, bp Payload, bi int, open openSet, e brepgeom.Embed, work *freeform.FreeformWork) ([]*topo.Face, bandMass, error) {
	b := bp.LoopBands[bi]
	f := bp.Faces[b.Face]
	pl := f.View(bp.Xform)
	m := b.MatSign(f)
	sideZ, _ := b.SideLevel(f)
	r := b.Setback.Dc
	rIv, err := filletband.RadiusInterval(b.Setback.Dc, b.RadiusDelta())
	if err != nil {
		return nil, bandMass{}, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	fr, err := bp.Reads.Of(budget, b.Orig, r, b.Setback.DcDelta, f.Role, work)
	if err != nil {
		return nil, bandMass{}, err
	}
	if fr.Loop.Pole != nil && b.Sigma > 0 {
		// A2: LF9′ is admitted on a cap loop only (loop-fillet §5.10).
		return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d holds an LF9′ arc on a pocket floor, which this evaluator builds only on a cap loop (loop-fillet SF1)`, decaderr.ErrUnsupported, bi)
	}
	if fr.Loop.Pole != nil {
		var others []sectionrecord.LoopRecord
		for li := 0; li <= len(f.Region.Holes); li++ {
			if li != b.Loop {
				others = append(others, f.RegionLoop(li))
			}
		}
		if !filletband.PoleWindowClear(fr.Loop.Pole, others) {
			return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d holds an LF9′ arc with another loop of its face within the LF9′ window (loop-fillet SF1)`, decaderr.ErrUnsupported, bi)
		}
	}
	convex := b.Sigma < 0
	up := pl.Dir(0, 0, -m)
	sideCo, capCo := open.side[bi], open.cap[bi]
	n := len(fr.Walks)
	if len(sideCo) != n {
		return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d's side contour holds %d edges for %d walks`, decaderr.ErrUnsupported, bi, len(sideCo), n)
	}
	// A loop network band builds only its own walks' patches, cut back at
	// sphere corners, and an octant at each sphere owner corner (Part V §6).
	pieces, err := b.patchPieces(fr)
	if err != nil {
		return nil, bandMass{}, err
	}
	// The side contour's coedge ends as its loop walks it: a walk beside a
	// touched face runs along that face's cap contour edge, which may lie
	// against the edge's own direction.
	sideStart := func(i int) *topo.Vertex {
		if sideCo[i].Forward {
			return sideCo[i].Edge.Start
		}
		return sideCo[i].Edge.End
	}
	sideEnd := func(i int) *topo.Vertex {
		if sideCo[i].Forward {
			return sideCo[i].Edge.End
		}
		return sideCo[i].Edge.Start
	}

	var patches []*topo.Face
	area := proofbound.BoundedScalar{}
	levels := fr.Loop.LevelLength(rIv)
	excess, ok := fr.Loop.MeridianExcess(fr.Walks, rIv)
	if !ok {
		return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d's near-tangent or stepped seams state no length bound`, decaderr.ErrUnsupported, bi)
	}
	newPatch := func(surf surfacegeom.Surface, loops []*topo.Loop, capV *topo.Vertex) error {
		p := len(patches)
		piece := pieces[p]
		areaIv := filletband.PatchArea(piece, rIv)
		turn := new(big.Rat)
		for _, k := range patchCorners(piece, n) {
			var allow *big.Rat
			ok := true
			switch {
			case fr.Loop.Corners[k] == filletband.CurvedMiter && piece.Walk >= 0:
				i := piece.Walk
				prev := fr.Walks[(k+n-1)%n]
				allow, ok = filletband.CurvedMiterPatchAreaAllowance(piece, fr.Walks[i], prev, fr.Walks[k], i == k, rIv)
			case levels != nil && levels[k] > 0:
				allow, ok = filletband.LevelAreaAllowance(levels[k], rIv)
			}
			if !ok {
				return fmt.Errorf(`%w: a curved, near-tangent or stepped fillet patch has no area allowance`, decaderr.ErrUnsupported)
			}
			if allow != nil {
				areaIv = proofbound.IntervalWiden(areaIv, allow)
			}
			t, ok := fr.Loop.NormalTurn(fr.Walks, k, rIv)
			if !ok {
				return fmt.Errorf(`%w: a near-tangent or stepped fillet patch has no normal turn`, decaderr.ErrUnsupported)
			}
			if t.Cmp(turn) > 0 {
				turn = t
			}
		}
		held, bound := heldOf(areaIv)
		face := topobuild.NewFace(alloc, topo.Face{Area: held, AreaBound: bound, Surface: surf, Origins: []provenance.Ref{{Producer: ref, Role: b.PatchRole(p)}}, Body: body, Loops: loops})
		if cylinder, ok := surf.(surfacegeom.Cylinder); ok && piece.Walk >= 0 && turn.Sign() == 0 && f.Delta == 0 && bp.Xform == r3.Identity() {
			face.FilletCarrier = straightFilletCarrier(b, f, pl, fr.Walks[piece.Walk], cylinder)
		}
		area = proofbound.BoundedAdd(area, proofbound.MeasuredScalar(held, bound))
		// capV, a cap contact vertex, lies on the patch's surface; the outward
		// normal there is F's own, which faces −m along F's normal for a band
		// that removes material.
		nrm, err := topobuild.NormalAt(face, capV.Position)
		if err != nil {
			return fmt.Errorf(`%w: a loop fillet band patch's outward orientation cannot be certified; its own normal reading refuses at its cap contact (%v)`, decaderr.ErrUnsupported, err)
		}
		if nrm.Value.Dot(up) < 0 {
			face.Reversed = !face.Reversed
		}
		if b.Sigma > 0 {
			face.Reversed = !face.Reversed
		}
		// Beside an LF5′ corner or a radial step the true band tilts from the
		// patch's tag by up to the corner's normal turn (loop-fillet §5.5,
		// §5.7); set after the orientation reading, which reads the tag.
		if turn.Sign() > 0 {
			face.NormalBound = math.Max(face.NormalBound, proofbound.RatFloatUp(turn))
		}
		for _, l := range loops {
			for _, ce := range l.CoEdges {
				ce.Edge.Faces = append(ce.Edge.Faces, face)
			}
		}
		patches = append(patches, face)
		return nil
	}
	torus := func(cu, cv, major float64) surfacegeom.Torus {
		return surfacegeom.Torus{Center: pl.Point(cu, cv, sideZ), Axis: pl.Dir(0, 0, 1), Major: units.Millimeters(major), Minor: units.Millimeters(r)}
	}
	walkSurface := func(i int) surfacegeom.Surface {
		w := fr.Walks[i]
		if w.IsCircular() {
			if filletband.Collapsed(fr.Walks, i, r) {
				return surfacegeom.Sphere{Center: pl.Point(w.CU, w.CV, sideZ), Radius: units.Millimeters(r)}
			}
			major := w.Radius - r
			if w.Th1 < w.Th0 {
				major = w.Radius + r
			}
			return torus(w.CU, w.CV, major)
		}
		tu, tv := walkTangent(w)
		return surfacegeom.Cylinder{Origin: pl.Point(w.StartU-r*tv, w.StartV+r*tu, sideZ), Axis: pl.Dir(tu, tv, 0), Radius: units.Millimeters(r)}
	}

	// straightWalk is the first of a, b (when given) that is a straight walk,
	// or nil.
	straightWalk := func(a survey2d.SideWalk, b *survey2d.SideWalk) *survey2d.SideWalk {
		if !a.IsCircular() {
			return &a
		}
		if b != nil && !b.IsCircular() {
			return b
		}
		return nil
	}

	if fr.Loop.WholeTurn() {
		if len(capCo) != 1 {
			return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d's cap contour is no one whole circle`, decaderr.ErrUnsupported, bi)
		}
		side, capE := sideCo[0].Edge, capCo[0].Edge
		markRootContour(convex, side, capE)
		if err := newPatch(walkSurface(0), []*topo.Loop{
			topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{{Edge: side, Forward: true}}}),
			topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{{Edge: capE, Forward: false}}}),
		}, capE.Start); err != nil {
			return nil, bandMass{}, err
		}
	} else {
		supplied, err := suppliedFilletCapWalls(capCo, fr.Walks, fr.Joins, r)
		if err != nil {
			return nil, bandMass{}, err
		}
		capAt := func(k int) *topo.Vertex {
			if supplied.Wall[k] != nil {
				return supplied.Wall[k].Start
			}
			return supplied.Wall[(k+1)%n].Start
		}
		meridianLen, meridianBound := heldOf(filletband.MeridianLength(rIv))
		// meridian is the quarter circle of radius r about the ball centre
		// under the contour foot, from that foot at F's level down to the side
		// vertex.
		//
		// Given a straight walk, its axis is that walk's own direction, the
		// very value the walk's cylinder carries as its Axis, up to sign, so a
		// consumer comparing the two compares equal values: the cross product
		// of the foot's normal with up is perpendicular to the walk only to
		// rounding. Given none it keeps that cross product. An LF5 meridian
		// passes the first straight walk of the two it joins; an LF6 meridian
		// passes only the one walk whose wall it bounds, so it keeps the cross
		// product whenever that walk is circular, even beside a straight walk.
		meridian := func(k int, foot sectionrecord.Point2, v survey2d.SideWalk, straight *survey2d.SideWalk, capV, sideV *topo.Vertex) *topo.Edge {
			bound := meridianBound
			if excess != nil {
				bound = proofbound.AbsSumUpper(bound, excess[k])
			}
			// The same float normal an LF9′ corner's e_M reads (§5.10).
			nu, nv := filletband.MeridianNormalAt(foot.U, foot.V, v.StartU, v.StartV)
			normal := pl.Dir(nu, nv, 0)
			axis, _ := normal.Cross(up).Normalize()
			if straight != nil {
				tu, tv := walkTangent(*straight)
				tangent := pl.Dir(tu, tv, 0)
				if axis.Dot(tangent) < 0 {
					tangent = tangent.Scale(-1)
				}
				axis = tangent
			}
			return topobuild.NewEdge(alloc, topo.Edge{Convex: convex, Length: meridianLen, LengthBound: bound, Curve: surfacegeom.Arc3{Center: pl.Point(foot.U, foot.V, sideZ), Axis: axis, Radius: units.Millimeters(r)}, Start: capV, End: sideV})
		}
		lead, trail := make([]*topo.Edge, n), make([]*topo.Edge, n)
		for k := range n {
			j := fr.Joins[k]
			w := fr.Walks[k]
			switch b.CornerRole(k) {
			case CornerSphere:
				centre := sphereCentre(b, f, bp.Xform, fr, k)
				prev := fr.Walks[(k+n-1)%n]
				trail[k] = sphereMeridian(alloc, centre, r, convex, meridianLen, meridianBound, pl, prev, capAt(k), sideEnd((k+n-1)%n))
				lead[k] = sphereMeridian(alloc, centre, r, convex, meridianLen, meridianBound, pl, w, capAt(k), sideStart(k))
				continue
			case CornerSphereEnd:
				for ji, jn := range bp.Junctions {
					if jn.Kind != JunctionSphere || jn.End.Band != bi || (jn.End.Walk+jn.End.End)%n != k {
						continue
					}
					if jn.End.End == 0 {
						lead[k] = open.junction[ji]
					} else {
						trail[k] = open.junction[ji]
					}
				}
				if lead[k] == nil && trail[k] == nil {
					return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d's sphere end corner %d has no junction`, decaderr.ErrUnsupported, bi, k)
				}
				continue
			case CornerCovered:
				continue
			}
			sideV := sideStart(k)
			switch fr.Loop.Corners[k] {
			case filletband.Reflex:
				arc := supplied.Arc[k]
				if arc == nil {
					return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d's LF6 corner %d has no connector arc`, decaderr.ErrUnsupported, bi, k)
				}
				markRootContour(convex, arc)
				// The connector arc runs from the previous walk's offset foot
				// PA to this walk's PB, so the trailing meridian stands on the
				// previous walk's wall and takes that walk's axis.
				prev := fr.Walks[(k+n-1)%n]
				trail[k] = meridian(k, j.PA, w, straightWalk(prev, nil), arc.Start, sideV)
				lead[k] = meridian(k, j.PB, w, straightWalk(w, nil), arc.End, sideV)
			case filletband.Tangent, filletband.NearTangent, filletband.Pole:
				// An LF5′ join is built as LF5, on the G1 foot the contour
				// holds; its sliver is charged in the readings (§5.5). An
				// LF9′ corner is built as LF9's, its gap charged by the pole
				// terms (§5.10).
				prev := fr.Walks[(k+n-1)%n]
				lead[k] = meridian(k, j.M, w, straightWalk(prev, &w), capAt(k), sideV)
				trail[k] = lead[k]
			case filletband.CurvedMiter:
				prev := fr.Walks[(k+n-1)%n]
				length, ok := filletband.CurvedMiterLength(prev, w, r)
				if !ok {
					return nil, bandMass{}, fmt.Errorf(`%w: a loop fillet's curved miter at (%s, %s) has no regular offset locus (loop-fillet SF1)`,
						decaderr.ErrUnsupported, selectorquery.RenderCoord(w.StartU), selectorquery.RenderCoord(w.StartV))
				}
				held, bound := heldOf(length)
				lead[k] = topobuild.NewEdge(alloc, topo.Edge{Convex: convex, Length: held, LengthBound: bound, Curve: surfacegeom.FilletMiter3{}, Start: capAt(k), End: sideV})
				trail[k] = lead[k]
			default:
				kappa, err := filletband.Kappa(fr.Loop.Walks[(k+n-1)%n], fr.Loop.Walks[k])
				if err != nil {
					return nil, bandMass{}, err
				}
				held, bound, err := bp.lengths.quarterLength(rIv, kappa)
				if err != nil {
					return nil, bandMass{}, err
				}
				bu, bv := j.M.U-w.StartU, j.M.V-w.StartV
				semi := math.Hypot(bu, bv)
				major := pl.Dir(bu/semi, bv/semi, 0)
				axis, _ := major.Cross(up).Normalize()
				lead[k] = topobuild.NewEdge(alloc, topo.Edge{Convex: convex, Length: held, LengthBound: bound, Curve: surfacegeom.Ellipse3{Center: pl.Point(j.M.U, j.M.V, sideZ), Axis: axis, Major: major,
					SemiMajor: units.Millimeters(semi), SemiMinor: units.Millimeters(r)},
					Start: capAt(k),
					End:   sideV,
				})
				trail[k] = lead[k]
			}
		}
		// sphereOctant builds the LF10 octant at owner corner k: from the
		// cap pole down the leaving walk's meridian, along the junction, and
		// back up the arriving walk's meridian (Part V §6).
		sphereOctant := func(k int) error {
			var junction topo.CoEdge
			for ji, jn := range bp.Junctions {
				if jn.Kind == JunctionSphere && jn.Side.Band == bi && jn.Side.Corner == k {
					e := open.junction[ji]
					junction = topo.CoEdge{Edge: e, Forward: e.Start == lead[k].End}
				}
			}
			if junction.Edge == nil {
				return fmt.Errorf(`%w: fillet band %d's sphere corner %d has no junction`, decaderr.ErrUnsupported, bi, k)
			}
			from, to := junction.Edge.Start, junction.Edge.End
			if !junction.Forward {
				from, to = to, from
			}
			if from != lead[k].End || to != trail[k].End {
				return fmt.Errorf(`%w: fillet band %d's sphere octant at corner %d does not close`, decaderr.ErrUnsupported, bi, k)
			}
			return newPatch(surfacegeom.Sphere{Center: sphereCentre(b, f, bp.Xform, fr, k), Radius: units.Millimeters(r)},
				[]*topo.Loop{topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
					{Edge: lead[k], Forward: true},
					junction,
					{Edge: trail[k], Forward: false},
				}})}, capAt(k))
		}
		for i := range n {
			next := (i + 1) % n
			wall := supplied.Wall[i]
			if b.WalkRole(i) == WalkGuest {
				continue
			}
			if wall == nil {
				pole := capAt(i)
				if pole != capAt(next) || lead[i].Start != pole || trail[next].Start != pole ||
					sideStart(i) != lead[i].End || sideEnd(i) != trail[next].End {
					return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d's sphere patch %d does not close`, decaderr.ErrUnsupported, bi, i)
				}
				markRootContour(convex, sideCo[i].Edge)
				if err := newPatch(walkSurface(i), []*topo.Loop{topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
					sideCo[i],
					{Edge: trail[next], Forward: false},
					{Edge: lead[i], Forward: true},
				},
				})}, pole); err != nil {
					return nil, bandMass{}, err
				}
				continue
			}
			if lead[i] == nil || trail[next] == nil || wall.Start != lead[i].Start || wall.End != trail[next].Start ||
				sideStart(i) != lead[i].End || sideEnd(i) != trail[next].End {
				return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d's walk %d does not close on its contour and side vertices`, decaderr.ErrUnsupported, bi, i)
			}
			markRootContour(convex, wall, sideCo[i].Edge)
			if err := newPatch(walkSurface(i), []*topo.Loop{topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
				sideCo[i],
				{Edge: trail[next], Forward: false},
				{Edge: wall, Forward: false},
				{Edge: lead[i], Forward: true},
			},
			})}, wall.Start); err != nil {
				return nil, bandMass{}, err
			}
			if b.CornerRole(next) == CornerSphere {
				if err := sphereOctant(next); err != nil {
					return nil, bandMass{}, err
				}
				continue
			}
			if fr.Loop.Corners[next] != filletband.Reflex {
				continue
			}
			v := fr.Walks[next]
			if err := newPatch(torus(v.StartU, v.StartV, r), []*topo.Loop{topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
				{Edge: supplied.Arc[next], Forward: true},
				{Edge: lead[next], Forward: true},
				{Edge: trail[next], Forward: false},
			},
			})}, supplied.Arc[next].Start); err != nil {
				return nil, bandMass{}, err
			}
		}
	}
	if len(patches) != len(pieces) {
		return nil, bandMass{}, fmt.Errorf(`%w: fillet band %d built %d patches for %d pieces`, decaderr.ErrUnsupported, bi, len(patches), len(pieces))
	}
	terms, err := filletband.MassOf(filletband.BandMassInput{
		Pieces: fr.Pieces, Walks: fr.Walks, Corners: fr.Loop.Corners, Rho: fr.Loop.Rho, Pole: fr.Loop.Pole, Restate: fr.Loop.Restate,
		Radius: rIv, Level: f.Z0, LevelDelta: f.Z0Delta,
		MaterialSign: m, Sigma: b.Sigma, Embed: e,
	})
	if err != nil {
		return nil, bandMass{}, err
	}
	mass := bandMass{vol3: terms.Volume3, moments: terms.Moments, area: area}
	return patches, mass, nil
}

// LaterTrim is what chamfer bands cut from a planar face after a fillet band saved it: the face they left, and the face
// the fillet band had left them. The face's area before every band is the saved copy's plus Current's less After's.
type LaterTrim struct{ Current, After Face }

// laterBands is what the bands after one did to a face it saved.
type laterBands struct {
	// after is the face as the first band that rewrote it found it.
	after Face
	// saved reports that a later band rewrote the face, along that one of those runs along an arc, and chamfered
	// that one of them is a chamfer.
	saved, along, chamfered bool
}

func savedByLater(later []LoopBand, fi int) laterBands {
	var out laterBands
	for _, b := range later {
		f, ok := b.Restore[fi]
		if !ok {
			continue
		}
		if !out.saved {
			out.after, out.saved = f, true
		}
		out.along = out.along || b.HasSelectedArc()
		out.chamfered = out.chamfered || b.Kind != BandFillet
	}
	return out
}

// composeLevel is a swept wall's level with a fillet band's trim undone and a later chamfer's kept: saved is the level
// before the fillet band, after the one it left and current the chamfered one. ok is false where both moved the level.
func composeLevel(saved, after, current float64) (float64, bool) {
	switch {
	case saved == after:
		return current, true
	case current == after:
		return saved, true
	}
	return 0, false
}

// filletRestored is the record with every fillet band undone, the faces
// loop-fillet §5.3 sums the receiver's terms over (LoopBand.restored's
// reading): F reads orig in its contour's place, each (sw) face beside the loop
// reads its level at F instead of the side level, and each (pl) face its
// segment on the loop back at F's level with its two neighbouring lines
// lengthened to it. The faces beside a band are the ones its side contour's
// open uses name, so the reading follows the rewritten record's own
// topology. Every other face, and every chamfer band's rewrite, is kept. Level
// and section displacements are kept as the rewritten record states them,
// which is never less than the receiver's. A record with no fillet band
// returns its faces unchanged.
//
// Bands are undone last to first. A partial band restores the faces it
// rewrote from the snapshot it took before every later band, so a later band
// that rewrote one of those faces must be undone first, or its own restore
// would overwrite the snapshot (Part V §7).
func (bp Payload) FilletRestored(btopo *Topology) ([]Face, error) {
	faces, _, err := bp.restoredWithTrims(btopo)
	return faces, err
}

// restoredWithTrims is FilletRestored beside the chamfer cuts to planar faces that a restored face does not show.
func (bp Payload) restoredWithTrims(btopo *Topology) ([]Face, map[int]LaterTrim, error) {
	out := bp.Faces
	if !bp.HasFilletBand() {
		return out, nil, nil
	}
	out = append([]Face(nil), bp.Faces...)
	openAt := map[brepgeom.EdgeKey]int{}
	for _, ui := range btopo.Open {
		openAt[btopo.Uses[ui].Key] = ui
	}
	cloneRegion := func(fi int) *momentinput.Profile {
		src := out[fi].Region
		region := momentinput.Profile{Outer: sectionrecord.CloneLoopRecord(src.Outer)}
		for _, h := range src.Holes {
			region.Holes = append(region.Holes, sectionrecord.CloneLoopRecord(h))
		}
		return &region
	}
	work := freeform.NewFreeformWork()
	trims := map[int]LaterTrim{}
	for bi, b := range slices.Backward(bp.LoopBands) {
		if b.Kind != BandFillet {
			continue
		}
		if b.Selected != nil {
			for fi, original := range b.Restore {
				later := savedByLater(bp.LoopBands[bi+1:], fi)
				// A later blend along an arc restates a swept wall the band saved as the planar rectangle it sweeps. A
				// band of straight edges alone does not: that selection keeps the faceted answer its refusal leaves.
				if later.along && bp.Faces[fi].Planar() && !original.Planar() {
					held := bp
					held.Faces = slices.Clone(bp.Faces)
					held.Faces[fi] = original
					restated, err := restateWall(held, fi)
					if err != nil {
						return nil, nil, fmt.Errorf(`%w: the wall a partial fillet band saved does not read as a plane: %w`, decaderr.ErrUnsupported, err)
					}
					original = restated.Face
				}
				if later.chamfered && original.Planar() {
					if _, twice := trims[fi]; twice {
						return nil, nil, fmt.Errorf(`%w: two partial fillet bands saved a chamfered face`, decaderr.ErrUnsupported)
					}
					trims[fi] = LaterTrim{Current: out[fi], After: later.after}
				} else if later.chamfered {
					z0, ok0 := composeLevel(original.Z0, later.after.Z0, out[fi].Z0)
					z1, ok1 := composeLevel(original.Z1, later.after.Z1, out[fi].Z1)
					if !ok0 || !ok1 {
						return nil, nil, fmt.Errorf(`%w: a partial fillet band and a later chamfer moved one wall level`, decaderr.ErrUnsupported)
					}
					original.Z0, original.Z1 = z0, z1
				}
				out[fi] = original
			}
			continue
		}
		f := bp.Faces[b.Face]
		eF := btopo.Embeds[b.Face]
		n := eF.Axis[2]
		levelRef := eF.Canon(0, 0, f.Z0)[n]
		sideZ, _ := b.SideLevel(f)
		sideRef := eF.Canon(0, 0, sideZ)[n]
		region := cloneRegion(b.Face)
		if b.Loop == 0 {
			region.Outer = sectionrecord.CloneLoopRecord(b.Orig)
		} else {
			region.Holes[b.Loop-1] = sectionrecord.CloneLoopRecord(b.Orig)
		}
		out[b.Face].Region = region
		walkOf := func(seg sectionrecord.CurveSegment) (survey2d.SegmentWalk, error) {
			return boundarywalk.WalkOf(seg, work)
		}
		for i := range b.Orig.Segments {
			// A guest walk, a walk beside a touched face and a junction walk
			// trimmed no face (agent-docs/modify-design.md Part V §6).
			key, ok, err := bp.SideKey(btopo.Embeds, bi, i, walkOf)
			if err != nil {
				return nil, nil, err
			}
			if !ok {
				continue
			}
			ui, ok := openAt[key]
			if !ok {
				return nil, nil, fmt.Errorf(`%w: fillet band %d's side contour is not a boundary of the record`, decaderr.ErrUnsupported, bi)
			}
			u := btopo.Uses[ui]
			eA := btopo.Embeds[u.Face]
			a := &out[u.Face]
			switch u.Part {
			case brepgeom.Rim0:
				a.Z0 = eA.Sign[2]*levelRef + 0
			case brepgeom.Rim1:
				a.Z1 = eA.Sign[2]*levelRef + 0
			case brepgeom.LoopSeg:
				a.Region = cloneRegion(u.Face)
				if err := brepgeom.RestoreSideSegment(a.Region, a.Z0, eA, u.Loop, u.Seg, n, sideRef, levelRef); err != nil {
					return nil, nil, fmt.Errorf("fillet band %d: %w", bi, err)
				}
			default:
				return nil, nil, fmt.Errorf(`%w: fillet band %d's side contour runs along a side line`, decaderr.ErrUnsupported, bi)
			}
		}
	}
	return out, trims, nil
}

// filletBandExtent is fillet band b's extent along world direction g
// (loop-fillet §5.4): filletband.Extreme read in F's own frame along g and
// along −g, lifted through F's frame and the placement as a prism face's
// extent is (prismextent.ExtentAlong's composition): the enclosure's own
// rounding, the frame-and-placement coefficients' allowance, and each
// endpoint sum's rounding.
func filletBandExtent(ctx context.Context, reads *LoopReads, b LoopBand, f Face, xform r3.Transform, g r3.Vec, work *freeform.FreeformWork) (float64, float64, float64, error) {
	pl := f.View(xform)
	rIv, err := filletband.RadiusInterval(b.Setback.Dc, b.RadiusDelta())
	if err != nil {
		return 0, 0, 0, err
	}
	fr, err := reads.Of(proofbound.NewWorkBudget(ctx), b.Orig, b.Setback.Dc, b.Setback.DcDelta, f.Role, work)
	if err != nil {
		return 0, 0, 0, err
	}
	m := b.MatSign(f)
	sideZ, sideDelta := b.SideLevel(f)
	level := proofarith.FloatRat(f.Z0)
	if level == nil {
		return 0, 0, 0, fmt.Errorf(`%w: a fillet band's face level is not finite`, decaderr.ErrNotFinite)
	}
	sideIv := proofbound.IntervalAdd(proofbound.PointInterval(level), proofbound.IntervalScale(rIv, big.NewRat(int64(m), 1)))
	base := pl.Xform.Apply(pl.Frame.Origin()).Dot(g)
	coeff := [3]float64{pl.Dir(1, 0, 0).Dot(g), pl.Dir(0, 1, 0).Dot(g), pl.Dir(0, 0, 1).Dot(g)}
	pieces, err := b.patchPieces(fr)
	if err != nil {
		return 0, 0, 0, err
	}
	corners := b.extentCorners(fr)
	contour, err := miterContour(ctx, b, corners, coeff, work)
	if err != nil {
		return 0, 0, 0, err
	}
	loIv, hiIv, err := filletband.ExtentsOf(pieces, fr.Walks, corners, fr.Loop.LocalReach(rIv),
		m, b.Setback.Dc, rIv, sideIv, coeff, contour)
	if err != nil {
		return 0, 0, 0, err
	}
	coordUpper := filletband.WalkCoordUpper(fr.Walks, b.Setback.AxialUpper())
	zUpper := proofbound.AbsSumUpper(math.Max(math.Abs(f.Z0), math.Abs(sideZ)), sideDelta)
	placeAllow := prismrecord.PlacementCoeffAllow(pl, g, base, coeff[0], coeff[1], coeff[2], coordUpper, zUpper)
	lo, loErr := heldOf(loIv)
	hi, hiErr := heldOf(hiIv)
	loEnd, hiEnd := base+lo, base+hi
	bound := proofbound.AbsSumUpper(math.Max(loErr, hiErr), placeAllow, sideDelta,
		math.Max(proofbound.ExactSumRound(loEnd, base, lo), proofbound.ExactSumRound(hiEnd, base, hi)))
	return loEnd, hiEnd, bound, nil
}

// miterContour is filletband.WidenCurvedMiterExtent's contour, for coeff's
// planar part and for its negation: the band's loop read as a section's
// boundary is, less the reading's own bound. It is nil for a band with no
// curved miter.
func miterContour(ctx context.Context, b LoopBand, corners []filletband.Corner, coeff [3]float64,
	work *freeform.FreeformWork) ([2]*big.Rat, error) {
	var out [2]*big.Rat
	if !slices.Contains(corners, filletband.CurvedMiter) {
		return out, nil
	}
	reach, err := prismextent.ProfileBoundaryReach(ctx, momentinput.Profile{Outer: b.Orig}, coeff[0], coeff[1], work, nil)
	if err != nil {
		return out, err
	}
	for i, end := range [2][2]float64{{reach.Hi, reach.HiBound}, {-reach.Lo, reach.LoBound}} {
		held, bound := proofarith.FloatRat(end[0]), proofarith.FloatRat(end[1])
		if held != nil && bound != nil {
			out[i] = new(big.Rat).Sub(held, bound)
		}
	}
	return out, nil
}

// hasFilletBand reports whether the record carries a fillet band.
func (bp Payload) HasFilletBand() bool {
	for _, b := range bp.LoopBands {
		if b.Kind == BandFillet {
			return true
		}
	}
	return false
}

// patchCorners is the corners a patch meets: a walk's patch the corners at
// its two ends, an LF6 horn its own corner, in Table LF's index.
func patchCorners(piece filletband.Piece, n int) []int {
	if piece.Walk >= 0 {
		if piece.WholeTurn {
			return nil
		}
		return []int{piece.Walk, (piece.Walk + 1) % n}
	}
	return []int{piece.Corner}
}

// walkTangent is a straight side walk's unit direction in its plane's (u, v),
// filletband.WalkTangent, the value an LF9′ corner's meridian term reads.
func walkTangent(w survey2d.SideWalk) (float64, float64) { return filletband.WalkTangent(w) }

// straightFilletCarrier proves the transverse axis/radius displacement for a
// straight cardinal walk. The two walk endpoints must be exact, and the native
// frame must be a signed permutation, so the input line has its stated direction.
func straightFilletCarrier(b LoopBand, f Face, pl prismrecord.Payload, w survey2d.SideWalk, c surfacegeom.Cylinder) *topo.FilletCarrier {
	cardinal := func(p r3.Vec) bool {
		switch p {
		case r3.Vec{X: 1}, r3.Vec{X: -1}, r3.Vec{Y: 1}, r3.Vec{Y: -1}, r3.Vec{Z: 1}, r3.Vec{Z: -1}:
			return true
		}
		return false
	}
	if !cardinal(pl.Frame.U()) || !cardinal(pl.Frame.V()) || !cardinal(pl.Frame.N()) || !cardinal(c.Axis) || pl.Xform != r3.Identity() || b.RadiusDelta() != 0 || f.Delta != 0 {
		return nil
	}
	if len(w.Segs) != 1 || w.Segs[0] < 0 || w.Segs[0] >= len(b.Orig.Segments) {
		return nil
	}
	if _, ok := b.Orig.Segments[w.Segs[0]].(sectionrecord.LineSeg); !ok || proofbound.WalkEndBoundAllow(w.StartBound) != 0 || proofbound.WalkEndBoundAllow(w.EndBound) != 0 {
		return nil
	}
	if (w.StartU == w.EndU) == (w.StartV == w.EndV) {
		return nil
	}
	tu, tv := walkTangent(w)
	if !(math.Abs(tu) == 1 && tv == 0 || math.Abs(tv) == 1 && tu == 0) {
		return nil
	}
	if c.Axis != pl.Dir(tu, tv, 0) {
		return nil
	}
	radius := b.Setback.Dc
	published, err := c.Radius.In(units.Millimeter)
	if err != nil || published != radius {
		return nil
	}
	u, v := w.StartU-radius*tv, w.StartV+radius*tu
	z, levelDelta := b.SideLevel(f)
	delta := proofbound.AbsSumUpper(proofbound.ExactSumRound(u, w.StartU, -radius*tv), proofbound.ExactSumRound(v, w.StartV, radius*tu), pl.PointRound(u, v, z, c.Origin), levelDelta)
	if proofbound.IsNonFinite(delta) {
		return nil
	}
	return &topo.FilletCarrier{Surface: c, Distance: delta}
}

// lineInward is a straight axis-aligned walk's inward unit normal in its
// face's (u, v), the material on its left: exact, each component −1, 0 or 1.
func lineInward(w survey2d.SegmentWalk) ([2]float64, error) {
	du, dv := w.EndU-w.StartU, w.EndV-w.StartV
	if w.IsCircular() || (du == 0) == (dv == 0) {
		return [2]float64{}, fmt.Errorf(`%w: a loop network sphere corner meets a walk that is not straight along an axis`, decaderr.ErrUnsupported)
	}
	return [2]float64{-signOf(dv), signOf(du)}, nil
}

// sphereCentre is a sphere owner corner's ball centre: the cap contour's
// foot at corner k (the corner's LF4 miter foot, which F's rewritten cap
// contour holds) lifted to the side level in F's own frame, as LF9 lifts its
// centre, so the octant, its meridians and its junction hold one Center.
func sphereCentre(b LoopBand, f Face, xform r3.Transform, fr FilletLoopRead, k int) r3.Vec {
	sideZ, _ := b.SideLevel(f)
	m := fr.Joins[k].M
	return f.View(xform).Point(m.U, m.V, sideZ)
}

// networkCaps is a loop network pass run before any band attaches (Part V
// §6): each network band's cap contour edge per walk, then every walk beside
// a touched face takes that face's cap contour edge as its side contact edge,
// along the owner walk's direction, and every sphere junction is minted.
func networkCaps(ctx context.Context, alloc topo.Alloc, bp Payload, embeds []brepgeom.Embed, open openSet, work *freeform.FreeformWork) error {
	if len(bp.Junctions) == 0 {
		return nil
	}
	reads := make([]FilletLoopRead, len(bp.LoopBands))
	walls := make([][]*topo.Edge, len(bp.LoopBands))
	for bi, b := range bp.LoopBands {
		if b.Walks == nil {
			continue
		}
		f := bp.Faces[b.Face]
		fr, err := bp.Reads.Of(proofbound.NewWorkBudget(ctx), b.Orig, b.Setback.Dc, b.Setback.DcDelta, f.Role, work)
		if err != nil {
			return err
		}
		supplied, err := suppliedFilletCapWalls(open.cap[bi], fr.Walks, fr.Joins, b.Setback.Dc)
		if err != nil {
			return err
		}
		reads[bi], walls[bi] = fr, supplied.Wall
	}
	walkOf := func(seg sectionrecord.CurveSegment) (survey2d.SegmentWalk, error) {
		return boundarywalk.WalkOf(seg, work)
	}
	for bi, b := range bp.LoopBands {
		for i := range b.Walks {
			if b.WalkRole(i) != WalkOwn || open.side[bi][i].Edge != nil || bp.junctionWalk(bi, i) {
				continue
			}
			g, j, ok, err := bp.guestTwin(embeds, bi, i, walkOf)
			if err != nil {
				return err
			}
			if !ok || walls[g] == nil || walls[g][j] == nil {
				return fmt.Errorf(`%w: loop network band %d's walk %d beside a touched face has no cap contour edge there`, decaderr.ErrUnsupported, bi, i)
			}
			// The two loops may walk the shared edge either way (a face's
			// loop turns with its outward side), so the coedge follows the
			// owner walk's own direction.
			w := reads[bi].Walks[i]
			tu, tv := walkTangent(w)
			dir := bp.Faces[b.Face].View(bp.Xform).Dir(tu, tv, 0)
			edge := walls[g][j]
			open.side[bi][i] = topo.CoEdge{Edge: edge, Forward: edge.End.Position.Sub(edge.Start.Position).Dot(dir) > 0}
		}
	}
	for ji, jn := range bp.Junctions {
		if jn.Kind == JunctionTerminal {
			edge, err := terminalJunction(alloc, bp, embeds, jn, open, work)
			if err != nil {
				return err
			}
			open.junction[ji] = edge
			continue
		}
		edge, err := sphereJunction(alloc, bp, jn, reads, walls, open)
		if err != nil {
			return err
		}
		open.junction[ji] = edge
	}
	return nil
}

// terminalJunction mints terminal junction j (agent-docs/modify-design.md
// Part V §7): the earlier partial band's terminal moved the later band's
// radius into the body, a quarter circle of the earlier band's radius about
// its walk's axis at the moved level, in the plane normal to the walk, from
// the earlier band's cap contour end to its side contour end there. Both ends
// are the earlier band's contour edges' vertices, which the record's trims
// already placed. It becomes the earlier band's terminal edge, which its walk
// patch ends on, and the later band's side contact edge along the walk the
// earlier terminal arc was, oriented along that walk.
func terminalJunction(alloc topo.Alloc, bp Payload, embeds []brepgeom.Embed, j BandJunction,
	open openSet, work *freeform.FreeformWork) (*topo.Edge, error) {
	eb := bp.LoopBands[j.End.Band]
	t := eb.Terminals[j.End.Terminal]
	walkOf := func(seg sectionrecord.CurveSegment) (survey2d.SegmentWalk, error) {
		return boundarywalk.WalkOf(seg, work)
	}
	if eb.Selected == nil || !eb.Selected[t.Walk] || eb.CapWalk[t.Walk] < 0 {
		return nil, fmt.Errorf(`%w: loop band %d's shifted terminal is on no selected straight walk`, decaderr.ErrUnsupported, j.End.Band)
	}
	capE := open.capBySeg[j.End.Band][eb.CapWalk[t.Walk]]
	si := 0
	for i := range t.Walk {
		if eb.Selected[i] {
			si++
		}
	}
	if capE == nil || si >= len(open.side[j.End.Band]) || open.side[j.End.Band][si].Edge == nil {
		return nil, fmt.Errorf(`%w: loop band %d's shifted terminal has no contour edges`, decaderr.ErrUnsupported, j.End.Band)
	}
	sideE := open.side[j.End.Band][si].Edge
	w, err := walkOf(eb.Orig.Segments[t.Walk])
	if err != nil {
		return nil, err
	}
	end, err := bp.terminalEnd(embeds, eb, t, w)
	if err != nil {
		return nil, err
	}
	a, b := capE.Start, sideE.Start
	if end == 1 {
		a, b = capE.End, sideE.End
	}
	f := bp.Faces[eb.Face]
	pl := f.View(bp.Xform)
	tu, tv := walkTangent(survey2d.SideWalk{SegmentWalk: w})
	inward, err := lineInward(w)
	if err != nil {
		return nil, err
	}
	r := eb.Setback.Dc
	at := [2]float64{w.StartU + t.Shift*tu, w.StartV + t.Shift*tv}
	if end == 1 {
		at = [2]float64{w.EndU - t.Shift*tu, w.EndV - t.Shift*tv}
	}
	sideZ, _ := eb.SideLevel(f)
	centre := pl.Point(at[0]+r*inward[0], at[1]+r*inward[1], sideZ)
	da, db := a.Position.Sub(centre), b.Position.Sub(centre)
	const reach = 1e-6
	if math.Abs(da.Len()-r) > reach || math.Abs(db.Len()-r) > reach {
		return nil, fmt.Errorf(`%w: loop band %d's shifted terminal does not end the radius from its centre`, decaderr.ErrUnsupported, j.End.Band)
	}
	axis := pl.Dir(tu, tv, 0)
	if da.Cross(db).Dot(axis) < 0 {
		axis = axis.Scale(-1)
	}
	rIv, err := filletband.RadiusInterval(r, eb.Setback.DcDelta)
	if err != nil {
		return nil, err
	}
	length, bound := heldOf(filletband.MeridianLength(rIv))
	edge := topobuild.NewEdge(alloc, topo.Edge{Convex: eb.Sigma < 0, Length: length, LengthBound: bound,
		Curve: surfacegeom.Arc3{Center: centre, Axis: axis, Radius: units.Millimeters(r)}, Start: a, End: b})
	open.terminal[j.End.Band][t] = edge
	// The later band's walk there runs from one end of the junction to the
	// other; its side contact coedge follows it.
	lb := bp.LoopBands[j.Side.Band]
	lw, err := walkOf(lb.Orig.Segments[j.Side.Walk])
	if err != nil {
		return nil, err
	}
	lf := bp.Faces[lb.Face]
	lSide, _ := lb.SideLevel(lf)
	start := lf.View(bp.Xform).Point(lw.StartU, lw.StartV, lSide)
	forward := start.Sub(a.Position).Len() < start.Sub(b.Position).Len()
	open.side[j.Side.Band][j.Side.Walk] = topo.CoEdge{Edge: edge, Forward: forward}
	return edge, nil
}

// guestTwin is the band and walk of the guest walk on the same edge as band
// bi's walk i, found by the walks' exact recorded segments.
func (bp Payload) guestTwin(embeds []brepgeom.Embed, bi, i int, walkOf func(sectionrecord.CurveSegment) (survey2d.SegmentWalk, error)) (int, int, bool, error) {
	b := bp.LoopBands[bi]
	w, err := walkOf(b.Orig.Segments[i])
	if err != nil {
		return 0, 0, false, err
	}
	own, _ := brepgeom.CurveKey(embeds[b.Face], w, bp.Faces[b.Face].Z0)
	for gi, g := range bp.LoopBands {
		if gi == bi {
			continue
		}
		for k := range g.Walks {
			if g.WalkRole(k) != WalkGuest {
				continue
			}
			gw, err := walkOf(g.Orig.Segments[k])
			if err != nil {
				return 0, 0, false, err
			}
			if key, _ := brepgeom.CurveKey(embeds[g.Face], gw, bp.Faces[g.Face].Z0); key == own {
				return gi, k, true, nil
			}
		}
	}
	return 0, 0, false, nil
}

// sphereJunction mints sphere junction j (agent-docs/modify-design.md Part V
// §6): the octant's side arc, a quarter circle of the network's radius about
// the ball centre (sphereCentre), in the plane normal to the third edge, from
// the sphere end band's cap contour corner to the third edge's side point.
// Both ends are vertices the record already placed: the cap contour corner
// carries F's section displacement. The check that each lies the radius from
// the centre only rejects.
func sphereJunction(alloc topo.Alloc, bp Payload, j BandJunction, reads []FilletLoopRead, walls [][]*topo.Edge, open openSet) (*topo.Edge, error) {
	ob, eb := bp.LoopBands[j.Side.Band], bp.LoopBands[j.End.Band]
	if j.Kind != JunctionSphere || reads[j.Side.Band].Walks == nil || ob.CornerRole(j.Side.Corner) != CornerSphere ||
		walls[j.End.Band] == nil || eb.WalkRole(j.End.Walk) != WalkOwn || walls[j.End.Band][j.End.Walk] == nil {
		return nil, fmt.Errorf(`%w: loop network band %d's sphere corner %d names no sphere owner and own third walk of band %d`,
			decaderr.ErrUnsupported, j.Side.Band, j.Side.Corner, j.End.Band)
	}
	side := open.side[j.End.Band][j.End.Walk]
	if side.Edge == nil {
		return nil, fmt.Errorf(`%w: loop network band %d's third edge at sphere corner %d of band %d has no side contour edge`,
			decaderr.ErrUnsupported, j.End.Band, j.Side.Corner, j.Side.Band)
	}
	// At a vertex of three touched faces the third edge lies beside a touched
	// face, and its side contact edge is that face's cap contour edge, which
	// may run against the third walk (Part V §6).
	sideFrom, sideTo := side.Edge.Start, side.Edge.End
	if !side.Forward {
		sideFrom, sideTo = sideTo, sideFrom
	}
	of, ef := bp.Faces[ob.Face], bp.Faces[eb.Face]
	r := ob.Setback.Dc
	centre := sphereCentre(ob, of, bp.Xform, reads[j.Side.Band], j.Side.Corner)
	var a, b *topo.Vertex
	if j.End.End == 0 {
		a, b = walls[j.End.Band][j.End.Walk].Start, sideFrom
	} else {
		a, b = walls[j.End.Band][j.End.Walk].End, sideTo
	}
	da, db := a.Position.Sub(centre), b.Position.Sub(centre)
	const reach = 1e-6
	if math.Abs(da.Len()-r) > reach || math.Abs(db.Len()-r) > reach {
		return nil, fmt.Errorf(`%w: loop network bands %d and %d's sphere junction does not end the radius from its centre`, decaderr.ErrUnsupported, j.Side.Band, j.End.Band)
	}
	third := reads[j.End.Band].Walks[j.End.Walk]
	tu, tv := walkTangent(third)
	axis := ef.View(bp.Xform).Dir(tu, tv, 0)
	// The quarter arc runs counter-clockwise about its axis from a to b.
	if da.Cross(db).Dot(axis) < 0 {
		axis = axis.Scale(-1)
	}
	rIv, err := filletband.RadiusInterval(r, ob.Setback.DcDelta)
	if err != nil {
		return nil, err
	}
	length, bound := heldOf(filletband.MeridianLength(rIv))
	return topobuild.NewEdge(alloc, topo.Edge{Convex: ob.Sigma < 0, Length: length, LengthBound: bound,
		Curve: surfacegeom.Arc3{Center: centre, Axis: axis, Radius: units.Millimeters(r)}, Start: a, End: b}), nil
}

// sphereMeridian is one meridian of an LF10 octant: the quarter circle of
// radius r about the ball centre, in the plane normal to straight walk w,
// from the cap pole down to the walk's side point. Its axis is the walk's own
// direction, signed so the arc runs counter-clockwise from pole to side.
func sphereMeridian(alloc topo.Alloc, centre r3.Vec, r float64, convex bool, length, bound float64,
	pl prismrecord.Payload, w survey2d.SideWalk, pole, side *topo.Vertex) *topo.Edge {
	tu, tv := walkTangent(w)
	axis := pl.Dir(tu, tv, 0)
	if pole.Position.Sub(centre).Cross(side.Position.Sub(centre)).Dot(axis) < 0 {
		axis = axis.Scale(-1)
	}
	return topobuild.NewEdge(alloc, topo.Edge{Convex: convex, Length: length, LengthBound: bound,
		Curve: surfacegeom.Arc3{Center: centre, Axis: axis, Radius: units.Millimeters(r)}, Start: pole, End: side})
}

// patchPieces is the band's patches in its own order: Table LF's pieces, or
// for a loop network band its own walks' cut pieces and its octants
// (filletband.Loop.PiecesNetwork).
func (b LoopBand) patchPieces(fr FilletLoopRead) ([]filletband.Piece, error) {
	// A rim arc band ends radially, so the whole loop's patches beside its ends are not on the body.
	if b.rimArcs(fr) {
		return fr.Loop.PiecesSelected(b.Selected)
	}
	if b.Walks == nil && b.Corners == nil {
		return fr.Pieces, nil
	}
	n := len(fr.Walks)
	own, corners := make([]bool, n), make([]uint8, n)
	for i := range n {
		own[i], corners[i] = b.WalkRole(i) == WalkOwn, uint8(b.CornerRole(i))
	}
	return fr.Loop.PiecesNetwork(own, corners)
}

// rimArcs reports a partial band over clockwise arcs, which ends in walls that run radially from them.
func (b LoopBand) rimArcs(fr FilletLoopRead) bool {
	for i, on := range b.Selected {
		if on && i < len(fr.Walks) && fr.Walks[i].IsCircular() && fr.Walks[i].Th1 < fr.Walks[i].Th0 {
			return true
		}
	}
	return false
}

// extentCorners is fr's corner classes as b's extent reads them. A rim arc band turns only the corners between two of
// its own walks: the class of a chain end names no patch of it.
func (b LoopBand) extentCorners(fr FilletLoopRead) []filletband.Corner {
	if !b.rimArcs(fr) {
		return fr.Loop.Corners
	}
	n := len(fr.Loop.Corners)
	out := slices.Clone(fr.Loop.Corners)
	for k := range out {
		if !b.Selected[(k+n-1)%n] || !b.Selected[k] {
			out[k] = filletband.Tangent
		}
	}
	return out
}

// junctionWalk reports whether walk i of band bi runs along a terminal
// junction: its side contact edge is the junction (Part V §7).
func (bp Payload) junctionWalk(bi, i int) bool {
	for _, j := range bp.Junctions {
		if j.Kind == JunctionTerminal && j.Side.Band == bi && j.Side.Walk == i {
			return true
		}
	}
	return false
}
