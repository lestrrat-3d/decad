package brepbandmesh

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/brepwallmesh"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Tessellate meshes body, whose payload is bp (agent-docs/prism-boolean-design.md Part G
// §4.4). Every swept face chords its own wall once with tessellation.SampleLoop,
// the sampler a prism's walls use, and emits its rim polylines at both levels.
// Every planar face triangulates its loops with triangulation.Triangulate, as a
// prism cap does, over the polylines of the edges it shares, so every edge is
// chorded from one sample set and the mesh closes by construction;
// RequireClosedMesh proves it. A mesh vertex is keyed by its reference
// coordinates (breprecord.Embeds), which a signed permutation states exactly.
// Each record face resolves to the body's face whose origins carry its role.
// verifyAll decides whether the area-slack and occupied-volume proofs at the
// end of the build are composed at all; every audit and every face bound runs
// at each level (agent-docs/tessellation-design.md §1).
// The record's lengths, areas and volumes are read in its own frame; the
// placement's MapCharge widens each figure the mesh states for its image.
func Tessellate(ctx context.Context, body *topo.Body, bp breprecord.Payload, chord float64, verifyAll bool) (*topo.Mesh, error) {
	charge, err := placementCharge(bp)
	if err != nil {
		return nil, err
	}
	return TessellateCharged(ctx, body, bp, chord, verifyAll, charge)
}

// placementCharge is how far bp's placement departs from a rigid motion. An
// inset rim also reads its record frame.
func placementCharge(bp breprecord.Payload) (massmoment.MapCharge, error) {
	var matrix [3][3]*big.Rat
	var err error
	if bp.InsetRim {
		matrix, err = massmoment.PrismRotation(bp.Faces[0].Frame, bp.Xform)
	} else {
		matrix, err = massmoment.PlacementRotation(bp.Xform)
	}
	if err != nil {
		return massmoment.MapCharge{}, err
	}
	return massmoment.MapChargeOf(matrix)
}

// TessellateCharged is Tessellate under a stated placement charge.
func TessellateCharged(ctx context.Context, body *topo.Body, bp breprecord.Payload, chord float64, verifyAll bool,
	charge massmoment.MapCharge) (*topo.Mesh, error) {
	btopo, err := breprecord.TopologyContext(ctx, bp)
	if err != nil {
		return nil, err
	}
	// The largest section displacement is reserved from the chord budget, as
	// internal/prismtess reserves its own.
	stretch, volume := 1.0, 1.0
	if charge.Stretch > 0 {
		stretch = proofbound.AbsSumUpper(1, charge.Stretch)
	}
	if charge.Volume > 0 {
		volume = proofbound.AbsSumUpper(1, charge.Volume)
	}
	if bp.MeshChord > 0 {
		chord = math.Min(chord, bp.MeshChord)
	}
	section := bp.SectionDelta()
	budget := chord
	if stretch > 1 {
		budget = freeform.DownRound(chord / stretch)
	}
	if section > 0 || stretch > 1 {
		budget = freeform.DownRound(freeform.DownRound(budget - section))
		if budget <= 0 {
			return nil, fmt.Errorf(`%w: requested tolerance %s leaves no chord budget above the body's own section displacement %s`,
				decaderr.ErrUnsupported, units.Millimeters(chord), units.Millimeters(section))
		}
	}
	byRole := map[string]*topo.Face{}
	for _, face := range topobuild.Faces(body) {
		for _, origin := range face.Origins {
			byRole[origin.Role] = face
		}
	}
	faceOfRole := func(role string) (*topo.Face, error) {
		face := byRole[role]
		if face == nil {
			return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, role)
		}
		return face, nil
	}
	faceOf := func(fi int) (*topo.Face, error) { return faceOfRole(bp.Faces[fi].Role) }

	// Equal rims read equal circle stations, so one body's bands and walls
	// share one set of them.
	ctx = stationbound.SharedStations(ctx)
	bands, imposed, err := Chord(ctx, bp, btopo, budget)
	if err != nil {
		return nil, err
	}

	floors, err := brepwallmesh.CountFloors(bp, btopo, budget, func(face int) bool {
		_, ok := imposed[face]
		return ok
	})
	if err != nil {
		return nil, err
	}

	// Two wall pieces that share an arc must chord it alike, so a record with a
	// cut rim gives every wall the largest floor.
	if slices.ContainsFunc(bp.Faces, breprecord.Face.HasRimCuts) {
		most := 0
		for _, n := range floors {
			most = max(most, n)
		}
		for fi, f := range bp.Faces {
			if !f.Planar() && most > 0 {
				floors[fi] = most
			}
		}
	}

	refView := bp.RefView()
	mesh := new(topo.Mesh)
	var store, round []float64
	var canon [][3]float64
	index := map[[3]float64]int{}
	addVertex := func(c [3]float64, sample proofbound.WalkEndBound) int {
		allow := proofbound.WalkEndBoundAllow(sample)
		if i, ok := index[c]; ok {
			store[i] = math.Max(store[i], proofbound.AbsSumUpper(allow, round[i]))
			return i
		}
		v := refView.Point(c[0], c[1], c[2])
		r := refView.PointRound(c[0], c[1], c[2], v)
		mesh.Vertices = append(mesh.Vertices, v)
		round = append(round, r)
		store = append(store, proofbound.AbsSumUpper(allow, r))
		canon = append(canon, c)
		index[c] = len(canon) - 1
		return len(canon) - 1
	}
	faceTrim := map[*topo.Face]float64{}
	faceAxial := map[*topo.Face]float64{}
	edgePoly := make([][]int, len(btopo.Edges))
	walls := map[int]brepwallmesh.WallMesh{}
	work := freeform.NewFreeformWork()
	stationBound := stationbound.ChordStationBoundFunc(ctx)
	for fi, f := range bp.Faces {
		if f.Planar() {
			continue
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		face, err := faceOf(fi)
		if err != nil {
			return nil, err
		}
		var samples *tessellation.ChordSamples[*topo.Face]
		if s, ok := imposed[fi]; ok {
			samples = &s
		}
		f = bp.MeshFace(fi, btopo.Walls)
		wm, err := brepwallmesh.ChordWall(ctx, f, btopo.Walls[fi], btopo.Embeds[fi], face, budget, work, samples, floors[fi], stationBound, addVertex)
		if err != nil {
			return nil, err
		}
		walls[fi] = wm
		for _, ui := range btopo.FaceUses[fi] {
			// A rim on a band's side contour is open: the band, not another
			// face, meets it, and no edge holds its polyline.
			switch u := btopo.Uses[ui]; u.Part {
			case brepgeom.Rim0:
				if ei := btopo.EdgeOf[ui]; ei >= 0 && edgePoly[ei] == nil {
					edgePoly[ei] = wm.RimRun(wm.Bottom, u)
				}
			case brepgeom.Rim1:
				if ei := btopo.EdgeOf[ui]; ei >= 0 && edgePoly[ei] == nil {
					edgePoly[ei] = wm.RimRun(wm.Top, u)
				}
			case brepgeom.Side0, brepgeom.Side1:
				// The piece's two vertices are the wall's own row ends at
				// its levels, keyed by the same reference coordinates.
				edgePoly[btopo.EdgeOf[ui]] = []int{addVertex(u.DirFrom, proofbound.WalkEndBound{}), addVertex(u.DirTo, proofbound.WalkEndBound{})}
			}
		}
		for j := 0; j+1 < len(wm.Cols); j++ {
			tessellation.ZipColumns(wm.Cols[j], wm.Cols[j+1], wm.Levels[j], wm.Levels[j+1], func(tri [3]int) {
				topobuild.AddTriangle(mesh, tri, face)
			})
		}
		// Several record faces may publish one face (breprecord.Face.Joined), which holds the largest of each.
		faceTrim[face] = math.Max(faceTrim[face], wm.Sag)
		faceAxial[face] = math.Max(faceAxial[face], proofbound.AbsSumUpper(math.Max(f.Z0Delta, f.Z1Delta), f.Delta))
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, wm.WallSlack)
	}
	if err := brepwallmesh.WallClearance(ctx, bp, btopo, walls, canon); err != nil {
		return nil, err
	}

	bandsOf, terminalPoly, err := Place(bands, btopo, addVertex, &canon)
	if err != nil {
		return nil, err
	}

	// faceCapSlack is each planar face's own share of its curved edges'
	// chord-versus-arc area: one cap's share per curved edge it bounds.
	faceCapSlack := map[*topo.Face]float64{}
	undo := map[int][3]int{} // each swapped facet as it was clipped
	for fi, f := range bp.Faces {
		if !f.Planar() {
			continue
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		face, err := faceOf(fi)
		if err != nil {
			return nil, err
		}
		e := btopo.Embeds[fi]
		loops := make([][]int, len(btopo.Planar[fi]))
		loopSag := make([]float64, len(loops))
		var pts []sectionrecord.Point2
		var meshIdx []int
		trim, capSlack := 0.0, 0.0
		ringLoop := map[int]int{}
		for _, bi := range bandsOf[fi] {
			ringLoop[bands[bi].Loop()] = bi
		}
		for _, ui := range btopo.FaceUses[fi] {
			u := btopo.Uses[ui]
			ei := btopo.EdgeOf[ui]
			var poly []int
			switch {
			case ei >= 0:
				owner := btopo.Uses[btopo.Edges[ei][0]]
				poly = edgePoly[ei]
				if poly == nil {
					poly = []int{addVertex(owner.DirFrom, owner.StartBound()), addVertex(owner.DirTo, owner.EndBound())}
					edgePoly[ei] = poly
				}
				if !btopo.Forward(ui) {
					poly = slices.Clone(poly)
					slices.Reverse(poly)
				}
				if wm, ok := walls[owner.Face]; ok && brepgeom.IsRim(owner.Part) {
					trim = math.Max(trim, wm.Sag)
					loopSag[u.Loop] = math.Max(loopSag[u.Loop], wm.Sag)
					capSlack = proofbound.AbsSumUpper(capSlack, wm.CapSlack)
				}
			default:
				// An open use is a band's boundary. The band's cap contour
				// on this face is its whole ring, placed below; a segment of
				// a (pl) face on the band's side contour is a straight line
				// between its two held ends.
				if _, ok := ringLoop[u.Loop]; ok {
					continue
				}
				ring, sag, slack, ok := OpenRing(bp, bands, terminalPoly, fi, ui, u)
				if !ok {
					poly = []int{addVertex(u.DirFrom, u.StartBound()), addVertex(u.DirTo, u.EndBound())}
					break
				}
				poly = ring
				trim = math.Max(trim, sag)
				loopSag[u.Loop] = math.Max(loopSag[u.Loop], sag)
				capSlack = proofbound.AbsSumUpper(capSlack, slack)
			}
			for _, vi := range poly[:len(poly)-1] {
				local := e.Local(canon[vi])
				pts = append(pts, sectionrecord.Point2{U: local[0], V: local[1]})
				meshIdx = append(meshIdx, vi)
				loops[u.Loop] = append(loops[u.Loop], len(pts)-1)
			}
		}
		for _, bi := range bandsOf[fi] {
			loop := bands[bi].Loop()
			capPts, capV, sag, slack := bands[bi].CapRing()
			for j, p := range capPts {
				pts = append(pts, p)
				meshIdx = append(meshIdx, capV[j])
				loops[loop] = append(loops[loop], len(pts)-1)
			}
			trim = math.Max(trim, sag)
			loopSag[loop] = math.Max(loopSag[loop], sag)
			capSlack = proofbound.AbsSumUpper(capSlack, slack)
		}
		if err := tessellation.RequireLoopClearance(ctx, pts, loops, loopSag); err != nil {
			return nil, err
		}
		tris, err := triangulation.Triangulate(ctx, pts, loops)
		if err != nil {
			return nil, err
		}
		held := make([]r3.Vec, len(meshIdx))
		for i, v := range meshIdx {
			held[i] = mesh.Vertices[v]
		}
		rot, err := massmoment.PrismRotation(bp.Faces[fi].Frame, bp.Xform)
		if err != nil {
			return nil, err
		}
		clipped := slices.Clone(tris)
		// A band's allowances also read its facets at its own motion bounds, so a banded body keeps its facets.
		if len(bands) == 0 {
			if err := meshbool.FlipCollapsed(ctx, held, func(i int) sectionrecord.Point2 { return pts[i] }, rot, tris); err != nil {
				return nil, err
			}
		}
		for k, tri := range tris {
			a, b, c := meshIdx[tri[0]], meshIdx[tri[1]], meshIdx[tri[2]]
			if !f.Outward {
				b, c = c, b
			}
			if tri != clipped[k] {
				x, y, z := meshIdx[clipped[k][0]], meshIdx[clipped[k][1]], meshIdx[clipped[k][2]]
				if !f.Outward {
					y, z = z, y
				}
				undo[len(mesh.Triangles)] = [3]int{x, y, z}
			}
			topobuild.AddTriangle(mesh, [3]int{a, b, c}, face)
		}
		faceTrim[face] = trim
		faceAxial[face] = proofbound.AbsSumUpper(f.Z0Delta, f.Delta)
		faceCapSlack[face] = capSlack
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, capSlack)
	}
	if len(bands) > 0 {
		bump := func(f *topo.Face, v float64) { faceTrim[f] = math.Max(faceTrim[f], v) }
		if err := Emit(ctx, bands, bp, mesh, faceOfRole, bump); err != nil {
			return nil, err
		}
	}
	if err := emitBoxBevel(bp, mesh, faceOfRole, addVertex); err != nil {
		return nil, err
	}
	tessellation.UndoCostlySwaps(mesh.Vertices, mesh.Triangles, mesh.Source, store, undo)
	if bp.Xform.IsReflection() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	if err := topobuild.LiftAuditError(tessellation.RequireClosedMesh(mesh.Triangles)); err != nil {
		return nil, err
	}
	if len(bands) > 0 {
		// A band's strips and fans can collapse where its rings meet; the cap
		// blend mesh build refuses the same two faults (capblend.TessellateMesh).
		if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
			return nil, err
		}
		if err := tessellation.RequireCapBlendFacetAreas(mesh.Vertices, mesh.Triangles, "chamfered brep"); err != nil {
			return nil, err
		}
	}
	storeMax, err := tessellation.StoreMax(store)
	if err != nil {
		return nil, err
	}
	bounds, err := tessellation.FaceBounds(mesh.Triangles, mesh.Source, faceTrim, faceAxial, store, 0)
	if err != nil {
		return nil, err
	}
	for f, bound := range bounds {
		if stretch > 1 {
			bound = proofbound.ProductUpper(bound, stretch)
		}
		topobuild.SetFaceBound(mesh, f, bound)
	}
	if bp.InsetRim && mesh.Bound > chord {
		return nil, fmt.Errorf(`%w: the placed inset fillet exceeds the requested chord tolerance`, decaderr.ErrUnsupported)
	}
	if len(bands) == 0 {
		trim, axial, reach := faceTrim, faceAxial, store
		if stretch > 1 {
			trim, axial, reach = stretched(faceTrim, stretch), stretched(faceAxial, stretch), slices.Clone(store)
			for i := range reach {
				reach[i] = proofbound.ProductUpper(reach[i], stretch)
			}
		}
		mesh.SetPlanarRecord(tessellation.PlanarFacetRecord(mesh.Vertices, mesh.Triangles, mesh.Source, tessellation.OnPlane,
			trim, axial, reach, 0))
	}
	// An inset rim's areas are placed facet by facet (placedInsetAreas); every other record's area allowance is a
	// local one, which the placement stretches and whose surface it distorts.
	chargeAreas := func() {
		if bp.InsetRim || !(stretch > 1) {
			return
		}
		total := 0.0
		for _, area := range tessellation.FaceAreaUpper(mesh.Vertices, mesh.Triangles, mesh.Source, store) {
			total = proofbound.AbsSumUpper(total, area)
		}
		mesh.AreaSlack = proofbound.AbsSumUpper(proofbound.ProductUpper(stretch, mesh.AreaSlack),
			proofbound.ProductUpper(4*(stretch-1), total))
	}
	if !verifyAll {
		chargeAreas()
		return mesh, nil
	}

	// Occupied volume (tessellation §5's prism term applied per face): each
	// curved wall's circular-segment slivers over its height, each wall's
	// section band over its height, each planar face's level displacement over
	// its area, and every computed coordinate's swept volume. Absolute sums
	// throughout: an occupied-volume bound admits no cancellation.
	areaUpper := tessellation.FaceAreaUpper(mesh.Vertices, mesh.Triangles, mesh.Source, store)
	var terms, rest []float64
	var cells []topo.ErrorCell
	locating := proofbound.NewWorkBudget(ctx)
	for fi, f := range bp.Faces {
		face, err := faceOf(fi)
		if err != nil {
			return nil, err
		}
		if f.Planar() {
			region := tessellation.BrepPlanarDisplacement(f.Delta, btopo.Planar[fi])
			mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, region)
			term := proofbound.ProductUpper(f.Z0Delta, proofbound.AbsSumUpper(areaUpper[face], faceCapSlack[face], region))
			terms, rest = append(terms, term), append(rest, term)
			continue
		}
		w := btopo.Walls[fi]
		height := proofbound.UpRound(f.Z1 - f.Z0)
		moved := proofbound.AbsSumUpper(height, f.Z0Delta, f.Z1Delta)
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
			proofbound.ProductUpper(proofbound.SectionDisplacementLength(f.Delta, 1), moved))
		chorded := proofbound.ProductUpper(height, walls[fi].SegmentArea)
		section := proofbound.ProductUpper(moved, proofbound.SectionDisplacementArea(f.Delta, 1, proofbound.AbsSumUpper(w.Length, w.LengthBound)))
		terms, rest = append(terms, chorded, section), append(rest, section)
		if len(bands) == 0 {
			located, ok, err := walls[fi].ErrorCells(locating, f.Wall, mesh.Vertices, height, proofbound.AbsSumUpper(storeMax, f.Delta, f.Z0Delta, f.Z1Delta))
			if err != nil {
				return nil, err
			}
			if !ok {
				rest = append(rest, chorded)
			}
			cells = append(cells, located...)
		}
	}
	mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
		tessellation.StoreAreaAllow(mesh.Vertices, mesh.Triangles, store))
	chargeAreas()
	if len(bands) > 0 {
		// A band the cap-loop chamfer's occupied-volume proof does not admit
		// leaves the mesh export-only (agent-docs/tessellation-reach-design.md §7),
		// and the mesh boolean refuses it with the same reason.
		refusal, err := OccupiedVolumeAdmission(proofbound.NewWorkBudget(ctx), bp)
		if err != nil {
			return nil, err
		}
		if refusal != nil {
			mesh.SymDiffOK = false
			return mesh, nil //nolint:nilerr // refusal is the admission result; err was checked above
		}
		motion, err := Motion(ctx, bands, store, round)
		if err != nil {
			return nil, err
		}
		if !connectorsProven(bands) {
			// A reflex corner whose fan's stations are not proven to run in
			// order is not admitted either (tessellation-reach-design.md §7,
			// "Reflex connector"), so this mesh is export-only as well.
			mesh.SymDiffOK = false
			return mesh, nil
		}
		if bp.InsetRim {
			// Both planar caps have exact levels. All nonzero terms so
			// far are section slivers times a local swept height.
			if len(bands) != 1 || bands[0].fillet == nil || len(bp.Faces) != 10 ||
				bp.Faces[8].Z0Delta != 0 || bp.Faces[9].Z0Delta != 0 {
				return nil, fmt.Errorf(`%w: unexpected inset rim mesh`, decaderr.ErrUnsupported)
			}
			for i := range terms {
				terms[i] = proofbound.ProductUpper(terms[i], volume)
			}
			// Motion includes lift rounding already expressed in world
			// units. Scaling that summand too is conservative since
			// stretch is at least one. The fillet distance multiplies
			// the area of placed facets, so it too needs world units.
			areaUpper, err = placedInsetAreas(proofbound.NewWorkBudget(ctx), mesh, motion, store, stretch)
			if err != nil {
				return nil, err
			}
			for _, face := range bands[0].fillet.PatchFaces {
				d := bands[0].fillet.PatchEps[face]
				bands[0].fillet.PatchEps[face] = proofbound.ProductUpper(stretch, d)
			}
		}
		if storeMax, err = tessellation.StoreMax(motion); err != nil {
			return nil, err
		}
		terms = append(terms, VolumeTerms(bands, areaUpper)...)
		shift, corner, err := cornerCharges(proofbound.NewWorkBudget(ctx), bands, bp, btopo)
		if err != nil {
			return nil, err
		}
		if shift > 0 {
			storeMax = proofbound.AbsSumUpper(storeMax, shift)
		}
		if corner > 0 {
			terms = append(terms, corner)
		}
	}
	swept := proofbound.SweptVolumeAllow(storeMax, proofbound.PerturbedAreaUpper(mesh.Vertices, mesh.Triangles, storeMax))
	terms = append(terms, swept)
	total, err := tessellation.SymDiff(terms)
	if err != nil {
		return nil, err
	}
	if curvedMiterBands(bands) {
		total = boxVolume(mesh)
		if twist, ok := pairedBands(bp, bands); ok {
			total = math.Min(total, tubeVolume(mesh, proofbound.AbsSumUpper(mesh.Bound, twist)))
		}
		if proofbound.IsNonFinite(total) {
			// A box too large to state leaves the mesh export-only.
			mesh.SymDiffOK = false
			return mesh, nil
		}
	}
	// A placement scales every local volume by its determinant. A band's terms also read local lengths. An inset rim has
	// charged its own terms above.
	scale := 1.0
	if !bp.InsetRim {
		scale = volume
		if len(bands) > 0 && stretch > 1 {
			scale = proofbound.ProductUpper(scale, stretch)
		}
	}
	if scale > 1 {
		total = proofbound.ProductUpper(total, scale)
	}
	mesh.VolSymDiff = total
	mesh.SymDiffOK = true
	if len(cells) > 0 && !(bp.InsetRim && stretch > 1) {
		if cells, err = topo.MergeCells(locating, cells); err != nil {
			return nil, err
		}
		left := proofbound.AbsSumUpper(append(rest, swept)...)
		if scale > 1 {
			for i := range cells {
				cells[i].Volume = proofbound.ProductUpper(cells[i].Volume, scale)
			}
			left = proofbound.ProductUpper(left, scale)
		}
		mesh.Located = topo.NewLocatedError(mesh.Vertices, mesh.Triangles, total, cells, left)
	}
	return mesh, nil
}

// stretched is bounds with each figure widened by stretch.
func stretched(bounds map[*topo.Face]float64, stretch float64) map[*topo.Face]float64 {
	out := make(map[*topo.Face]float64, len(bounds))
	for f, d := range bounds {
		out[f] = proofbound.ProductUpper(d, stretch)
	}
	return out
}

// placedInsetAreas accumulates each face separately. A mesh Boolean can
// keep one face and discard another, so their area errors cannot cancel.
func placedInsetAreas(budget *proofbound.WorkBudget, mesh *topo.Mesh, motion, store []float64, stretch float64) (map[*topo.Face]float64, error) {
	if err := budget.Err(); err != nil {
		return nil, err
	}
	for i, d := range motion {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		motion[i] = proofbound.ProductUpper(stretch, max(d, store[i]))
	}
	if err := budget.Err(); err != nil {
		return nil, err
	}

	// The inset rim has ten record faces and four fillet patches.
	type interval struct{ lo, hi proofarith.DyAcc }
	sums := map[*topo.Face]*interval{}
	var faces []*topo.Face
	upper := map[*topo.Face]float64{}
	slack := proofbound.ProductUpper(stretch, mesh.AreaSlack)
	for i, tri := range mesh.Triangles {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		lo, hi, ok := tessellation.ChainSweepTriangleArea(mesh.Vertices, tri)
		if !ok {
			return nil, fmt.Errorf(`%w: cannot enclose a placed inset rim facet area`, decaderr.ErrUnsupported)
		}
		f := mesh.Source[i]
		if sums[f] == nil {
			faces = append(faces, f)
			sums[f] = &interval{}
		}
		sums[f].lo.Add(proofarith.MustDyOf(lo))
		sums[f].hi.Add(proofarith.MustDyOf(hi))
		a, b, c := tri[0], tri[1], tri[2]
		d := max(motion[a], motion[b], motion[c])
		allow := proofbound.PerturbedTriangleAreaAllow(mesh.Vertices[a], mesh.Vertices[b], mesh.Vertices[c], d)
		upper[f] = proofbound.AbsSumUpper(upper[f], hi, allow)
		// Bound both the comparison with the ideal polyhedron below
		// and motion of the retained part of each triangle.
		slack = proofbound.AbsSumUpper(slack, allow, allow)
	}
	if err := budget.Err(); err != nil {
		return nil, err
	}
	for _, f := range faces {
		s := sums[f]
		delta, ok := proofbound.AreaSlack(f.Area, f.AreaBound, s.lo.Rat(), s.hi.Rat())
		if !ok {
			return nil, fmt.Errorf(`%w: cannot enclose the placed inset rim area difference`, decaderr.ErrUnsupported)
		}
		// A straight fillet strip chords a quarter cylinder. Its width
		// varies as L−2r+2r cos(theta), so interpolating that concave
		// width and chording the arc can only reduce local area.
		// Placement may change the sign on part of the patch. Cover
		// area distortion on both the whole and retained portions of
		// each surface. The admitted map's area factor exceeds 1/2,
		// so twice the placed upper area bounds the local one.
		areas := proofbound.AbsSumUpper(f.Area, f.AreaBound, upper[f])
		distortion := proofbound.ProductUpper(4*(stretch-1), areas)
		slack = proofbound.AbsSumUpper(slack, delta, distortion)
	}
	if proofbound.IsNonFinite(slack) {
		return nil, fmt.Errorf(`%w: the placed inset rim has no finite mesh area allowance`, decaderr.ErrUnsupported)
	}
	mesh.AreaSlack = slack
	return upper, nil
}

// curvedMiterBands reports whether any band has a curved miter.
func curvedMiterBands(bands []Band) bool {
	for bi := range bands {
		if slices.Contains(bands[bi].curved, true) {
			return true
		}
	}
	return false
}

// pairedBands reports whether every held triangle pairs with a known piece of
// the body's boundary (agent-docs/modify-design.md Part L §7.1), and then the
// largest twist term of any cell. Every band must be a whole-loop fillet of a
// record with no shell or bevel of its own, with no reflex connector, no corner
// reach and no motion from the record, and with every walk ordered, every cell
// whole and every cap sample kept.
func pairedBands(bp breprecord.Payload, bands []Band) (float64, bool) {
	if bp.BoxBevel != nil || bp.BossShell != nil || bp.PocketShell != nil || bp.InsetRim {
		return 0, false
	}
	twist := 0.0
	for bi := range bands {
		bc := &bands[bi]
		if bc.partial != nil || bc.fillet == nil || bc.fillet.Unpaired || bc.near != nil || bc.band.Motion.Volume != 0 {
			return 0, false
		}
		for _, join := range bc.lm.Joins {
			if join.Arc {
				return 0, false
			}
		}
		if _, capV, _, _ := bc.CapRing(); len(capV) != len(bc.capV) {
			return 0, false
		}
		twist = math.Max(twist, bc.fillet.Twist)
	}
	return twist, true
}

// tubeVolume bounds the volume of the symmetric difference of the body and the
// mesh of paired bands. The mesh maps onto the body's boundary, edge by edge in
// one direction, with no point moving further than d, so a point further than d
// from every triangle is inside both or neither. The points within d of a
// triangle of area A and perimeter P have volume 2dA + (pi/2)d²P + (4pi/3)d³.
func tubeVolume(mesh *topo.Mesh, d float64) float64 {
	perimeters := 0.0
	for _, t := range mesh.Triangles {
		a, b, c := mesh.Vertices[t[0]], mesh.Vertices[t[1]], mesh.Vertices[t[2]]
		perimeters = proofbound.UpRound(perimeters + (b.Sub(a).Len()+c.Sub(b).Len()+a.Sub(c).Len())*(1+1e-12))
	}
	d2 := proofbound.ProductUpper(d, d)
	ball := proofbound.ProductUpper(proofbound.UpRound(4*math.Pi/3), proofbound.ProductUpper(d2, d))
	return proofbound.AbsSumUpper(
		proofbound.ProductUpper(proofbound.ProductUpper(2, d), proofbound.PerturbedAreaUpper(mesh.Vertices, mesh.Triangles, 0)),
		proofbound.ProductUpper(proofbound.ProductUpper(proofbound.UpRound(math.Pi/2), d2), perimeters),
		proofbound.ProductUpper(float64(len(mesh.Triangles)), ball))
}

// boxVolume bounds the volume of the symmetric difference of the body and the
// mesh by that of one box holding both: the mesh's own box grown on every side
// by the mesh bound, within which every point of the body's boundary
// stands of the mesh. Beside a curved miter the fillet's cells carry no
// slice-by-slice volume proof, and this needs none.
func boxVolume(mesh *topo.Mesh) float64 {
	if len(mesh.Vertices) == 0 {
		return math.Inf(1)
	}
	lo, hi := mesh.Vertices[0], mesh.Vertices[0]
	for _, v := range mesh.Vertices {
		lo = r3.Vec{X: math.Min(lo.X, v.X), Y: math.Min(lo.Y, v.Y), Z: math.Min(lo.Z, v.Z)}
		hi = r3.Vec{X: math.Max(hi.X, v.X), Y: math.Max(hi.Y, v.Y), Z: math.Max(hi.Z, v.Z)}
	}
	side := func(a, b float64) float64 {
		return proofbound.AbsSumUpper(proofbound.UpRound(b-a), mesh.Bound, mesh.Bound)
	}
	return proofbound.ProductUpper(proofbound.ProductUpper(side(lo.X, hi.X), side(lo.Y, hi.Y)), side(lo.Z, hi.Z))
}
