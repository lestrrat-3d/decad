package stackedrecord

import (
	"context"
	"fmt"
	"math"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/triangulation"

	"github.com/lestrrat-3d/decad/internal/survey2d"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/units"
)

// Tessellate builds the stacked record's mesh from the body's own face nodes.
// limits is keyed by column, whose one chording every slab and patch shares.
func Tessellate(ctx context.Context, body *topo.Body, sp Payload, chord float64, limits tessellation.LoopLimits, proveVolume bool) (*topo.Mesh, error) {
	if !sp.OpposedSectionExact() {
		return nil, fmt.Errorf(`%w: opposed holes at a stacked interface carry section displacement`, decaderr.ErrUnsupported)
	}
	if err := Falsify(ctx, Record{Slabs: sp.Slabs, Interfaces: sp.Interfaces}); err != nil {
		return nil, err
	}
	columns, bySlab, err := sp.Columns()
	if err != nil {
		return nil, err
	}
	base := sp.OuterPrism()
	lift := 1.0
	if sp.RepeatInsetLocal > 0 {
		lift = base.LiftFactor()
	}
	budget := chord
	if sp.SectionDelta > 0 {
		budget = freeform.DownRound(freeform.DownRound(chord - sp.SectionDelta))
		if lift > 1 {
			budget = freeform.DownRound(budget / lift)
		}
		if budget <= 0 {
			return nil, fmt.Errorf(`%w: requested tolerance %s leaves no chord budget above the body's own section displacement %s`,
				decaderr.ErrUnsupported, units.Millimeters(chord), units.Millimeters(sp.SectionDelta))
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
			return nil, fmt.Errorf(`%w: a stacked prism has no face for role %q`, decaderr.ErrDegenerate, role)
		}
		return face, nil
	}
	mesh := new(topo.Mesh)
	work := freeform.NewFreeformWork()
	var vertexStore []float64
	faceTrim := map[*topo.Face]float64{}
	faceAxial := map[*topo.Face]float64{}
	var section []sectionrecord.Point2 // each vertex's point of the section
	undo := map[int][3]int{}           // each swapped facet as it was clipped
	addVertex := func(p sectionrecord.Point2, z float64, source proofbound.WalkEndBound) int {
		v := base.Point(p.U, p.V, z)
		mesh.Vertices, section = append(mesh.Vertices, v), append(section, p)
		sample := proofbound.WalkEndBoundAllow(source)
		if lift > 1 {
			sample = proofbound.ProductUpper(lift, sample)
		}
		vertexStore = append(vertexStore, proofbound.AbsSumUpper(sample,
			base.PointRound(p.U, p.V, z, v)))
		return len(mesh.Vertices) - 1
	}
	rings := make([]tessellation.StackedRing[*topo.Face], len(columns))
	shapes := make([]tessellation.LoopShape, len(columns))
	// chords holds, per circular chord, what the located volume error and the area shares read of it.
	var chords []wallChord
	for ci, col := range columns {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		first, last := sp.Slabs[col.Start], sp.Slabs[col.End]
		tol, stored := limits.Chord(ci, budget), len(vertexStore)
		cl, err := tessellation.ChordLoop(ctx, col.Loop, tol, last.Z1-first.Z0, work, nil, col.LoopIndex,
			func(w survey2d.SideWalk) (*topo.Face, error) {
				return faceOfRole(fmt.Sprintf("slab(%d).region(%d).side(%d,%d)",
					col.Start, col.Region, col.LoopIndex, w.Segs[0]))
			}, stationbound.ChordStationBound)
		if err != nil {
			return nil, err
		}
		r := &rings[ci]
		r.Samples, r.Faces, r.Sag = cl.Samples, cl.FaceOf, cl.MaxSag
		r.SegmentArea, r.Walks, r.PerimeterUpper = cl.SegmentArea, cl.Walks, cl.PerimeterUpper
		r.Bottom = make([]int, len(cl.Samples))
		r.Top = make([]int, len(cl.Samples))
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, cl.WallSlack, cl.CapSlack, cl.CapSlack)
		for j, p := range cl.Samples {
			r.Bottom[j] = addVertex(p, first.Z0, cl.BoundOf[j])
			r.Top[j] = addVertex(p, last.Z1, cl.BoundOf[j])
		}
		shapes[ci] = cl.Shape(ci, tol, vertexStore[stored:], sp.SectionDelta)
		for j, face := range cl.FaceOf {
			next := (j + 1) % len(cl.Samples)
			if len(cl.SliverOf) == len(cl.Samples) && cl.SliverOf[j] > 0 {
				chords = append(chords, wallChord{
					facet: len(mesh.Triangles), bottom: r.Bottom[j], next: r.Bottom[next], top: r.Top[j], topNext: r.Top[next],
					sag: cl.SagOf[j], sliver: cl.SliverOf[j], wall: cl.WallOf[j], height: last.Z1 - first.Z0,
				})
			}
			topobuild.AddTriangle(mesh, [3]int{r.Bottom[j], r.Bottom[next], r.Top[next]}, face)
			topobuild.AddTriangle(mesh, [3]int{r.Bottom[j], r.Top[next], r.Top[j]}, face)
			faceTrim[face] = math.Max(faceTrim[face], cl.SagOf[j])
			faceAxial[face] = math.Max(first.Z0Delta, last.Z1Delta)
		}
	}
	storeMax, err := tessellation.StoreMax(vertexStore)
	if err != nil {
		return nil, err
	}
	for _, slabColumns := range bySlab {
		columnsInSlab := make([]int, len(slabColumns))
		slabShapes := make([]tessellation.LoopShape, len(slabColumns))
		for i, entry := range slabColumns {
			columnsInSlab[i], slabShapes[i] = entry.Column, shapes[entry.Column]
		}
		if err := tessellation.StackedSlabClearance(ctx, rings, columnsInSlab, tessellation.RequireShapesClear(slabShapes)); err != nil {
			return nil, err
		}
	}
	// Every column ring carries its loop's own material winding: an outer
	// column runs CCW, a hole column CW. A patch triangulates its outer CCW and
	// its holes CW, so a ring whose column winding differs from the role it
	// plays in the patch is read reversed; a -N patch flips its triangles.
	emitPatch := func(face *topo.Face, loops []PatchLoop, reverseFace bool, axial float64) error {
		patchLoops := make([]tessellation.StackedPatchLoop, len(loops))
		patchShapes := make([]tessellation.LoopShape, len(loops))
		for i, loop := range loops {
			patchLoops[i] = tessellation.StackedPatchLoop{
				Column: loop.Column, Top: loop.Top, Outer: loop.Outer,
				ColumnOuter: columns[loop.Column].LoopIndex == 0,
			}
			patchShapes[i] = shapes[loop.Column]
			if patchLoops[i].ColumnOuter != loop.Outer {
				patchShapes[i].SagOf = nil // the patch reads the ring reversed
			}
		}
		patch, err := tessellation.StackedPatchTriangles(ctx, rings, patchLoops, reverseFace,
			tessellation.RequireShapesClear(patchShapes), triangulation.Triangulate)
		if err != nil {
			return err
		}
		rot, err := massmoment.PrismRotation(base.Frame, base.Xform)
		if err != nil {
			return err
		}
		clipped := slices.Clone(patch.Triangles)
		if err := meshbool.FlipCollapsed(ctx, mesh.Vertices,
			func(v int) sectionrecord.Point2 { return section[v] }, rot, patch.Triangles); err != nil {
			return err
		}
		for k, tri := range patch.Triangles {
			if tri != clipped[k] {
				undo[len(mesh.Triangles)] = clipped[k]
			}
			topobuild.AddTriangle(mesh, tri, face)
		}
		faceTrim[face] = math.Max(faceTrim[face], patch.Sag)
		faceAxial[face] = axial
		return nil
	}
	capLoops := func(slabColumns []SlabLoop, region int, top bool) []PatchLoop {
		var loops []PatchLoop
		for _, e := range slabColumns {
			if e.Region != region {
				continue
			}
			loops = append(loops, PatchLoop{Column: e.Column, Top: top, Outer: e.Loop == 0})
		}
		return loops
	}
	first, last := sp.Slabs[0], sp.Slabs[len(sp.Slabs)-1]
	for _, end := range []struct {
		slab    int
		role    string
		top     bool
		reverse bool
		axial   float64
	}{{0, provenance.RoleCapStart, false, true, first.Z0Delta}, {len(sp.Slabs) - 1, provenance.RoleCapEnd, true, false, last.Z1Delta}} {
		for r := range sp.Slabs[end.slab].Regions {
			face, err := stackedCapFace(body, sp, faceOfRole, end.role, end.slab, r)
			if err != nil {
				return nil, err
			}
			if err := emitPatch(face, capLoops(bySlab[end.slab], r, end.top), end.reverse, end.axial); err != nil {
				return nil, err
			}
		}
	}
	for k := range sp.Interfaces {
		patches, err := sp.InterfacePatches(columns, bySlab, k)
		if err != nil {
			return nil, err
		}
		for _, patch := range patches {
			face, err := faceOfRole(patch.Role)
			if err != nil {
				return nil, err
			}
			if err := emitPatch(face, patch.Loops, !patch.Floor, sp.Slabs[k].Z1Delta); err != nil {
				return nil, err
			}
		}
	}
	tessellation.UndoCostlySwaps(mesh.Vertices, mesh.Triangles, mesh.Source, vertexStore, undo)
	if base.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	if err := topobuild.LiftAuditError(tessellation.RequireClosedMesh(mesh.Triangles)); err != nil {
		return nil, err
	}
	if lift > 1 {
		for face, sag := range faceTrim {
			faceTrim[face] = proofbound.ProductUpper(lift, sag)
		}
	}
	bounds, err := tessellation.FaceBounds(mesh.Triangles, mesh.Source, faceTrim, faceAxial, vertexStore, sp.SectionDelta)
	if err != nil {
		return nil, err
	}
	for face, bound := range bounds {
		topobuild.SetFaceBound(mesh, face, bound)
	}
	if sp.RepeatInsetLocal > 0 && mesh.Bound > chord {
		return nil, fmt.Errorf("%w: placed tube lining exceeds the requested mesh tolerance", decaderr.ErrUnsupported)
	}
	if !proveVolume {
		return mesh, nil
	}
	columnHeights := make([]float64, len(columns))
	for i, column := range columns {
		columnHeights[i] = sp.Slabs[column.End].Z1 - sp.Slabs[column.Start].Z0
	}
	slabHeights := make([]float64, len(sp.Slabs))
	slabColumns := make([][]int, len(bySlab))
	for k, slab := range sp.Slabs {
		slabHeights[k] = slab.Z1 - slab.Z0
		slabColumns[k] = make([]int, len(bySlab[k]))
		for i, entry := range bySlab[k] {
			slabColumns[k][i] = entry.Column
		}
	}
	proof := tessellation.ProveStacked(tessellation.StackedProofInput[*topo.Face]{
		Rings: rings, ColumnHeights: columnHeights, SlabHeights: slabHeights,
		SlabColumns: slabColumns, SectionDelta: sp.SectionDelta,
		Faces: topobuild.Faces(body), Source: mesh.Source, FaceAxial: faceAxial,
		IsPlanar: func(face *topo.Face) bool { _, ok := face.Surface.(surfacegeom.Plane); return ok },
		Vertices: mesh.Vertices, Triangles: mesh.Triangles,
		Store: vertexStore, StoreMax: storeMax, AreaSlack: mesh.AreaSlack,
	})
	mesh.AreaSlack = proof.AreaSlack
	if lift > 1 {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		// The local arc and its chord need not stretch by the same
		// factor. Bound their area changes separately (modify §8).
		areaScale := proofbound.ProductUpper(lift, lift)
		volumeScale := proofbound.ProductUpper(areaScale, lift)
		areas := proofbound.AbsSumUpper(body.Area.Value.Base(), body.Area.Bound.Base(), proof.PerturbedAreaUpper)
		mesh.AreaSlack = proofbound.AbsSumUpper(proofbound.ProductUpper(areaScale, mesh.AreaSlack),
			proofbound.ProductUpper(2*(lift-1), areas))
		if proofbound.IsNonFinite(mesh.AreaSlack) {
			return nil, fmt.Errorf("%w: unbounded placed lining mesh area", decaderr.ErrUnsupported)
		}
		// Store and section terms already include world-space charges.
		// Scaling them too is conservative because lift is at least one.
		for i, term := range proof.Terms {
			proof.Terms[i] = proofbound.ProductUpper(volumeScale, term)
		}
	}
	total, err := tessellation.SymDiff(proof.Terms)
	if err != nil {
		return nil, err
	}
	mesh.VolSymDiff = total
	mesh.SymDiffOK = true
	// A lifted stack scales its terms, and the chords' own figures no longer say where they lie.
	if !(lift > 1) {
		runs := make([]topo.SlackRun, 0, len(chords))
		for _, c := range chords {
			if c.wall > 0 {
				runs = append(runs, topo.SlackRun{First: c.facet, Size: 2, Count: 1, Each: c.wall, Along: true,
					Low: [2]int{c.bottom, c.next}, High: [2]int{c.top, c.topNext}})
			}
		}
		mesh.SetSlackRuns(runs)
		reach := proofbound.AbsSumUpper(storeMax, sp.SectionDelta)
		for _, slab := range sp.Slabs {
			reach = proofbound.AbsSumUpper(reach, slab.Z0Delta, slab.Z1Delta)
		}
		// ProveStacked states two terms a slab first: its chords' slivers, which the cells hold, and its section's.
		var rest []float64
		for i, term := range proof.Terms {
			if i >= 2*len(sp.Slabs) || i%2 == 1 {
				rest = append(rest, term)
			}
		}
		if mesh.Located, err = locatedError(ctx, mesh, chords, reach, total, proofbound.AbsSumUpper(rest...)); err != nil {
			return nil, err
		}
	}
	return mesh, nil
}

// stackedCapFace is the cap face with the given role over one region. A
// stack has one cap of each role. A prism group has one per region under the
// same role, so its cap is the one sharing an edge with a wall the build
// named for that region (slab(k).region(r).side(i,j)).
func stackedCapFace(body *topo.Body, sp Payload, faceOfRole func(string) (*topo.Face, error), role string, slab, region int) (*topo.Face, error) {
	if !sp.IsGroup() {
		return faceOfRole(role)
	}
	prefix := fmt.Sprintf("slab(%d).region(%d).", slab, region)
	for _, face := range topobuild.Faces(body) {
		if !faceHasRole(face, role) {
			continue
		}
		for _, l := range face.Loops {
			for _, ce := range l.CoEdges {
				for _, nb := range ce.Edge.Faces {
					if nb == face {
						continue
					}
					for _, origin := range nb.Origins {
						if strings.HasPrefix(origin.Role, prefix) {
							return face, nil
						}
					}
				}
			}
		}
	}
	return nil, fmt.Errorf(`%w: a prism group has no %s face for region %d`, decaderr.ErrDegenerate, role, region)
}

func faceHasRole(face *topo.Face, role string) bool {
	for _, origin := range face.Origins {
		if origin.Role == role {
			return true
		}
	}
	return false
}
