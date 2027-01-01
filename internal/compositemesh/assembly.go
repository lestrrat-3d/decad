package compositemesh

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/keptmesh"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Assembly holds only per-call station and proof state. The root caller keeps
// ownership of the live mesh handle, each span build, and the body audit.
type Assembly struct {
	mesh            *topo.Mesh
	byRole          map[string]*topo.Face
	join            [][]int
	joinBound       [][]float64
	triangleSpan    []int
	spanCount       int
	profileSamples  int
	closed          bool
	surface         bool
	freeformTarget  float64
	budget          *proofbound.WorkBudget
	resolve         ResolveRevolve
	verifyBoundary  bool
	verifyAll       bool
	coordinateBound float64
	xform           r3.Transform // the placement of every span
	keep            *keeper
	places          places
	// JointGap is how far the pieces of a rounded path may lie apart at a joint, beyond their own bounds.
	JointGap float64
}

// NewAssembly prepares the existing station table after the root mesh and
// operation budget have been created.
func NewAssembly(mesh *topo.Mesh, byRole map[string]*topo.Face, spanCount, profileSamples int,
	closed, surface bool, xform r3.Transform, freeformTarget float64, budget *proofbound.WorkBudget,
	resolve ResolveRevolve, verifyBoundary, verifyAll bool) *Assembly {
	stations := spanCount + 1
	if closed {
		stations = spanCount
	}
	a := &Assembly{
		mesh: mesh, byRole: byRole, spanCount: spanCount, profileSamples: profileSamples,
		closed: closed, surface: surface, xform: xform, freeformTarget: freeformTarget,
		budget: budget, resolve: resolve, verifyBoundary: verifyBoundary, verifyAll: verifyAll,
		join: make([][]int, stations), joinBound: make([][]float64, stations),
	}
	if freeformTarget == 0 {
		a.keep = &keeper{}
	}
	for i := range a.join {
		a.join[i] = make([]int, profileSamples)
		a.joinBound[i] = make([]float64, profileSamples)
		for j := range a.join[i] {
			a.join[i][j] = -1
		}
	}
	return a
}

// Append joins one root-built span node to the destination mesh in span order.
func (a *Assembly) Append(ctx context.Context, i int, span sweeprecord.SpanPayload,
	piece *topo.Mesh, vertexBounds []float64) error {
	start, end, spanCoordinateBound, err := SpanRings(ctx, span, piece,
		a.profileSamples, a.freeformTarget, a.resolve)
	if err != nil {
		return fmt.Errorf(`sweep path span %d: %w`, i, err)
	}
	var unplaced []r3.Vec
	if a.keep != nil {
		if unplaced = a.keep.piece(span, piece, a.profileSamples); unplaced == nil {
			a.keep = nil
		}
	}
	add := func(j int) {
		a.mesh.Vertices = append(a.mesh.Vertices, piece.Vertices[j])
		if a.keep != nil {
			a.keep.unplaced = append(a.keep.unplaced, unplaced[j])
		}
	}
	local := make([]int, len(piece.Vertices))
	for j := range local {
		local[j] = -1
	}
	maxMove := 0.0
	endSection := i + 1
	if a.closed && endSection == a.spanCount {
		endSection = 0
	}
	for station := range a.profileSamples {
		if err := a.budget.Step(); err != nil {
			return err
		}
		for _, boundary := range []struct {
			section int
			index   int
		}{{i, start[station]}, {endSection, end[station]}} {
			shared := a.join[boundary.section][station]
			if shared < 0 {
				shared = len(a.mesh.Vertices)
				add(boundary.index)
				a.join[boundary.section][station] = shared
				a.joinBound[boundary.section][station] = vertexBounds[boundary.index]
			} else if a.mesh.Vertices[shared] != piece.Vertices[boundary.index] {
				delta2, ok := proofarith.DySquaredDistance3(
					a.mesh.Vertices[shared].X, a.mesh.Vertices[shared].Y, a.mesh.Vertices[shared].Z,
					piece.Vertices[boundary.index].X, piece.Vertices[boundary.index].Y, piece.Vertices[boundary.index].Z)
				if !ok {
					return fmt.Errorf(`%w: a shared sweep station has no finite displacement`, decaderr.ErrUnsupported)
				}
				move := proofarith.DySqrtUp(delta2)
				if proofbound.IsNonFinite(move) ||
					move > proofbound.AbsSumUpper(a.joinBound[boundary.section][station], vertexBounds[boundary.index], a.JointGap) {
					return fmt.Errorf(`%w: adjacent sweep spans disagree on profile station %d at section %d`,
						decaderr.ErrUnsupported, station, boundary.section)
				}
				maxMove = max(maxMove, move)
			}
			local[boundary.index] = shared
		}
	}
	// A vertex only a dropped internal cap uses (an axial span's disc pole,
	// agent-docs/sweep-design.md §19.4) never enters the mesh.
	used := make([]bool, len(piece.Vertices))
	// faces holds the composite face of each face of the piece, nil for a dropped cap.
	faces := map[*topo.Face]*topo.Face{}
	roles := map[*topo.Face]string{} // the composite role of each face of the piece
	for t, triangle := range piece.Triangles {
		source := piece.Source[t]
		face, seen := faces[source]
		if !seen {
			role, err := SpanFaceRole(source, i, span.ReverseArcCaps)
			if err != nil {
				return err
			}
			if !a.dropsCap(role, i) {
				var ok bool
				if face, ok = a.byRole[role]; !ok {
					return fmt.Errorf(`%w: the composite sweep carries no face for role %q`, decaderr.ErrDegenerate, role)
				}
				bound, ok := piece.FaceBound[source]
				if !ok {
					return fmt.Errorf(`%w: sweep path span %d has no source bound for role %q`, decaderr.ErrUnsupported, i, role)
				}
				topobuild.SetFaceBound(a.mesh, face, proofbound.AbsSumUpper(bound, maxMove))
			}
			faces[source], roles[source] = face, role
		}
		if face == nil {
			continue
		}
		for _, v := range triangle {
			used[v] = true
		}
	}
	for j := range piece.Vertices {
		if err := a.budget.Step(); err != nil {
			return err
		}
		if local[j] < 0 && used[j] {
			local[j] = len(a.mesh.Vertices)
			add(j)
		}
	}
	a.coordinateBound = max(a.coordinateBound, proofbound.AbsSumUpper(spanCoordinateBound, maxMove))
	at := make([]int, len(piece.Triangles))
	for t, triangle := range piece.Triangles {
		if err := a.budget.Step(); err != nil {
			return err
		}
		face := faces[piece.Source[t]]
		if face == nil {
			at[t] = -1
			continue
		}
		at[t] = len(a.mesh.Triangles)
		topobuild.AddTriangle(a.mesh, [3]int{local[triangle[0]], local[triangle[1]], local[triangle[2]]}, face)
		if a.keep != nil {
			a.keep.triangle(roles[piece.Source[t]])
		}
		if len(a.mesh.Triangles) > MaxFacets {
			return proofbound.WithWorkLimit(fmt.Errorf(`%w: the composite sweep mesh exceeds the fixed facet ceiling`, decaderr.ErrUnsupported),
				"mesh_facets", uint64(len(a.mesh.Triangles)), MaxFacets)
		}
		a.triangleSpan = append(a.triangleSpan, i)
	}
	if a.verifyAll {
		if !piece.SymDiffOK {
			return fmt.Errorf(`%w: sweep path span %d has no occupied-volume proof`, decaderr.ErrUnsupported, i)
		}
		areaMove := revolvemesh.CoordinateAreaAllow(piece.Vertices, piece.Triangles, maxMove)
		volumeMove := proofbound.SweptVolumeAllow(maxMove,
			proofbound.PerturbedAreaUpper(piece.Vertices, piece.Triangles, maxMove))
		a.mesh.AreaSlack = proofbound.AbsSumUpper(a.mesh.AreaSlack, piece.AreaSlack, areaMove)
		a.mesh.VolSymDiff = proofbound.AbsSumUpper(a.mesh.VolSymDiff, piece.VolSymDiff, volumeMove)
		a.places.add(piece, at, local, volumeMove)
	}
	return nil
}

// BeforeBodyAudit publishes the coordinate bound only after all four proof
// values are finite. Root then performs its body-kind audit.
func (a *Assembly) BeforeBodyAudit() error {
	if proofbound.IsNonFinite(a.mesh.Bound) || proofbound.IsNonFinite(a.coordinateBound) ||
		proofbound.IsNonFinite(a.mesh.AreaSlack) || proofbound.IsNonFinite(a.mesh.VolSymDiff) {
		return fmt.Errorf(`%w: the composite sweep mesh has no finite proof bound`, decaderr.ErrUnsupported)
	}
	a.mesh.CoordBound = a.coordinateBound
	return nil
}

// AfterBodyAudit preserves the separate final audit budget and publishes the
// occupied-volume flag only after all required audits pass.
func (a *Assembly) AfterBodyAudit(ctx context.Context) error {
	if !a.surface {
		if err := topobuild.LiftAuditError(tessellation.RequireVertexLinks(ctx,
			len(a.mesh.Vertices), a.mesh.Triangles)); err != nil {
			return err
		}
	}
	coord, room := a.coordinateBound, &keptmesh.Room{Area: a.coordinateBound}
	if a.keep != nil {
		for _, v := range a.keep.unplaced {
			a.keep.coordMax = max(a.keep.coordMax, proofbound.VecMaxAbs(v))
		}
		room.Area = max(coord, keptmesh.RoomFor(coord, a.keep.coordMax, a.xform))
	}
	// The pair tests can only refuse the mesh, so a modeling operation
	// leaves them to Document.Verify (topo.SettleMeshChecks). The work ceiling
	// stays here, because that refusal is what chords an operand coarser.
	verts, tris, spanOf := a.mesh.Vertices, a.mesh.Triangles, a.triangleSpan
	var boxes [][2]r3.Vec
	if a.verifyBoundary {
		verts, tris = slices.Clone(verts), slices.Clone(tris)
		boxes = make([][2]r3.Vec, len(tris))
		for i, tri := range tris {
			boxes[i] = meshbool.TriBox(verts, tri)
		}
	}
	// The held check outlives the assembly, so it must not reach a.
	boundary := a.verifyBoundary
	prove := func(ctx context.Context, delta float64) (pairs compositesweep.CrossSpanPairs, err error) {
		budget := proofbound.NewWorkBudget(ctx)
		if err := revolvemesh.CheckRevolveFacetAreas(budget, verts, tris, delta); err != nil || !boundary {
			return pairs, err
		}
		return compositesweep.ListCrossSpanPairs(budget, boxes, tris, spanOf, delta)
	}
	pairs, err := prove(ctx, room.Area)
	if err != nil && room.Area > coord && ctx.Err() == nil {
		room.Area = coord
		pairs, err = prove(ctx, coord)
	}
	if err != nil {
		return err
	}
	if a.verifyBoundary {
		held := room.Area
		if a.keep != nil {
			room.Admits = crossSpansAdmitted(a.keep.unplaced, tris, spanOf)
		}
		room.HoldApart(coord, func(ctx context.Context, delta float64) error {
			pairs := pairs
			if delta != held {
				var err error
				if pairs, err = prove(ctx, delta); err != nil {
					return err
				}
			}
			return pairs.AuditMesh(proofbound.NewWorkBudget(ctx), verts, tris, spanOf)
		})
		if err := topo.SettleMeshChecks(ctx, []*topo.HeldCheck{room.Check}); err != nil {
			return err
		}
	}
	volume := 0.0
	if !a.surface {
		var ok bool
		if volume, ok = enclosed(a.mesh.Vertices, a.mesh.Triangles); !ok {
			return fmt.Errorf(`%w: the composite sweep mesh does not enclose a positive volume`, decaderr.ErrUnsupported)
		}
	}
	if a.keep != nil {
		a.keep.rooms, a.keep.volume = append(a.keep.rooms, room), volume
	}
	a.mesh.SymDiffOK = a.verifyAll && !a.surface
	if a.verifyAll {
		a.mesh.SetSlackRuns(a.places.runs)
	}
	if a.mesh.SymDiffOK {
		a.mesh.Located = a.places.located(a.mesh)
	}
	return nil
}

// dropsCap reports whether span i's triangles of role belong to a cap the
// composite mesh omits: every internal cap, both caps of a closed path, and
// the outer caps of a surface result.
func (a *Assembly) dropsCap(role string, i int) bool {
	return a.closed && (role == provenance.RoleCapStart || role == provenance.RoleCapEnd) ||
		role == provenance.RoleCapStart && (a.surface || i != 0) ||
		role == provenance.RoleCapEnd && (a.surface || i != a.spanCount-1)
}
