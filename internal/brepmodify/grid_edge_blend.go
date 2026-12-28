package brepmodify

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// gridEdgeBlend reads the orthogonal source in slabs normal to the edge.
// One convex corner of the matching slab becomes a quarter arc or a bevel.
// The slabs are then assembled on the source's recorded placement.
func gridEdgeBlend(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, edges []*topo.Edge,
	size, sizeDelta float64, fillet bool) (*topo.Body, bool, error) {
	if len(edges) != 1 || !edges[0].Convex || !(size > 0) || sizeDelta != 0 {
		return nil, false, nil
	}
	mesh, pose, edge, err := gridEdgeSource(ctx, env, hooks, body, edges[0], fillet)
	if err != nil || mesh == nil {
		return nil, false, err
	}
	a, b := edge.Start.Position, edge.End.Position
	left, right := [3]float64{a.X, a.Y, a.Z}, [3]float64{b.X, b.Y, b.Z}
	axis := -1
	for k := range left {
		if left[k] != right[k] {
			if axis >= 0 {
				return nil, false, nil
			}
			axis = k
		}
	}
	if axis < 0 {
		return nil, false, nil
	}
	u, v := (axis+1)%3, (axis+2)%3
	corner := sectionrecord.Point2{U: left[u], V: left[v]}
	low, high := min(left[axis], right[axis]), max(left[axis], right[axis])

	grid, err := orthoshell.NewSections(mesh.Vertices, mesh.Triangles)
	if err != nil {
		return nil, false, ctx.Err()
	}
	coords := make([]float64, len(mesh.Vertices))
	for i, p := range mesh.Vertices {
		coords[i] = [3]float64{p.X, p.Y, p.Z}[axis]
	}
	slices.Sort(coords)
	coords = slices.Compact(coords)

	var sections []momentinput.Profile
	var levels []stackedrecord.UnionLevel
	var reach [][]int
	level := func(c float64) stackedrecord.UnionLevel {
		return stackedrecord.UnionLevel{Exact: proofarith.FloatRat(c), Held: c}
	}
	levels = append(levels, level(coords[0]))
	found, segments := false, 0
	budget := proofbound.NewWorkBudget(ctx)
	for i, z0 := range coords[:len(coords)-1] {
		if err := budget.Step(); err != nil {
			return nil, false, ctx.Err()
		}
		z1 := coords[i+1]
		loops, err := grid.Loops(axis, z0+(z1-z0)/2, u, v)
		if err != nil || len(loops) != 1 {
			return nil, false, ctx.Err()
		}
		section := gridSection(loops[0])
		if low < z1 && high > z0 {
			if z0 < low || z1 > high {
				return nil, false, nil
			}
			blended, ok := blendGridCorner(budget, section, corner, size, fillet)
			if !ok {
				return nil, false, ctx.Err()
			}
			section, found = blended, true
		}
		if len(sections) != 0 && momentinput.RecordsEqual(sections[len(sections)-1], section) {
			levels[len(levels)-1] = level(z1)
			continue
		}
		segments += len(section.Outer.Segments)
		if segments > stackedunion.MaxManySegments {
			return nil, false, nil
		}
		reach = append(reach, []int{len(sections)})
		sections = append(sections, section)
		levels = append(levels, level(z1))
	}
	if !found {
		return nil, false, nil
	}
	direction := func(k int) r3.Vec {
		var c [3]float64
		c[k] = 1
		return r3.NewVec(c[0], c[1], c[2])
	}
	frame, err := r3.NewFrame(r3.Vec{}, direction(u), direction(v))
	if err != nil {
		return nil, false, nil //nolint:nilerr // A frame the grid cannot use declines this optional route.
	}
	base := prismrecord.Payload{Frame: frame, Xform: pose}
	payload, ok, err := stackedunion.Many(ctx, budget, base, sections, nil, levels, reach, nil, nil, false)
	if err != nil || !ok {
		return nil, false, err
	}
	bp, ok := payload.(breprecord.Payload)
	if !ok || !nameGridBlend(&bp, fillet) {
		return nil, false, nil
	}
	bp.GridEdgeBlend = true
	out, err := prismboolean.AnalyticBody(ctx, env, bp)
	if err != nil {
		return nil, false, ctx.Err()
	}
	return out, true, nil
}

// nameGridBlend marks the new swept faces. All original grid walls are
// axis-square planes, so only the new connector is circular or oblique.
func nameGridBlend(bp *breprecord.Payload, fillet bool) bool {
	found := false
	for i, face := range bp.Faces {
		switch wall := face.Wall.(type) {
		case sectionrecord.ArcSeg:
			if fillet {
				bp.Faces[i].Blend, found = blendKindFillet, true
			}
		case sectionrecord.LineSeg:
			if !fillet && wall.Start.U != wall.End.U && wall.Start.V != wall.End.V {
				bp.Faces[i].Blend, found = blendKindChamfer, true
			}
		}
	}
	return found
}

// gridEdgeSource reads a slab cut's own orthogonal boundary at the identity
// placement. The original and unplaced edge share the same two record faces.
func gridEdgeSource(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, edge *topo.Edge,
	fillet bool) (*topo.Mesh, r3.Transform, *topo.Edge, error) {
	bp, ok := body.Payload.(breprecord.Payload)
	if !ok || (!bp.SlabCut && bp.Stack == nil) || hooks.Verified == nil || bp.SectionDelta() != 0 || bp.AxialDelta() != 0 ||
		bp.CarrierCharge != 0 || bp.InsetRim || bp.HasPatches() || len(bp.Junctions) != 0 {
		return nil, r3.Transform{}, nil, nil
	}
	if _, straight := edge.Curve.(surfacegeom.Line3); !straight || len(edge.Faces) != 2 {
		return nil, r3.Transform{}, nil, nil
	}
	pose := bp.Xform
	if pose == r3.Identity() && !fillet {
		return nil, r3.Transform{}, nil, nil
	}
	if pose != r3.Identity() {
		if sharedGridEdge(edge.Faces[0], edge.Faces[1]) != edge {
			return nil, r3.Transform{}, nil, nil
		}
		placedFaces := topobuild.FacesByRole(body)
		env.Ref = body.Origin.Producer
		local, err := bp.Placed(topo.WithTransientIDs(ctx, env.Doc), env, r3.Identity())
		if err != nil {
			return nil, r3.Transform{}, nil, ctx.Err()
		}
		unplacedFaces := topobuild.FacesByRole(local)
		var incident [2]*topo.Face
		for i, f := range edge.Faces {
			for _, source := range bp.Faces {
				if placedFaces[source.Role] == f {
					incident[i] = unplacedFaces[source.Role]
					break
				}
			}
		}
		if incident[0] == nil || incident[1] == nil || incident[0] == incident[1] {
			return nil, r3.Transform{}, nil, nil
		}
		corresponding := sharedGridEdge(incident[0], incident[1])
		if corresponding == nil {
			return nil, r3.Transform{}, nil, nil
		}
		body, edge = local, corresponding
	}
	mesh, err := hooks.Verified.VerifyAll(ctx, body, 0.1)
	if err != nil || mesh == nil || !mesh.BoundaryOK || mesh.Bound != 0 {
		return nil, r3.Transform{}, nil, ctx.Err()
	}
	return mesh, pose, edge, nil
}

// sharedGridEdge returns the single edge that the two faces share.
func sharedGridEdge(a, b *topo.Face) *topo.Edge {
	var found *topo.Edge
	for _, loop := range a.Loops {
		for _, co := range loop.CoEdges {
			if !slices.Contains(co.Edge.Faces, b) {
				continue
			}
			if found != nil && found != co.Edge {
				return nil
			}
			found = co.Edge
		}
	}
	return found
}

func gridSection(points [][2]float64) momentinput.Profile {
	segs := make([]sectionrecord.CurveSegment, len(points))
	for i, p := range points {
		q := points[(i+1)%len(points)]
		segs[i] = sectionrecord.LineSeg{
			Start: sectionrecord.Point2{U: p[0], V: p[1]}, End: sectionrecord.Point2{U: q[0], V: q[1]}, TEnd: 1,
		}
	}
	return momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: segs}}
}

func blendGridCorner(budget *proofbound.WorkBudget, section momentinput.Profile, at sectionrecord.Point2,
	size float64, fillet bool) (momentinput.Profile, bool) {
	segs := section.Outer.Segments
	i := slices.IndexFunc(segs, func(s sectionrecord.CurveSegment) bool {
		line, ok := s.(sectionrecord.LineSeg)
		return ok && line.Start == at
	})
	if i < 0 {
		return momentinput.Profile{}, false
	}
	prev := (i + len(segs) - 1) % len(segs)
	a, prevLine := segs[prev].(sectionrecord.LineSeg)
	b, nextLine := segs[i].(sectionrecord.LineSeg)
	if !prevLine || !nextLine {
		return momentinput.Profile{}, false
	}
	if proofarith.Orient2Sign(a.Start.U, a.Start.V, at.U, at.V, b.End.U, b.End.V) <= 0 {
		return momentinput.Profile{}, false
	}
	fa, okA := gridCornerFoot(at, a.Start, size)
	fb, okB := gridCornerFoot(at, b.End, size)
	if !okA || !okB {
		return momentinput.Profile{}, false
	}
	a.End, b.Start = fa, fb
	var connector sectionrecord.CurveSegment = sectionrecord.LineSeg{Start: fa, End: fb, TEnd: 1}
	if fillet {
		center := sectionrecord.Point2{U: fa.U, V: fb.V}
		if fa.U == at.U {
			center = sectionrecord.Point2{U: fb.U, V: fa.V}
		}
		connector = sectionrecord.ArcSeg{Center: center, Start: fa, End: fb, TEnd: 1}
	}
	out := slices.Clone(segs)
	out[prev], out[i] = a, b
	profile := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: slices.Insert(out, i, connector)}}
	if err := offset2d.AuditOffsetSectionBudget(budget, section, profile); err != nil {
		return momentinput.Profile{}, false
	}
	return profile, true
}

func gridCornerFoot(at, end sectionrecord.Point2, size float64) (sectionrecord.Point2, bool) {
	advance := func(a, b float64) (float64, bool) {
		step := math.Copysign(size, b-a)
		p := a + step
		return p, p > min(a, b) && p < max(a, b) && proofarith.AddRoundError(a, step, p) == 0
	}
	if at.U == end.U {
		v, ok := advance(at.V, end.V)
		return sectionrecord.Point2{U: at.U, V: v}, ok
	}
	u, ok := advance(at.U, end.U)
	return sectionrecord.Point2{U: u, V: at.V}, ok
}
