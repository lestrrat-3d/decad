package revolveboretess

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolvetess"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// Inset meshes a prism with turned holes (agent-docs/coplanar-contact-design.md §29.6): the prism's mesh without the caps
// that a hole opens, each hole's mesh turned over and without its discs, and each opened cap triangulated again with the
// rims of the discs as holes. A rim's corners are the hole mesh's own, so both faces share them. The audit of the whole
// mesh proves the parts apart everywhere else. Without proofs the audit checks the facets' areas alone, and the mesh
// states neither its embedding nor its volume proof.
func Inset(ctx context.Context, body *topo.Body, p revolveinset.Payload, chord float64, proofs bool) (*topo.Mesh, error) {
	env := topo.Env{Doc: &topo.Document{}, Ref: body.Origin.Producer, Alloc: scratchAlloc{}}
	prism, holes, err := p.Parts(ctx, env)
	if err != nil {
		return nil, err
	}
	pm, err := prismtess.Build(ctx, prism, p.Prism, func(loop, seg int) string { return fmt.Sprintf("side(%d,%d)", loop, seg) },
		chord, proofs, nil, 0)
	if err != nil {
		return nil, err
	}
	parts := make([]movedPart, 1, len(holes)+1)
	parts[0].mesh = pm
	for i, h := range holes {
		tm, err := revolvetess.TessellateRevolve(ctx, h.Body, p.Voids[i].Turned, chord, sourceLevel(proofs))
		if err != nil {
			return nil, err
		}
		parts = append(parts, movedPart{mesh: tm})
	}

	// revolveinset.Build keeps the prism's faces in place, with an opened cap's successor in the cap's, and lists each
	// hole's faces after them without its discs.
	roles := topobuild.FacesByRole(prism)
	cover := [2]*topo.Face{roles[provenance.RoleCapStart], roles[provenance.RoleCapEnd]}
	drop := make(map[*topo.Face]bool)
	faces, of := topobuild.Faces(body), topobuild.Faces(prism)
	for _, h := range holes {
		for c, disc := range h.Discs {
			if disc != nil {
				drop[disc], drop[cover[c]] = true, true
			}
		}
		of = append(of, slices.DeleteFunc(topobuild.Faces(h.Body), func(f *topo.Face) bool { return drop[f] })...)
	}
	if len(of) != len(faces) {
		return nil, fmt.Errorf("%w: the faces of a prism with turned holes do not match its parts", decaderr.ErrUnsupported)
	}
	image := make(map[*topo.Face]*topo.Face, len(of))
	for i, face := range of {
		image[face] = faces[i]
	}

	// moved records how far the cap corners of a part lie from the plane they are projected onto.
	var axis [2]int
	level := [2]float64{p.Prism.Z0, p.Prism.Z1}
	moved := func(part *movedPart, c int, face *topo.Face) error {
		move, along, ok := capProjectionBound(p.Prism, level[c], capPoints(part.mesh, face))
		if !ok || part.mesh != pm && along != axis[c] {
			return fmt.Errorf("%w: a cap projection is not bounded", decaderr.ErrUnsupported)
		}
		axis[c], part.move = along, math.Max(part.move, move)
		return nil
	}
	for c, face := range cover {
		if drop[face] {
			if err := moved(&parts[0], c, face); err != nil {
				return nil, err
			}
		}
	}
	mesh, shift := &topo.Mesh{}, make([]int, len(parts))
	for i := range parts {
		part := &parts[i]
		if i > 0 {
			for c, disc := range holes[i-1].Discs {
				if disc != nil {
					if err := moved(part, c, disc); err != nil {
						return nil, err
					}
				}
			}
		}
		if proofs && !part.mesh.SymDiffOK {
			return nil, fmt.Errorf("%w: a source mesh lacks its volume proof", decaderr.ErrUnsupported)
		}
		if part.move > 0 {
			if err := auditMesh(ctx, part.mesh, proofbound.AbsSumUpper(part.mesh.CoordBound, part.move), proofs, flatCaps{}); err != nil {
				return nil, err
			}
		}
		shift[i] = len(mesh.Vertices)
		mesh.Vertices = append(mesh.Vertices, part.mesh.Vertices...)
		for t, tri := range part.mesh.Triangles {
			face := part.mesh.Source[t]
			if drop[face] {
				continue
			}
			if i > 0 {
				tri[1], tri[2] = tri[2], tri[1]
			}
			topobuild.AddTriangle(mesh, [3]int{tri[0] + shift[i], tri[1] + shift[i], tri[2] + shift[i]}, image[face])
			topobuild.SetFaceBound(mesh, image[face], part.mesh.FaceBound[face])
		}
	}
	for c, face := range cover {
		if !drop[face] {
			continue
		}
		outline, err := capRims(pm, face)
		if err != nil {
			return nil, err
		}
		sheet := capSheet{axis: axis[c]}
		for _, at := range outline {
			sheet.add(mesh, at, 0, proofbound.AbsSumUpper(pm.Bound, parts[0].move))
		}
		bound := proofbound.AbsSumUpper(pm.FaceBound[face], parts[0].move)
		for i, h := range holes {
			disc, part := h.Discs[c], parts[i+1]
			if disc == nil {
				continue
			}
			rim, err := capRim(part.mesh, disc)
			if err != nil {
				return nil, err
			}
			sheet.add(mesh, rim, shift[i+1], proofbound.AbsSumUpper(part.mesh.Bound, part.move))
			bound = math.Max(bound, proofbound.AbsSumUpper(part.mesh.FaceBound[disc], part.move))
		}
		if err := sheet.fill(ctx, mesh, image[face]); err != nil {
			return nil, err
		}
		topobuild.SetFaceBound(mesh, image[face], bound)
	}
	// A cap no hole opens is the prism's own, and it is flat too.
	open := 0
	if !drop[cover[0]] {
		open = 1
	}
	caps := flatCaps{plane: newCapPlane(sweepNormal(p.Prism), axis[open]), faces: []*topo.Face{image[cover[0]], image[cover[1]]}}
	return finish(ctx, mesh, parts, caps, proofs)
}

// capSheet is a cap to triangulate between loops of a mesh's vertices, read along one coordinate axis.
type capSheet struct {
	axis  int
	pts   []sectionrecord.Point2
	index []int
	loops [][]int
	slack []float64
}

func (s *capSheet) add(mesh *topo.Mesh, at []int, shift int, bound float64) {
	loop := make([]int, len(at))
	for i, v := range at {
		loop[i] = len(s.pts)
		s.pts, s.index = append(s.pts, project(mesh.Vertices[v+shift], s.axis)), append(s.index, v+shift)
	}
	s.loops, s.slack = append(s.loops, loop), append(s.slack, bound)
}

// fill adds the sheet's triangles to mesh. The sheet's outer loop encloses every other one, so it has the largest area.
func (s *capSheet) fill(ctx context.Context, mesh *topo.Mesh, face *topo.Face) error {
	outer := 0
	for i := range s.loops {
		if math.Abs(loopArea(s.pts, s.loops[i])) > math.Abs(loopArea(s.pts, s.loops[outer])) {
			outer = i
		}
	}
	s.loops[0], s.loops[outer], s.slack[0], s.slack[outer] = s.loops[outer], s.loops[0], s.slack[outer], s.slack[0]
	turn := exactLoopSign(s.pts, s.loops[0])
	for i, loop := range s.loops {
		sign := exactLoopSign(s.pts, loop)
		if sign == 0 {
			return fmt.Errorf("%w: a cap with turned holes projects to a degenerate loop", decaderr.ErrUnsupported)
		}
		if (sign > 0) != (i == 0) {
			slices.Reverse(loop)
		}
	}
	if err := tessellation.RequireLoopClearance(ctx, s.pts, s.loops, s.slack); err != nil {
		return err
	}
	tris, err := triangulation.Triangulate(ctx, s.pts, s.loops)
	if err != nil {
		return err
	}
	for _, tri := range tris {
		if turn < 0 {
			tri[1], tri[2] = tri[2], tri[1]
		}
		topobuild.AddTriangle(mesh, [3]int{s.index[tri[0]], s.index[tri[1]], s.index[tri[2]]}, face)
	}
	return nil
}

// loopArea is twice the signed area of a loop in floats; it only ranks loops.
func loopArea(pts []sectionrecord.Point2, loop []int) float64 {
	sum := 0.0
	for i, at := range loop {
		a, b := pts[at], pts[loop[(i+1)%len(loop)]]
		sum += a.U*b.V - a.V*b.U
	}
	return sum
}
