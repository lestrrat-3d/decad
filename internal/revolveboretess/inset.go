package revolveboretess

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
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

// Inset meshes a prism or a turned host with turned holes and bosses (agent-docs/coplanar-contact-design.md §29.6): its mesh
// without the caps that a part opens, each hole's mesh turned over and each boss's as it is, without its discs, and each
// opened cap triangulated again with the rims of the discs as holes. A rim's corners are the hole mesh's own, so both faces share them. The audit of the whole
// mesh proves the parts apart everywhere else. Without proofs the audit checks the facets' areas alone, and the mesh
// states neither its embedding nor its volume proof.
func Inset(ctx context.Context, body *topo.Body, p revolveinset.Payload, chord float64, proofs bool) (*topo.Mesh, error) {
	env := topo.Env{Doc: &topo.Document{}, Ref: body.Origin.Producer, Alloc: ScratchAlloc{}}
	base, holes, err := p.Bodies(ctx, env)
	if err != nil {
		return nil, err
	}
	var pm *topo.Mesh
	if p.Host != nil {
		pm, err = revolvetess.TessellateRevolve(ctx, base, p.Host.Turned, chord, sourceLevel(proofs))
	} else {
		pm, err = prismtess.Build(ctx, base, p.Prism, func(loop, seg int) string { return fmt.Sprintf("side(%d,%d)", loop, seg) },
			chord, proofs, nil, 0)
	}
	if err != nil {
		return nil, err
	}
	tools, turned := make([]attached, len(holes)), p.Parts()
	for i, h := range holes {
		tm, err := revolvetess.TessellateRevolve(ctx, h.Body, turned[i].Turned, chord, sourceLevel(proofs))
		if err != nil {
			return nil, err
		}
		tools[i] = attach(h, tm)
	}
	covers, roles := capCovers(p.Prism, p.Caps(base)), topobuild.FacesByRole(base)
	ends := len(covers)
	for at, role := range p.Opened()[ends:] {
		for i, h := range holes {
			if c := slices.Index(h.At[:], at+ends); c >= 0 && h.Discs[c] != nil {
				host := turned[i].By(p.Prism)
				covers = append(covers, cover{face: roles[role], record: host, level: [2]float64{host.Z0, host.Z1}[c]})
				break
			}
		}
	}
	return sew(ctx, body, base, covers, pm, tools, proofs)
}

// prismCaps are a prism's low and high cap.
func prismCaps(prism *topo.Body) [2]*topo.Face {
	roles := topobuild.FacesByRole(prism)
	return [2]*topo.Face{roles[provenance.RoleCapStart], roles[provenance.RoleCapEnd]}
}

// cover is a flat face of a base that parts may open. It lies in the cap of record at level.
type cover struct {
	face   *topo.Face
	record prismrecord.Payload
	level  float64
}

// capCovers are the two flat faces of a base that lie in record's caps.
func capCovers(record prismrecord.Payload, faces [2]*topo.Face) []cover {
	return []cover{{face: faces[0], record: record, level: record.Z0}, {face: faces[1], record: record, level: record.Z1}}
}

// Join meshes a prism with a joined pipe (agent-docs/coplanar-contact-design.md §29.7) from the meshes of its two parts,
// which are p.Parts, as Inset does for holes. The pipe's mesh is not turned over.
func Join(ctx context.Context, body *topo.Body, p pipejoin.Payload, prism, pipe *topo.Body, discs [2]*topo.Face,
	prismMesh, pipeMesh *topo.Mesh) (*topo.Mesh, error) {
	tool := attached{body: pipe, mesh: pipeMesh, discs: make(map[int][]*topo.Face)}
	for end, c := range p.Feet {
		if c >= 0 {
			tool.discs[c] = append(tool.discs[c], discs[end])
		}
	}
	return sew(ctx, body, prism, capCovers(p.Prism, prismCaps(prism)), prismMesh, []attached{tool}, true)
}

// attached is a part that shares discs with the covers of the body it is sewn to.
type attached struct {
	body *topo.Body
	mesh *topo.Mesh
	// discs are the discs in each cover, by its place among the covers.
	discs map[int][]*topo.Face
	// turned says that the part is taken out of the body, so that its triangles face the other way.
	turned bool
}

// attach is a hole or a boss beside its mesh.
func attach(h revolveinset.Hole, mesh *topo.Mesh) attached {
	tool := attached{body: h.Body, mesh: mesh, discs: make(map[int][]*topo.Face), turned: !h.Joined}
	for c, disc := range h.Discs {
		if disc != nil {
			tool.discs[h.At[c]] = []*topo.Face{disc}
		}
	}
	return tool
}

// sew puts the meshes of base and its attached parts together without their shared discs. The first two covers are base's low
// and high flat face, and the others are more flat faces of base that parts open.
//
// body has base's faces in place, with an opened cover's successor in the cover's, then what the rings leave inside, and
// each part's faces after them without its discs. The parts without a disc come last, since each is a shell of its own.
func sew(ctx context.Context, body, base *topo.Body, covers []cover, pm *topo.Mesh,
	tools []attached, proofs bool) (*topo.Mesh, error) {
	parts := make([]movedPart, 1, len(tools)+1)
	parts[0].mesh = pm
	for _, tool := range tools {
		parts = append(parts, movedPart{mesh: tool.mesh})
	}
	drop := make(map[*topo.Face]bool)
	faces, of := topobuild.Faces(body), topobuild.Faces(base)
	// What a ring leaves inside is a face of its own, and those come first, by cap and by part.
	islands := make(map[*topo.Face]*topo.Face)
	for c := range covers {
		for _, tool := range tools {
			for _, disc := range tool.discs[c] {
				if len(disc.Loops) == 2 && len(of) < len(faces) {
					islands[disc] = faces[len(of)]
					of = append(of, disc)
				}
			}
		}
	}
	var closed []*topo.Face
	for _, tool := range tools {
		if len(tool.discs[0])+len(tool.discs[1]) == 0 {
			closed = append(closed, topobuild.Faces(tool.body)...)
			continue
		}
		for c, discs := range tool.discs {
			for _, disc := range discs {
				drop[disc], drop[covers[c].face] = true, true
			}
		}
		of = append(of, slices.DeleteFunc(topobuild.Faces(tool.body), func(f *topo.Face) bool { return drop[f] })...)
	}
	of = append(of, closed...)
	if len(of) != len(faces) {
		return nil, fmt.Errorf("%w: the faces of a sewn body do not match its parts", decaderr.ErrUnsupported)
	}
	image := make(map[*topo.Face]*topo.Face, len(of))
	for i, face := range of {
		image[face] = faces[i]
	}

	// moved records how far the corners of a part on a cover lie from the plane they are projected onto. A corner of base may lie
	// on one cap and on several side walls, so the moves of base's side walls add up. The faces of one part of another kind are
	// parallel.
	axis := make([]int, len(covers))
	moved := func(part *movedPart, c int, face *topo.Face) error {
		move, along, ok := capProjectionBound(covers[c].record, covers[c].level, capPoints(part.mesh, face))
		if !ok || part.mesh != pm && along != axis[c] {
			return fmt.Errorf("%w: a cap projection is not bounded", decaderr.ErrUnsupported)
		}
		if axis[c] = along; part.mesh == pm && c > 1 {
			part.move = proofbound.AbsSumUpper(part.move, move)
		} else {
			part.move = math.Max(part.move, move)
		}
		return nil
	}
	for c, cover := range covers {
		if drop[cover.face] {
			if err := moved(&parts[0], c, cover.face); err != nil {
				return nil, err
			}
		}
	}
	mesh, shift := &topo.Mesh{}, make([]int, len(parts))
	for i := range parts {
		part := &parts[i]
		if i > 0 {
			for c := range covers {
				for _, disc := range tools[i-1].discs[c] {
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
			if err := auditMesh(ctx, part.mesh, part.shift(), proofs, flatCaps{}, nil); err != nil {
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
			if i > 0 && tools[i-1].turned {
				tri[1], tri[2] = tri[2], tri[1]
			}
			topobuild.AddTriangle(mesh, [3]int{tri[0] + shift[i], tri[1] + shift[i], tri[2] + shift[i]}, image[face])
			topobuild.SetFaceBound(mesh, image[face], part.mesh.FaceBound[face])
		}
		part.end = len(mesh.Triangles)
	}
	for c, cover := range covers {
		face := cover.face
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
		for i, tool := range tools {
			part := parts[i+1]
			for _, disc := range tool.discs[c] {
				rims, err := capRims(part.mesh, disc)
				if err != nil {
					return nil, err
				}
				if len(rims) != len(disc.Loops) {
					return nil, fmt.Errorf("%w: an opening's mesh has another number of rims", decaderr.ErrUnsupported)
				}
				slack := proofbound.AbsSumUpper(part.mesh.Bound, part.move)
				off := proofbound.AbsSumUpper(part.mesh.FaceBound[disc], part.move)
				if island := islands[disc]; island != nil {
					ring := capSheet{axis: axis[c]}
					ring.add(mesh, rims[0], shift[i+1], 0)
					ring.add(mesh, rims[1], shift[i+1], 0)
					if ring.outer() == 1 {
						rims[0], rims[1] = rims[1], rims[0]
					}
					// The rim runs round the ring, whose facets a hole turns over. A boss's ring faces against the cap already.
					if tool.turned {
						slices.Reverse(rims[1])
					}
					inner := capSheet{axis: axis[c]}
					inner.add(mesh, rims[1], shift[i+1], slack)
					if err := inner.fill(ctx, mesh, island); err != nil {
						return nil, err
					}
					topobuild.SetFaceBound(mesh, island, math.Max(off, proofbound.AbsSumUpper(pm.FaceBound[face], parts[0].move)))
				}
				sheet.add(mesh, rims[0], shift[i+1], slack)
				bound = math.Max(bound, off)
			}
		}
		if err := sheet.fill(ctx, mesh, image[face]); err != nil {
			return nil, err
		}
		topobuild.SetFaceBound(mesh, image[face], bound)
	}
	// A cover no part opens is base's own, and it is flat too.
	open := 0
	if !drop[covers[0].face] {
		open = 1
	}
	if !drop[covers[open].face] {
		var ok bool
		if _, axis[open], ok = capProjectionBound(covers[open].record, covers[open].level, nil); !ok {
			return nil, fmt.Errorf("%w: a cap projection is not bounded", decaderr.ErrUnsupported)
		}
	}
	// The two caps share one direction, so one plane proves them as a whole. The facets of an opened side wall stay in the check
	// of single pairs.
	caps := flatCaps{plane: newCapPlane(sweepNormal(covers[0].record), axis[open]), faces: []*topo.Face{image[covers[0].face], image[covers[1].face]}}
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

// outer is the loop that encloses every other one. It reaches furthest towards low U, which stored coordinates tell
// without rounding.
func (s *capSheet) outer() int {
	outer, least := 0, math.Inf(1)
	for i, loop := range s.loops {
		for _, at := range loop {
			if u := s.pts[at].U; u < least {
				outer, least = i, u
			}
		}
	}
	return outer
}

// fill adds the sheet's triangles to mesh.
func (s *capSheet) fill(ctx context.Context, mesh *topo.Mesh, face *topo.Face) error {
	outer := s.outer()
	s.loops[0], s.loops[outer], s.slack[0], s.slack[outer] = s.loops[outer], s.loops[0], s.slack[outer], s.slack[0]
	turn := exactLoopSign(s.pts, s.loops[0])
	for i, loop := range s.loops {
		sign := exactLoopSign(s.pts, loop)
		if sign == 0 {
			return fmt.Errorf("%w: an opened cap projects to a degenerate loop", decaderr.ErrUnsupported)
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
