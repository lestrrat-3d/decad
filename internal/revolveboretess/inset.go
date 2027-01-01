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
	parts, turned := []sewnPart{{body: base, mesh: pm, proved: proofs && p.Host != nil}}, p.Parts()
	for i, h := range holes {
		tm, err := revolvetess.TessellateRevolve(ctx, h.Body, turned[i].Turned, chord, sourceLevel(proofs))
		if err != nil {
			return nil, err
		}
		part := attach(h, tm)
		part.proved = proofs
		parts = append(parts, part)
	}
	on, roles := hostOf(0, p.Prism, p.Caps(base)), topobuild.FacesByRole(base)
	ends := len(on.seats)
	for at, role := range p.Opened()[ends:] {
		for i, h := range holes {
			if c := slices.Index(h.At[:], at+ends); c >= 0 && h.Discs[c] != nil {
				box := turned[i].By(p.Prism)
				on.seats = append(on.seats, seat{face: roles[role], record: box, level: [2]float64{box.Z0, box.Z1}[c], wall: true})
				break
			}
		}
	}
	return sew(ctx, body, parts, []host{on}, proofs)
}

// Join meshes a joined pipe (agent-docs/coplanar-contact-design.md §29.7) from the meshes of its parts, as Inset does for
// holes. The bore's mesh alone is turned over.
func Join(ctx context.Context, body *topo.Body, p pipejoin.Payload, of pipejoin.Parts, meshes []*topo.Mesh) (*topo.Mesh, error) {
	parts, pipe, bars := make([]sewnPart, len(meshes)), len(p.Prisms), p.Bars()
	for i, mesh := range meshes {
		parts[i] = sewnPart{body: of.Bodies[i], mesh: mesh, turned: i >= pipe+len(bars)}
	}
	// The hosts are the prisms and then each end run of the pipe that the bore opens.
	var hosts []host
	for i, prism := range p.Prisms {
		roles := topobuild.FacesByRole(of.Bodies[i])
		hosts = append(hosts, hostOf(i, prism, [2]*topo.Face{roles[pipejoin.Caps[0]], roles[pipejoin.Caps[1]]}))
	}
	ends := topobuild.FacesByRole(of.Bodies[pipe])
	for i, bar := range bars {
		for end, foot := range bar.Feet {
			if foot.Prism >= 0 {
				parts[pipe+i].discs = append(parts[pipe+i].discs, seatedDisc{of.Discs[i][end], foot.Prism, foot.Cap})
			}
		}
	}
	for end := range p.Feet {
		if p.Bore == nil {
			break
		}
		at, c := p.Mouth(end)
		if at == pipe {
			run := hostOf(pipe, p.Pipe.Spans[end*(len(p.Pipe.Spans)-1)].Prism, [2]*topo.Face{ends[pipejoin.Caps[0]], ends[pipejoin.Caps[1]]})
			run.seats = run.seats[c : c+1]
			at, c = len(hosts), 0
			hosts = append(hosts, run)
		}
		parts[pipe+1].discs = append(parts[pipe+1].discs, seatedDisc{of.Mouths[end], at, c})
	}
	return sew(ctx, body, parts, hosts, true)
}

// sewnPart is one part of a sewn mesh. turned says that it is taken out of the others, so that its triangles face the other
// way. discs are the faces that it shares with seats.
type sewnPart struct {
	body   *topo.Body
	mesh   *topo.Mesh
	turned bool
	discs  []seatedDisc
	proved bool // movedPart.proved of its mesh
}

// attach is a hole or a boss beside its mesh, sewn to the seats of the first host. Hole.At numbers them.
func attach(h revolveinset.Hole, mesh *topo.Mesh) sewnPart {
	part := sewnPart{body: h.Body, mesh: mesh, turned: !h.Joined}
	for c, disc := range h.Discs {
		if disc != nil {
			part.discs = append(part.discs, seatedDisc{disc, 0, h.At[c]})
		}
	}
	return part
}

// seatedDisc is a part's face on a host's seat, by the places of both.
type seatedDisc struct {
	face       *topo.Face
	host, seat int
}

// host is a straight run of a part, with flat faces that other parts can open: its ends first, and then its side walls.
type host struct {
	part  int
	seats []seat
}

// seat is a flat face of a host. It lies in the cap of record at level: a side wall's record is not the host's. axis is the
// coordinate axis along which the face's plane is read, once a part opens it.
type seat struct {
	face   *topo.Face
	record prismrecord.Payload
	level  float64
	wall   bool
	axis   int
}

// hostOf is a host whose two ends lie in record's caps.
func hostOf(part int, record prismrecord.Payload, ends [2]*topo.Face) host {
	return host{part: part, seats: []seat{{face: ends[0], record: record, level: record.Z0}, {face: ends[1], record: record, level: record.Z1}}}
}

// sew puts the meshes of the parts together without their shared discs. body has the parts' faces in their order, with an
// opened seat's successor in the seat's place and without the discs. What the rings leave inside comes after the first part's
// faces, by seat and by part. The parts that share nothing come last, since each is a shell of its own.
func sew(ctx context.Context, body *topo.Body, from []sewnPart, hosts []host, proofs bool) (*topo.Mesh, error) {
	image, islands, err := sewnFaces(body, from, hosts)
	if err != nil {
		return nil, err
	}
	drop := make(map[*topo.Face]bool)
	for _, part := range from {
		for _, disc := range part.discs {
			drop[disc.face], drop[hosts[disc.host].seats[disc.seat].face] = true, true
		}
	}
	parts, err := seatedMoves(from, hosts, drop)
	if err != nil {
		return nil, err
	}
	mesh, shift := &topo.Mesh{}, make([]int, len(parts))
	for i := range parts {
		part := &parts[i]
		if proofs && !part.mesh.SymDiffOK {
			return nil, fmt.Errorf("%w: a source mesh lacks its volume proof", decaderr.ErrUnsupported)
		}
		if part.move > 0 {
			if err := auditMesh(ctx, part.mesh, part.shift(), proofs, nil, nil); err != nil {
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
			if from[i].turned {
				tri[1], tri[2] = tri[2], tri[1]
			}
			topobuild.AddTriangle(mesh, [3]int{tri[0] + shift[i], tri[1] + shift[i], tri[2] + shift[i]}, image[face])
			topobuild.SetFaceBound(mesh, image[face], part.mesh.FaceBound[face])
		}
		part.end = len(mesh.Triangles)
	}
	for at, h := range hosts {
		own := parts[h.part]
		for c, on := range h.seats {
			if !drop[on.face] {
				continue
			}
			outline, err := capRims(own.mesh, on.face)
			if err != nil {
				return nil, err
			}
			sheet := capSheet{axis: on.axis}
			for _, rim := range outline {
				sheet.add(mesh, rim, shift[h.part], proofbound.AbsSumUpper(own.mesh.Bound, own.move))
			}
			bound := own.off(on.face)
			for i, part := range parts {
				for _, disc := range from[i].discs {
					if disc.host != at || disc.seat != c {
						continue
					}
					rim, err := discRim(ctx, mesh, part, shift[i], disc.face, islands[disc.face], from[i].turned, on.axis)
					if err != nil {
						return nil, err
					}
					if island := islands[disc.face]; island != nil {
						topobuild.SetFaceBound(mesh, island, math.Max(part.off(disc.face), own.off(on.face)))
					}
					sheet.add(mesh, rim, shift[i], proofbound.AbsSumUpper(part.mesh.Bound, part.move))
					bound = math.Max(bound, part.off(disc.face))
				}
			}
			if err := sheet.fill(ctx, mesh, image[on.face]); err != nil {
				return nil, err
			}
			topobuild.SetFaceBound(mesh, image[on.face], bound)
		}
	}
	return finish(ctx, mesh, parts, hostCaps(hosts, drop, image), proofs)
}

// sewnFaces pairs the parts' faces with body's in the order that sew states. islands are the faces that body has inside the
// rings, by the ring.
func sewnFaces(body *topo.Body, from []sewnPart, hosts []host) (image, islands map[*topo.Face]*topo.Face, err error) {
	discs, hosting := make(map[*topo.Face]bool), make([]bool, len(from))
	for _, h := range hosts {
		hosting[h.part] = true
	}
	var rings []*topo.Face
	for at, h := range hosts {
		for c := range h.seats {
			for _, part := range from {
				for _, disc := range part.discs {
					if disc.host == at && disc.seat == c {
						discs[disc.face] = true
						if len(disc.face.Loops) == 2 {
							rings = append(rings, disc.face)
						}
					}
				}
			}
		}
	}
	faces, of, closed := topobuild.Faces(body), []*topo.Face(nil), []*topo.Face(nil)
	islands = make(map[*topo.Face]*topo.Face)
	for i, part := range from {
		if !hosting[i] && len(part.discs) == 0 {
			closed = append(closed, topobuild.Faces(part.body)...)
			continue
		}
		of = append(of, slices.DeleteFunc(topobuild.Faces(part.body), func(f *topo.Face) bool { return discs[f] })...)
		if i > 0 {
			continue
		}
		for _, ring := range rings {
			if len(of) < len(faces) {
				islands[ring] = faces[len(of)]
				of = append(of, ring)
			}
		}
	}
	if of = append(of, closed...); len(of) != len(faces) {
		return nil, nil, fmt.Errorf("%w: the faces of a sewn body do not match its parts", decaderr.ErrUnsupported)
	}
	image = make(map[*topo.Face]*topo.Face, len(of))
	for i, face := range of {
		image[face] = faces[i]
	}
	return image, islands, nil
}

// seatedMoves gives each part how far its corners lie from the planes that they are projected onto, and each opened seat its
// axis. A part's flat ends and its discs share no corner, which is checked here, so the greatest of their moves holds for
// all of them. A corner on an end may lie on several side walls too, so the moves of the walls opened on a part add up.
func seatedMoves(from []sewnPart, hosts []host, drop map[*topo.Face]bool) ([]movedPart, error) {
	parts, ends := make([]movedPart, len(from)), make([]map[int]*topo.Face, len(from))
	for i, part := range from {
		parts[i].mesh, parts[i].proved, ends[i] = part.mesh, part.proved, make(map[int]*topo.Face)
	}
	bounded := func(at int, on seat, face *topo.Face) (float64, int, error) {
		move, along, ok := capProjectionBound(on.record, on.level, capPoints(parts[at].mesh, face))
		if !ok || face != on.face && along != on.axis {
			return 0, 0, fmt.Errorf("%w: a cap projection is not bounded", decaderr.ErrUnsupported)
		}
		return move, along, nil
	}
	end := func(at int, face *topo.Face, move float64) error {
		for t, tri := range parts[at].mesh.Triangles {
			if parts[at].mesh.Source[t] != face {
				continue
			}
			for _, v := range tri {
				if other := ends[at][v]; other != nil && other != face {
					return fmt.Errorf("%w: two flat ends of a sewn part share a corner", decaderr.ErrUnsupported)
				}
				ends[at][v] = face
			}
		}
		parts[at].move = math.Max(parts[at].move, move)
		return nil
	}
	walls := make([][]float64, len(from))
	for _, h := range hosts {
		for c := range h.seats {
			s := &h.seats[c]
			if !drop[s.face] {
				continue
			}
			move, along, err := bounded(h.part, *s, s.face)
			if err != nil {
				return nil, err
			}
			if s.axis = along; s.wall {
				walls[h.part] = append(walls[h.part], move)
			} else if err := end(h.part, s.face, move); err != nil {
				return nil, err
			}
		}
	}
	for i, part := range from {
		for _, disc := range part.discs {
			move, _, err := bounded(i, hosts[disc.host].seats[disc.seat], disc.face)
			if err != nil {
				return nil, err
			}
			if err := end(i, disc.face, move); err != nil {
				return nil, err
			}
		}
	}
	for i, moves := range walls {
		for _, move := range moves {
			parts[i].move = proofbound.AbsSumUpper(parts[i].move, move)
		}
	}
	return parts, nil
}

// hostCaps are the ends of each host, which one plane proves as a whole: a host's two ends share one direction. An end that no
// part opens is the host's own, and it is flat too. The facets of an opened side wall stay in the check of single pairs, and
// so do the ends of a host whose direction cannot be read.
func hostCaps(hosts []host, drop map[*topo.Face]bool, image map[*topo.Face]*topo.Face) []flatCaps {
	var out []flatCaps
	for _, h := range hosts {
		var caps flatCaps
		var first seat
		axis, known := 0, false
		for _, on := range h.seats {
			if on.wall {
				continue
			}
			if caps.faces = append(caps.faces, image[on.face]); len(caps.faces) == 1 {
				first = on
			}
			if drop[on.face] {
				axis, known = on.axis, true
			}
		}
		if len(caps.faces) == 0 {
			continue
		}
		if !known {
			if _, axis, known = capProjectionBound(first.record, first.level, nil); !known {
				continue
			}
		}
		caps.plane = newCapPlane(sweepNormal(first.record), axis)
		out = append(out, caps)
	}
	return out
}

// discRim is the rim along which a part's disc opens a cap: the disc's boundary, or the outer one of a ring. It fills the
// inner one of a ring with island's triangles.
func discRim(ctx context.Context, mesh *topo.Mesh, part movedPart, shift int, disc, island *topo.Face, turned bool, axis int) ([]int, error) {
	rims, err := capRims(part.mesh, disc)
	if err != nil {
		return nil, err
	}
	if len(rims) != len(disc.Loops) {
		return nil, fmt.Errorf("%w: an opening's mesh has another number of rims", decaderr.ErrUnsupported)
	}
	if island == nil {
		return rims[0], nil
	}
	ring := capSheet{axis: axis}
	ring.add(mesh, rims[0], shift, 0)
	ring.add(mesh, rims[1], shift, 0)
	if ring.outer() == 1 {
		rims[0], rims[1] = rims[1], rims[0]
	}
	// The rim runs round the ring, whose facets a hole turns over. A boss's ring faces against the cap already.
	if turned {
		slices.Reverse(rims[1])
	}
	inner := capSheet{axis: axis}
	inner.add(mesh, rims[1], shift, proofbound.AbsSumUpper(part.mesh.Bound, part.move))
	return rims[0], inner.fill(ctx, mesh, island)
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
