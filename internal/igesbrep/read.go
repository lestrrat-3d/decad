// Package igesbrep reads the planar-faced solids of an IGES model into a triangle mesh
// (agent-docs/format-io-design.md). It reads the manifold solid B-rep entity and the shells, faces,
// loops, edges and vertices below it, whose surfaces are planes and whose edges are straight lines, and
// refuses the rest.
package igesbrep

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sort"

	"github.com/lestrrat-3d/decad/internal/ctxpoll"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/igesread"
	"github.com/lestrrat-3d/decad/internal/polytri"
	"github.com/lestrrat-3d/r3"
)

// ErrMalformed marks a model whose entities do not form the B-rep they claim.
var ErrMalformed = errors.New("igesbrep: malformed B-rep")

// ErrTooLarge marks a model that triangulates to more than the limit.
var ErrTooLarge = errors.New("igesbrep: too many triangles")

// Mesh is the triangulated solids, millimetres, vertices welded by coordinate and every triangle wound
// outward from its solid's material.
type Mesh struct {
	Vertices  []r3.Vec
	Triangles [][3]int
}

// IGES entity type numbers read here.
const (
	typeLine         = 110
	typePlane        = 108
	typeVertexList   = 502
	typeEdgeList     = 504
	typeLoop         = 508
	typeFace         = 510
	typeShell        = 514
	typeMSBO         = 186
	typePlaneSurface = 190
)

type reader struct {
	m     *igesread.Model
	limit int
	verts []r3.Vec
	index map[[3]float64]int
	tris  [][3]int
	// loops holds the vertices of each loop read so far, by its directory line. Nothing writes to them.
	loops map[int][]r3.Vec
	// points holds the vertices read so far of each vertex list, by the list's directory line, in blocks of
	// blockVertices. A block is nil until a vertex of it is read, so a long list of which little is used costs little.
	points map[int][][]listed
	// poll counts the work of the read, the cutting of its faces included.
	poll *ctxpoll.Counter
}

// blockVertices is the number of vertices in a block. The last block of a list holds only the rest.
const blockVertices = 256

// listed is one place of a vertex list. at is the vertex in millimetres where read is true.
type listed struct {
	at   r3.Vec
	read bool
}

// Read triangulates every manifold solid B-rep of the model. limit is the most triangles it accepts. It looks
// at ctx as it goes and returns ctx's error, unwrapped, when ctx is done. ctx MUST NOT be nil.
func Read(ctx context.Context, m *igesread.Model, limit int) (Mesh, error) {
	return read(ctx, m, limit, ctxpoll.Stride)
}

// read is Read with the units of work between two looks at ctx. A unit is one entity, solid, shell named, face,
// loop named by a face, edge of a loop, point of a ring in one pass, triangle or edge of the output, or a unit of the
// cutting (polytri). A look comes at the first batch that completes a stride, and a pass over a ring is one batch.
// The two sorts are not interrupted.
func read(ctx context.Context, m *igesread.Model, limit, every int) (Mesh, error) {
	r := &reader{m: m, limit: limit, index: map[[3]float64]int{}, loops: map[int][]r3.Vec{},
		poll: ctxpoll.New(ctx, every)}
	if m.ModelScale != 1 {
		return Mesh{}, fmt.Errorf("%w: the model space scale is %g, and a scaled model space is not read", decaderr.ErrUnsupported, m.ModelScale)
	}
	seqs := make([]int, 0, len(m.Entities))
	for seq := range m.Entities {
		if err := r.poll.Add(1); err != nil {
			return Mesh{}, err
		}
		seqs = append(seqs, seq)
	}
	sort.Ints(seqs)
	// In sequence order, so that the entity an error names is a fixed one.
	for _, seq := range seqs {
		if err := r.poll.Add(1); err != nil {
			return Mesh{}, err
		}
		if e := m.Entities[seq]; e.Transform != 0 {
			return Mesh{}, fmt.Errorf("%w: entity %d is placed by a transformation matrix, and placements are not read", decaderr.ErrUnsupported, e.Seq)
		}
	}
	solids := 0
	for _, seq := range seqs {
		if err := r.poll.Add(1); err != nil {
			return Mesh{}, err
		}
		e := m.Entities[seq]
		if e.Type != typeMSBO {
			continue
		}
		if len(e.Params) < 3 {
			return Mesh{}, fmt.Errorf("%w: solid %d has too few parameters", ErrMalformed, seq)
		}
		start := len(r.tris)
		shells := [][2]int{}
		first, err := ptr(e.Params[0])
		if err != nil {
			return Mesh{}, err
		}
		flag, err := igesread.Int(e.Params[1])
		if err != nil {
			return Mesh{}, err
		}
		shells = append(shells, [2]int{first, flag})
		voids, err := igesread.Int(e.Params[2])
		if err != nil || voids < 0 || voids > (len(e.Params)-3)/2 {
			return Mesh{}, fmt.Errorf("%w: solid %d names %d voids and holds the parameters for fewer", ErrMalformed, seq, voids)
		}
		for k := range voids {
			if err := r.poll.Add(1); err != nil {
				return Mesh{}, err
			}
			p, err := ptr(e.Params[3+2*k])
			if err != nil {
				return Mesh{}, err
			}
			f, err := igesread.Int(e.Params[4+2*k])
			if err != nil {
				return Mesh{}, err
			}
			shells = append(shells, [2]int{p, f})
		}
		for _, sh := range shells {
			if err := r.shell(ctx, sh[0]); err != nil {
				return Mesh{}, err
			}
		}
		// The solid's own triangles are oriented as one mesh: each shell outward from the solid's material, a void's
		// shell into its cavity.
		if err := r.orient(start, len(shells)); err != nil {
			return Mesh{}, err
		}
		solids++
	}
	if solids == 0 {
		return Mesh{}, fmt.Errorf("%w: the model holds no manifold solid B-rep entity", ErrMalformed)
	}
	return Mesh{Vertices: r.verts, Triangles: r.tris}, nil
}

func ptr(s string) (int, error) {
	n, err := igesread.Int(s)
	if err != nil {
		return 0, err
	}
	if n <= 0 {
		return 0, fmt.Errorf("%w: %d is not a directory pointer", ErrMalformed, n)
	}
	return n, nil
}

func (r *reader) entity(seq, want int, what string) (*igesread.Entity, error) {
	e, ok := r.m.Entities[seq]
	if !ok {
		return nil, fmt.Errorf("%w: %s points at directory line %d, which holds no entity", ErrMalformed, what, seq)
	}
	if e.Type != want {
		return nil, fmt.Errorf("%w: %s points at an entity of type %d, not %d", ErrMalformed, what, e.Type, want)
	}
	return e, nil
}

// vertex welds a point to a mesh vertex by coordinate.
func (r *reader) vertex(p r3.Vec) int {
	key := [3]float64{p.X, p.Y, p.Z}
	if i, ok := r.index[key]; ok {
		return i
	}
	r.verts = append(r.verts, p)
	r.index[key] = len(r.verts) - 1
	return len(r.verts) - 1
}

// vertexAt reads vertex number k (from one) of the vertex list at seq, in millimetres.
func (r *reader) vertexAt(seq, k int) (r3.Vec, error) {
	e, err := r.entity(seq, typeVertexList, "an edge")
	if err != nil {
		return r3.Vec{}, err
	}
	n, err := igesread.Int(first(e.Params))
	if err != nil || n < 0 || n > (len(e.Params)-1)/3 {
		return r3.Vec{}, fmt.Errorf("%w: vertex list %d is malformed", ErrMalformed, seq)
	}
	if k < 1 || k > n {
		return r3.Vec{}, fmt.Errorf("%w: vertex %d is not in the list of %d at %d", ErrMalformed, k, n, seq)
	}
	var xyz [3]float64
	for i := range xyz {
		if xyz[i], err = igesread.Real(e.Params[1+3*(k-1)+i]); err != nil {
			return r3.Vec{}, err
		}
	}
	s := r.m.Scale
	for _, c := range xyz {
		if math.IsNaN(c) || math.IsInf(c, 0) {
			return r3.Vec{}, fmt.Errorf("%w: vertex list %d holds a coordinate that is not finite", ErrMalformed, seq)
		}
	}
	return r3.Vec{X: xyz[0] * s, Y: xyz[1] * s, Z: xyz[2] * s}, nil
}

// point is vertexAt(seq, k), read once: a vertex depends on the model alone, which does not change during a read, and the
// edges that meet at it all name it. An error is not kept, so a bad vertex gives its error each time.
func (r *reader) point(seq, k int) (r3.Vec, error) {
	blocks := r.points[seq]
	b, i := (k-1)/blockVertices, (k-1)%blockVertices
	if k >= 1 && b < len(blocks) && i < len(blocks[b]) && blocks[b][i].read {
		return blocks[b][i].at, nil
	}
	p, err := r.vertexAt(seq, k)
	if err != nil {
		return r3.Vec{}, err
	}
	// One place for every three parameters the list holds, whatever count it states: vertexAt has checked that k is
	// among them.
	held := (len(r.m.Entities[seq].Params) - 1) / 3
	if blocks == nil {
		blocks = make([][]listed, (held+blockVertices-1)/blockVertices)
		if r.points == nil {
			r.points = map[int][][]listed{}
		}
		r.points[seq] = blocks
	}
	if blocks[b] == nil {
		blocks[b] = make([]listed, min(blockVertices, held-b*blockVertices))
	}
	blocks[b][i] = listed{at: p, read: true}
	return p, nil
}

func first(p []string) string {
	if len(p) == 0 {
		return ""
	}
	return p[0]
}

// edge is the two end vertices of one edge-list entry, from its start to its terminate.
func (r *reader) edge(list, k int) ([2]r3.Vec, error) {
	e, err := r.entity(list, typeEdgeList, "a loop")
	if err != nil {
		return [2]r3.Vec{}, err
	}
	n, err := igesread.Int(first(e.Params))
	if err != nil || n < 0 || n > (len(e.Params)-1)/5 {
		return [2]r3.Vec{}, fmt.Errorf("%w: edge list %d is malformed", ErrMalformed, list)
	}
	if k < 1 || k > n {
		return [2]r3.Vec{}, fmt.Errorf("%w: edge %d is not in the list of %d at %d", ErrMalformed, k, n, list)
	}
	rec := e.Params[1+5*(k-1) : 1+5*k]
	curve, err := ptr(rec[0])
	if err != nil {
		return [2]r3.Vec{}, err
	}
	c, ok := r.m.Entities[curve]
	if !ok {
		return [2]r3.Vec{}, fmt.Errorf("%w: edge %d of list %d points at no curve", ErrMalformed, k, list)
	}
	if c.Type != typeLine {
		return [2]r3.Vec{}, fmt.Errorf("%w: an edge is a curve of type %d, and only straight lines (110) are read", decaderr.ErrUnsupported, c.Type)
	}
	var ends [2]r3.Vec
	for i := range 2 {
		lp, err := ptr(rec[1+2*i])
		if err != nil {
			return [2]r3.Vec{}, err
		}
		vi, err := igesread.Int(rec[2+2*i])
		if err != nil {
			return [2]r3.Vec{}, err
		}
		if ends[i], err = r.point(lp, vi); err != nil {
			return [2]r3.Vec{}, err
		}
	}
	return ends, nil
}

// loop reads the vertices of the loop at seq in order round it.
func (r *reader) loop(seq int) ([]r3.Vec, error) {
	e, err := r.entity(seq, typeLoop, "a face")
	if err != nil {
		return nil, err
	}
	n, err := igesread.Int(first(e.Params))
	if err != nil || n < 3 {
		return nil, fmt.Errorf("%w: loop %d has fewer than three edges", ErrMalformed, seq)
	}
	at := 1
	// An edge entry takes five parameters or more: the slice is reserved at the smaller of the stated count and the
	// parameters left over five, so what a count reserves is bounded by the file.
	verts := make([]r3.Vec, 0, min(n, (len(e.Params)-1)/5))
	var prevEnd, firstStart r3.Vec
	for k := range n {
		if err := r.poll.Add(1); err != nil {
			return nil, err
		}
		if at+4 >= len(e.Params) {
			return nil, fmt.Errorf("%w: loop %d is cut short", ErrMalformed, seq)
		}
		kind, err := igesread.Int(e.Params[at])
		if err != nil {
			return nil, err
		}
		if kind != 0 {
			return nil, fmt.Errorf("%w: loop %d holds a vertex entry, and only edge entries are read", decaderr.ErrUnsupported, seq)
		}
		list, err := ptr(e.Params[at+1])
		if err != nil {
			return nil, err
		}
		idx, err := igesread.Int(e.Params[at+2])
		if err != nil {
			return nil, err
		}
		orient, err := igesread.Int(e.Params[at+3])
		if err != nil {
			return nil, err
		}
		iso, err := igesread.Int(e.Params[at+4])
		if err != nil || iso < 0 {
			return nil, fmt.Errorf("%w: loop %d has a bad parameter-space curve count", ErrMalformed, seq)
		}
		// Capped so that a huge count cannot overflow; past the end it is cut short at the next edge either way.
		at += 5 + 2*min(iso, len(e.Params))
		ends, err := r.edge(list, idx)
		if err != nil {
			return nil, err
		}
		start, end := ends[0], ends[1]
		if orient == 0 {
			start, end = end, start
		}
		if k > 0 && prevEnd != start {
			return nil, fmt.Errorf("%w: edge %d of loop %d does not start where the one before it ends", ErrMalformed, k+1, seq)
		}
		if k == 0 {
			firstStart = start
		}
		verts = append(verts, start)
		prevEnd = end
	}
	if prevEnd != firstStart {
		return nil, fmt.Errorf("%w: loop %d does not close", ErrMalformed, seq)
	}
	return verts, nil
}

// ring is loop(seq), read once: a loop's vertices depend on the model alone, and a face may name one loop many times.
func (r *reader) ring(seq int) ([]r3.Vec, error) {
	if verts, ok := r.loops[seq]; ok {
		return verts, nil
	}
	verts, err := r.loop(seq)
	if err != nil {
		return nil, err
	}
	r.loops[seq] = verts
	return verts, nil
}

func (r *reader) tooLarge() error {
	return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
}

// shell triangulates the faces of the shell at seq.
func (r *reader) shell(ctx context.Context, seq int) error {
	e, err := r.entity(seq, typeShell, "a solid")
	if err != nil {
		return err
	}
	n, err := igesread.Int(first(e.Params))
	if err != nil || n < 4 || n > (len(e.Params)-1)/2 {
		return fmt.Errorf("%w: shell %d has fewer than four faces or too few parameters", ErrMalformed, seq)
	}
	for k := range n {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		fp, err := ptr(e.Params[1+2*k])
		if err != nil {
			return err
		}
		if err := r.face(ctx, fp); err != nil {
			return err
		}
	}
	return nil
}

// face triangulates one planar face.
func (r *reader) face(ctx context.Context, seq int) error {
	e, err := r.entity(seq, typeFace, "a shell")
	if err != nil {
		return err
	}
	if len(e.Params) < 3 {
		return fmt.Errorf("%w: face %d has too few parameters", ErrMalformed, seq)
	}
	surface, err := ptr(e.Params[0])
	if err != nil {
		return err
	}
	if s, ok := r.m.Entities[surface]; !ok || (s.Type != typePlane && s.Type != typePlaneSurface) {
		kind := 0
		if ok {
			kind = s.Type
		}
		return fmt.Errorf("%w: face %d lies on a surface of type %d, and only planes (108, 190) are read", decaderr.ErrUnsupported, seq, kind)
	}
	nl, err := igesread.Int(e.Params[1])
	if err != nil || nl < 1 || nl > len(e.Params)-3 {
		return fmt.Errorf("%w: face %d has a bad loop count", ErrMalformed, seq)
	}
	outerFlag, err := igesread.Int(e.Params[2])
	if err != nil {
		return err
	}
	if outerFlag != 1 {
		return fmt.Errorf("%w: face %d has no outer loop first, and a face without an outer boundary is not read", decaderr.ErrUnsupported, seq)
	}
	// A face over the limit is refused before it is cut. A face that is cut
	// gives at least as many triangles as its rings' shares add up to: len - 3
	// for the outer ring and len + 2 for each hole. That holds for every ring
	// loop returns, each of three points or more, repeated points included:
	// polytri joins the rings into one of n places, a hole adding its own and
	// the two places of its join, and every cutting attempt removes one place
	// for each triangle until three are left, of which it may drop the
	// triangle. So a face that is cut gives n - 3 triangles or n - 2, and one
	// that is not gives an error. The mesh is within the limit after every
	// face, so room starts at zero or more and only a share that fits is taken
	// from it: nothing here overflows.
	var rings [][]r3.Vec
	room, over := r.limit-len(r.tris), false
	for k := range nl {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		lp, err := ptr(e.Params[3+k])
		if err != nil {
			return err
		}
		ring, err := r.ring(lp)
		if err != nil {
			return err
		}
		if over {
			// The remaining loops are only read, for their errors.
			continue
		}
		share := len(ring) + 2
		if k == 0 {
			share = len(ring) - 3
		}
		if over = share > room; over {
			rings = nil
			continue
		}
		room -= share
		rings = append(rings, ring)
	}
	if over {
		return r.tooLarge()
	}
	return r.triangulate(ctx, seq, rings)
}

// triangulate cuts a planar polygon with holes into triangles in the plane of its outer loop, wound as that loop runs.
func (r *reader) triangulate(ctx context.Context, face int, rings [][]r3.Vec) error {
	outer := rings[0]
	// The outer loop's Newell normal gives the plane and the winding.
	var nx, ny, nz float64
	for i, p := range outer {
		q := outer[(i+1)%len(outer)]
		nx += (p.Y - q.Y) * (p.Z + q.Z)
		ny += (p.Z - q.Z) * (p.X + q.X)
		nz += (p.X - q.X) * (p.Y + q.Y)
	}
	if err := r.poll.Add(len(outer)); err != nil {
		return err
	}
	normal, ok := r3.Vec{X: nx, Y: ny, Z: nz}.Normalize()
	if !ok {
		return fmt.Errorf("%w: the outer loop of face %d encloses no area", ErrMalformed, face)
	}
	u, ok := perpendicular(normal).Normalize()
	if !ok {
		return fmt.Errorf("%w: face %d has no plane frame", ErrMalformed, face)
	}
	v := normal.Cross(u)
	scale := 0.0
	for _, p := range outer {
		scale = math.Max(scale, math.Max(math.Abs(p.X), math.Max(math.Abs(p.Y), math.Abs(p.Z))))
	}
	if err := r.poll.Add(len(outer)); err != nil {
		return err
	}
	tol := 1e-9 * math.Max(1, scale)
	flat := func(ring []r3.Vec) ([]polytri.Point, error) {
		if err := r.poll.Add(len(ring)); err != nil {
			return nil, err
		}
		out := make([]polytri.Point, len(ring))
		for i, p := range ring {
			if math.Abs(p.Sub(outer[0]).Dot(normal)) > tol {
				return nil, fmt.Errorf("%w: a loop of face %d leaves the plane of its outer loop", ErrMalformed, face)
			}
			out[i] = polytri.Point{p.Dot(u), p.Dot(v)}
		}
		return out, nil
	}
	outer2, err := flat(outer)
	if err != nil {
		return err
	}
	var holes [][]polytri.Point
	holeVerts := [][]r3.Vec{}
	for _, ring := range rings[1:] {
		h, err := flat(ring)
		if err != nil {
			return err
		}
		// A hole runs clockwise: turn one that does not.
		if err := r.poll.Add(len(ring)); err != nil {
			return err
		}
		if area2(h) > 0 {
			// h is turned here and the ring's copy below.
			if err := r.poll.Add(2 * len(ring)); err != nil {
				return err
			}
			for i, j := 0, len(h)-1; i < j; i, j = i+1, j-1 {
				h[i], h[j] = h[j], h[i]
			}
			rev := append([]r3.Vec(nil), ring...)
			for i, j := 0, len(rev)-1; i < j; i, j = i+1, j-1 {
				rev[i], rev[j] = rev[j], rev[i]
			}
			ring = rev
		}
		holes = append(holes, h)
		holeVerts = append(holeVerts, ring)
	}
	_, tris, err := polytri.TriangulateCounted(ctx, r.poll, outer2, holes)
	if err != nil {
		// Any other error is the caller's context's, and is returned as it is.
		if !errors.Is(err, polytri.ErrDegenerate) {
			return err
		}
		return fmt.Errorf("%w: face %d: %s", ErrMalformed, face, err)
	}
	if err := r.poll.Add(len(outer)); err != nil {
		return err
	}
	all := append([]r3.Vec(nil), outer...)
	for _, h := range holeVerts {
		if err := r.poll.Add(len(h)); err != nil {
			return err
		}
		all = append(all, h...)
	}
	for _, t := range tris {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		r.tris = append(r.tris, [3]int{r.vertex(all[t[0]]), r.vertex(all[t[1]]), r.vertex(all[t[2]])})
	}
	if len(r.tris) > r.limit {
		return r.tooLarge()
	}
	return nil
}

func area2(p []polytri.Point) float64 {
	a := 0.0
	for i, c := range p {
		d := p[(i+1)%len(p)]
		a += c[0]*d[1] - d[0]*c[1]
	}
	return a
}

// perpendicular returns a vector square to n.
func perpendicular(n r3.Vec) r3.Vec {
	if math.Abs(n.X) <= math.Abs(n.Y) && math.Abs(n.X) <= math.Abs(n.Z) {
		return n.Cross(r3.Vec{X: 1})
	}
	if math.Abs(n.Y) <= math.Abs(n.Z) {
		return n.Cross(r3.Vec{Y: 1})
	}
	return n.Cross(r3.Vec{Z: 1})
}

// orient winds the triangles from index start on consistently and outward. The faces' own windings follow the
// loops the file gives, which a file need not keep agreeing across faces, so each connected piece is wound by
// crossing shared edges, and each is then turned so that its signed volume is positive for the solid's own shell
// and negative for a void's: shells are told apart by connectivity, the first piece being the solid.
func (r *reader) orient(start, shells int) error {
	tris := r.tris[start:]
	// use is one edge: how many triangle sides lie on it, and the triangles of the first two.
	type use struct{ n, f0, f1 int }
	// The edges are numbered in the order the triangles first use them, so that the edge an error names is a fixed one.
	number := edgetable.New(len(tris) * 3 / 2)
	uses := make([]use, 0, len(tris)*3/2)
	for i, t := range tris {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		for k := range 3 {
			a, b := t[k], t[(k+1)%3]
			if a > b {
				a, b = b, a
			}
			e, ok := number.Get(a, b)
			if !ok {
				e = len(uses)
				number.Set(a, b, e)
				uses = append(uses, use{})
			}
			switch u := &uses[e]; u.n {
			case 0:
				u.f0, u.n = i, 1
			case 1:
				u.f1, u.n = i, 2
			default:
				u.n++
			}
		}
	}
	for e, u := range uses {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		if u.n != 2 {
			a, b := endsOf(tris[u.f0], number, e)
			return fmt.Errorf("%w: an edge between vertices %d and %d is used by %d faces, not two", ErrMalformed, a, b, u.n)
		}
	}
	piece := make([]int, len(tris))
	for i := range piece {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		piece[i] = -1
	}
	pieces := 0
	directed := func(t [3]int, a, b int) int { // +1 when t runs a to b, -1 when b to a, 0 otherwise
		for k := range 3 {
			x, y := t[k], t[(k+1)%3]
			if x == a && y == b {
				return 1
			}
			if x == b && y == a {
				return -1
			}
		}
		return 0
	}
	for s := range tris {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		if piece[s] >= 0 {
			continue
		}
		piece[s] = pieces
		queue := []int{s}
		for len(queue) > 0 {
			if err := r.poll.Add(1); err != nil {
				return err
			}
			i := queue[0]
			queue = queue[1:]
			t := tris[i]
			for k := range 3 {
				a, b := t[k], t[(k+1)%3]
				lo, hi := a, b
				if lo > hi {
					lo, hi = hi, lo
				}
				// Two sides lie on the edge and one is t's. Both are t's where its corners repeat.
				e, _ := number.Get(lo, hi)
				j := uses[e].f0 + uses[e].f1 - i
				if j == i {
					continue
				}
				// Two triangles sharing an edge are wound alike when they run it in opposite senses.
				if piece[j] < 0 {
					if directed(tris[j], a, b) == 1 {
						tris[j][1], tris[j][2] = tris[j][2], tris[j][1]
					}
					piece[j] = pieces
					queue = append(queue, j)
				} else if directed(tris[j], a, b) == 1 {
					return fmt.Errorf("%w: the faces cannot be wound consistently, so the shell is not orientable", ErrMalformed)
				}
			}
		}
		pieces++
	}
	if pieces != shells {
		return fmt.Errorf("%w: the solid names %d shells and its faces make %d closed pieces", ErrMalformed, shells, pieces)
	}
	// A piece's volume decides its sense: the first is the solid and takes a positive volume, the rest are voids.
	volume := make([]float64, pieces)
	for i, t := range tris {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		a, b, c := r.verts[t[0]], r.verts[t[1]], r.verts[t[2]]
		volume[piece[i]] += a.Dot(b.Cross(c)) / 6
	}
	for i := range tris {
		if err := r.poll.Add(1); err != nil {
			return err
		}
		want := 1.0
		if piece[i] > 0 {
			want = -1
		}
		if volume[piece[i]]*want < 0 {
			tris[i][1], tris[i][2] = tris[i][2], tris[i][1]
		}
	}
	return nil
}

// endsOf returns the two vertices, the lower first, of the side of t that lies on the edge numbered e. t has one.
func endsOf(t [3]int, number *edgetable.Table, e int) (int, int) {
	for k := range 3 {
		a, b := t[k], t[(k+1)%3]
		if a > b {
			a, b = b, a
		}
		if n, ok := number.Get(a, b); ok && n == e {
			return a, b
		}
	}
	return 0, 0
}
