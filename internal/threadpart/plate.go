package threadpart

import (
	"context"
	"math"
	"math/bits"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/screwshell"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// plate is the part with each threaded circle moved past its groove's root, as a mesh whose ring corners stand at that
// shell's own stations. Its walls over the rings are left out of the part: the threaded walls replace them.
type plate struct {
	*site // the first threaded wall's, whose axis the plate's ends are read along
	mesh  *topo.Mesh
	beta  []float64
	role  []string // each facet's role in the part, or empty for a wall over a ring
	// The corners' reference is an exact prism (§5). stray is the most a held corner stands off its own there, and clear a
	// floor under the least distance between two separate pieces of the reference's section and end face.
	stray, clear float64
	heights      []float64 // the levels of the flat faces, as site.heights gives them
}

func newPlate(ctx context.Context, work *proofbound.WorkBudget, hooks Hooks, part *topo.Body, walls []*threaded) (*plate, error) {
	if err := take(work, len(walls[0].loops)); err != nil {
		return nil, err
	}
	loops := slices.Clone(walls[0].loops)
	chord, gap := math.Inf(1), math.Inf(1)
	for _, w := range walls {
		if err := w.divide(work); err != nil {
			return nil, err
		}
		ring, err := w.site.ring(work, w.around, w.ringRadius())
		if err != nil {
			return nil, err
		}
		loops[w.loop] = ring
		chord, gap = min(chord, w.chord), min(gap, w.in.Gap)
	}
	// The plate's prism has two corners a side, and its mesh as many again on the round walls at this chord. The figure
	// covers the facets, corners, edges and faces of both.
	size := 0.0
	for _, l := range loops {
		if err := work.SpendWork(uint64(1 + len(l.Segments))); err != nil {
			return nil, err
		}
		for _, seg := range l.Segments {
			size++
			if c, ok := seg.(sectionrecord.CircleSeg); ok {
				size += math.Ceil(2 * math.Pi * math.Sqrt(c.Radius.Base()/chord))
			}
		}
	}
	if !(size <= maxRecords/16) {
		return nil, errWork
	}
	if err := take(work, 16*int(size)); err != nil {
		return nil, err
	}
	// The plate is a means to its mesh, so it takes none of the document's levels and curves.
	body, err := walls[0].ringed(topo.WithTransientIDs(ctx, part.Doc), hooks.Env(part.Origin.Producer), loops)
	if err != nil {
		return nil, err
	}
	m, err := hooks.Mesh(ctx, body, chord)
	if err != nil {
		return nil, err
	}
	if !m.SymDiffOK || !m.BoundaryOK {
		return nil, declined("the plate states no volume bound")
	}
	if err := take(work, len(m.Triangles)+len(m.Vertices)); err != nil {
		return nil, err
	}
	p := &plate{site: walls[0].site, mesh: m, role: make([]string, len(m.Triangles)), heights: walls[0].heights()}
	if p.beta, err = topobuild.VertexBoundsWithin(work, m); err != nil {
		return nil, err
	}
	flat, end, err := p.reference(work, gap)
	if err != nil {
		return nil, err
	}
	thin, sides, onRing, err := p.faces(work, flat, end, walls)
	if err != nil {
		return nil, err
	}
	if p.clear, err = screwshell.ClearanceWithin(work, flat, sides, thin, p.stack != nil); err != nil {
		return nil, err
	}
	for _, w := range walls {
		if err := w.stations(work, p, end, onRing[w.loop]); err != nil {
			return nil, err
		}
		if err := w.lower(work, p, flat); err != nil {
			return nil, err
		}
	}
	return p, nil
}

// divide sets the ring's angles: the stations, or for a recess each step in as many parts as keep the ring's sides within
// the wall's chord of the circle.
func (w *threaded) divide(work *proofbound.WorkBudget) error {
	w.around, w.split = w.at, 1
	h := w.req.Head
	if h == nil {
		return nil
	}
	w.split = max(1, int(math.Ceil(math.Sqrt(screwshell.BandOf(h.Radius, 0, 0, w.at).Sag/w.chord))))
	if err := take(work, 4*w.split*len(w.at)); err != nil { // the angles, the lower ring and the sums over them
		return err
	}
	w.around = make([]float64, 0, w.split*len(w.at))
	for k, a := range w.at {
		next := 1.0
		if k+1 < len(w.at) {
			next = w.at[k+1]
		}
		for j := range w.split {
			w.around = append(w.around, a+(next-a)*float64(j)/float64(w.split))
		}
	}
	w.band = screwshell.BandOf(h.Radius, h.Depth, w.in.Rounding(), w.around)
	return nil
}

// lower makes the recess's ring at its floor, whose corners belong to the reference's ring at the depth of the recess.
func (w *threaded) lower(work *proofbound.WorkBudget, p *plate, flat [][2]float64) error {
	if w.req.Head == nil {
		return nil
	}
	if err := work.SpendWork(uint64(len(w.around))); err != nil {
		return err
	}
	w.low = make([]r3.Vec, len(w.around))
	for k, a := range w.around {
		sin, cos := math.Sincos(2 * math.Pi * a)
		c := w.across(w.req.Head.Radius*cos, w.req.Head.Radius*sin)
		w.low[k] = w.part.Point(c.U, c.V, w.level(0))
		z := w.req.Head.Depth
		if w.down != p.down { // the plate's heights run from the end of its own first wall
			z = p.span() - z
		}
		p.stray = max(p.stray, p.astray(w.low[k], flat[w.ring[0][k]], z))
	}
	return nil
}

// astray is how far v stands off the reference's corner over the section point at, at the height z.
func (p *plate) astray(v r3.Vec, at [2]float64, z float64) float64 {
	o, u, seen := p.origin()
	off := v.Sub(o.Add(u.Scale(at[0])).Add(seen.Scale(at[1])).Add(p.axis.Scale(z))).Len()
	return off*(1+0x1p-40) + 0x1p-48*(taxi(v)+taxi(o)+math.Abs(at[0])+math.Abs(at[1])+z)
}

// origin is the reference's own frame, at the plate's near end on the first wall's axis. seen turns the section so that it
// is the near end seen from outside.
func (p *plate) origin() (o, u, seen r3.Vec) {
	s := p.site
	u = s.req.Frame.U()
	return s.req.Frame.Origin().Sub(s.axis.Scale(s.mouth)), u, s.turn.Scale(-math.Copysign(1, u.Cross(s.turn).Dot(s.axis)))
}

// reference reads the exact prism the plate's corners belong to: over the plane loops flat, whose floats are taken as
// exact numbers, between the heights 0 and the wall's length, or for a stack over the loops of each slab between its two
// levels. The mesher lists the two corners over one section point one
// after the other, so flat is taken from the first and kept for the second. end is the
// number of the corner's level in heights.
func (p *plate) reference(work *proofbound.WorkBudget, room float64) (flat [][2]float64, end []int, err error) {
	s := p.site
	verts := p.mesh.Vertices
	if len(verts)%2 != 0 {
		return nil, nil, declined("the plate has a corner between its ends")
	}
	if err := work.Reserve(uint64(2 * len(verts))); err != nil {
		return nil, nil, err
	}
	flat, end = make([][2]float64, len(verts)), make([]int, len(verts))
	o, u, seen := p.origin()
	for i, v := range verts {
		if err := work.Step(); err != nil {
			return nil, nil, err
		}
		d := v.Sub(o)
		h := d.Dot(s.axis)
		k, _ := slices.BinarySearch(p.heights, h)
		if k == len(p.heights) || k > 0 && h-p.heights[k-1] <= p.heights[k]-h {
			k--
		}
		z := p.heights[k]
		end[i] = k
		if flat[i] = [2]float64{d.Dot(u), d.Dot(seen)}; i%2 == 1 {
			if flat[i] = flat[i-1]; end[i] == end[i-1] {
				return nil, nil, declined("the plate has a corner between its ends")
			}
		}
		p.stray = max(p.stray, p.astray(v, flat[i], z))
	}
	if !(p.stray < room) {
		return nil, nil, declined("the plate has a corner between its ends")
	}
	return flat, end, nil
}

// faces names each facet of the plate and lists the sides of its section, each with the material on its left. thin is a
// floor under the least height of an end face's facets, and onRing the corners the wall over each ring uses, by loop.
func (p *plate) faces(work *proofbound.WorkBudget, flat [][2]float64, end []int, walls []*threaded) (thin float64, sides [][2]int, onRing map[int]map[int]struct{}, err error) {
	near, far := p.ends()
	thin, onRing = math.Inf(1), map[int]map[int]struct{}{}
	flats, columns := map[string]*flatFace{}, map[int]*column{}
	for _, w := range walls {
		onRing[w.loop] = map[int]struct{}{}
	}
	if err := work.Reserve(uint64(len(p.mesh.Triangles) + len(p.mesh.Vertices))); err != nil { // the sides and the rings' corners
		return 0, nil, nil, err
	}
	for i, t := range p.mesh.Triangles {
		if err := work.SpendWork(3); err != nil {
			return 0, nil, nil, err
		}
		role := p.mesh.Source[i].Origins[0].Role
		level := end[t[0]] == end[t[1]] && end[t[1]] == end[t[2]]
		if role == near || role == far || p.stack != nil && level {
			p.role[i] = role
			if w := walls[0]; w.boss {
				switch {
				case role == near:
					p.role[i] = "" // the rod's free end is a fan over the shell's rim
				case level && end[t[0]] == 1:
					w.far = role
				}
			}
			if p.rises(role) {
				t[1], t[2] = t[2], t[1]
			}
			thin = min(thin, screwshell.Height(flat[t[0]], flat[t[1]], flat[t[2]]))
			if p.stack == nil {
				continue
			}
			if !level {
				return 0, nil, nil, declined("the plate has a flat face off its level")
			}
			if err := work.Reserve(1); err != nil {
				return 0, nil, nil, err
			}
			if flats[role] == nil {
				flats[role] = &flatFace{level: end[t[0]]}
			}
			f := flats[role]
			if f.level != end[t[0]] {
				return 0, nil, nil, declined("the plate has a flat face off its level")
			}
			f.tris = append(f.tris, t)
			continue
		}
		li, side := p.loopOf(p.mesh.Source[i])
		if p.stack != nil {
			if !side {
				return 0, nil, nil, declined("the plate has a wall of another make")
			}
			if columns[li] == nil {
				columns[li] = &column{low: min(end[t[0]], end[t[1]], end[t[2]]), high: max(end[t[0]], end[t[1]], end[t[2]]), corner: t[0]}
			}
		}
		ring, dropped := onRing[li]
		dropped = dropped && side
		if !dropped {
			p.role[i] = role
		}
		// A wall's facet stands on one side of the section, with its third corner over an end of that side.
		for k := range t {
			if dropped {
				ring[t[k]] = struct{}{}
			}
			a, b, c := t[k], t[(k+1)%3], t[(k+2)%3]
			if end[a] != end[b] {
				continue
			}
			if c^1 != a && c^1 != b {
				return 0, nil, nil, declined("the plate has a wall of another make")
			}
			if end[a] < end[c] { // the face at its lower end runs the other way along it
				sides = append(sides, [2]int{b, a})
			}
		}
	}
	if w := walls[0]; w.boss && w.far == "" {
		return 0, nil, nil, declined("the plate has no face at the shoulder")
	}
	if p.stack != nil {
		if thin, err = shoulders(work, flat, flats, columns, thin); err != nil {
			return 0, nil, nil, err
		}
	}
	return thin, sides, onRing, nil
}

// ends names the part's faces at the wall's near end and far end.
func (s *site) ends() (near, far string) {
	if s.down {
		return provenance.RoleCapEnd, provenance.RoleCapStart
	}
	return provenance.RoleCapStart, provenance.RoleCapEnd
}

// stations finds the ring's two corners over each of its angles. end is zero at the near end of the plate's own site.
func (s *threaded) stations(work *proofbound.WorkBudget, p *plate, end []int, onRing map[int]struct{}) error {
	at, turned := s.around, 0
	if s.down != p.down {
		turned = 1
	}
	if err := take(work, 4*len(at)); err != nil { // both rings, filled and then checked
		return err
	}
	for e := range s.ring {
		s.ring[e] = slices.Repeat([]int{-1}, len(at))
	}
	if len(onRing) != 2*len(at) {
		return declined("the plate's ring lost a corner")
	}
	for v := range onRing {
		if err := work.SpendWork(uint64(bits.Len(uint(len(at))))); err != nil { // the search
			return err
		}
		d := p.mesh.Vertices[v].Sub(s.req.Frame.Origin())
		a := math.Atan2(d.Dot(s.turn), d.Dot(s.req.Frame.U())) / (2 * math.Pi)
		a -= math.Floor(a)
		k, _ := slices.BinarySearch(at, a) // at rises from zero to below one
		apart := func(k int) float64 {
			x := math.Abs(a - at[k%len(at)])
			return min(x, 1-x)
		}
		if before := (k + len(at) - 1) % len(at); apart(before) < apart(k) {
			k = before
		}
		e := turned
		if end[v] != 0 {
			e = 1 - turned
		}
		s.ring[e][k%len(at)] = v
	}
	if slices.Contains(s.ring[0], -1) || slices.Contains(s.ring[1], -1) {
		return declined("the plate's ring lost a corner")
	}
	return nil
}

// mesh is the whole part's: the walls' shells in turn, then the plate and the strips.
type mesh struct {
	verts []r3.Vec
	beta  []float64
	tris  [][3]int
	// role names each facet's face of the part, or is empty for a facet of a threaded wall.
	role []string
	// from is where each shell's corners start, facet where its facets do, and shells and facets how many the shells have.
	from, facet    []int
	shells, facets int
	// own are the facets of the faces that are none of the plain part's, and flat a floor under the least distance between
	// two pieces that share no corner, one of them such a face's, a far fan's or a recess's strip's (§5, steps 14 to 21).
	own  []ownFace
	flat float64
}

// ownFace is a floor or a recess's wall: the facets from first to end, of the wall numbered wall.
type ownFace struct {
	wall, first, end int
	round            bool // the recess's wall
}

// join puts the shells, the plate and the flat strips between their rims and rings into one mesh.
func join(work *proofbound.WorkBudget, walls []*threaded, p *plate) (*mesh, error) {
	corners, facets := len(p.mesh.Vertices), len(p.mesh.Triangles)
	for _, w := range walls { // a strip has a facet for each side of the ring and each side of the rim
		corners += len(w.shell.Verts)
		facets += len(w.shell.Tris) + 2*len(w.around) + len(w.shell.Rim[0]) + len(w.shell.Rim[1]) + 2*len(w.low)
		corners += len(w.low)
	}
	if err := work.Reserve(uint64(2 * (corners + facets))); err != nil {
		return nil, err
	}
	m := &mesh{verts: make([]r3.Vec, 0, corners+2*len(walls)), beta: make([]float64, 0, corners+2*len(walls)), tris: make([][3]int, 0, facets),
		role: make([]string, 0, facets), flat: math.Inf(1)}
	for _, w := range walls {
		if err := work.SpendWork(uint64(len(w.shell.Verts))); err != nil {
			return nil, err
		}
		off := len(m.verts)
		m.from, m.facet = append(m.from, off), append(m.facet, len(m.tris))
		m.verts, m.beta = append(m.verts, w.shell.Verts...), append(m.beta, w.shell.Beta...)
		for _, t := range w.shell.Tris {
			if err := work.Step(); err != nil {
				return nil, err
			}
			m.tris = append(m.tris, [3]int{t[0] + off, t[1] + off, t[2] + off})
		}
	}
	centres := len(m.verts) // a blind wall's two fans each turn about a corner on the axis, which the held check moves too
	for _, w := range walls {
		if w.req.Blind != nil {
			c := w.circle.Center
			m.verts = append(m.verts, w.in.At(0, 0, w.req.Length), w.part.Point(c.U, c.V, w.level(w.span())))
			m.beta = append(m.beta, w.shell.Round, w.shell.Round)
		}
		if w.boss { // the fan over the free end turns about one
			m.verts, m.beta = append(m.verts, w.in.At(0, 0, 0)), append(m.beta, w.shell.Round)
		}
	}
	lows := len(m.verts) // the recesses' lower rings
	for _, w := range walls {
		m.verts = append(m.verts, w.low...)
		for range w.low {
			m.beta = append(m.beta, proofbound.AbsSumUpper(w.band.Sag, w.shell.Round))
		}
	}
	off := len(m.verts)
	m.shells, m.facets, m.role = off, len(m.tris), m.role[:len(m.tris)]
	if err := work.SpendWork(uint64(len(p.mesh.Vertices))); err != nil {
		return nil, err
	}
	at, err := m.plateCorners(work, walls, p)
	if err != nil {
		return nil, err
	}
	for i, t := range p.mesh.Triangles {
		if err := work.Step(); err != nil {
			return nil, err
		}
		if p.role[i] != "" {
			m.tris, m.role = append(m.tris, [3]int{at(t[0]) + off, at(t[1]) + off, at(t[2]) + off}), append(m.role, p.role[i])
		}
	}
	for i, w := range walls {
		if w.low != nil {
			if err := m.recess(work, w, i, off, lows, p.clear); err != nil {
				return nil, err
			}
			lows += len(w.low)
		} else if w.boss {
			if err := m.rod(work, w, m.from[i], off, centres, p.clear); err != nil {
				return nil, err
			}
			centres++
		} else if err := m.strips(work, w, m.from[i], off, w.ring); err != nil {
			return nil, err
		}
		if w.req.Blind != nil {
			if err := m.fans(work, w, i, off, centres); err != nil {
				return nil, err
			}
			centres += 2
		}
	}
	return m, nil
}

// plateCorners adds the plate's corners and returns where each one went. Beside a rod that ends at a shoulder the plate's
// free end and its wall over the ring are left out, so the corners they alone used are dropped, and the ring at the
// shoulder is renumbered. Every other part keeps them all.
func (m *mesh) plateCorners(work *proofbound.WorkBudget, walls []*threaded, p *plate) (func(int) int, error) {
	w := walls[0]
	if !w.boss { // join has charged the copy
		m.verts, m.beta = append(m.verts, p.mesh.Vertices...), append(m.beta, p.beta...)
		return func(v int) int { return v }, nil
	}
	// Two lists over the plate's corners, and here the passes over its facets and the ring at the shoulder. join has
	// charged the pass over the corners.
	if err := work.Reserve(uint64(2 * len(p.mesh.Vertices))); err != nil {
		return nil, err
	}
	if err := work.SpendWork(uint64(len(p.mesh.Triangles) + 2*len(w.ring[1]))); err != nil {
		return nil, err
	}
	at := make([]int, len(p.mesh.Vertices))
	used := make([]bool, len(at))
	for i, t := range p.mesh.Triangles {
		if p.role[i] != "" {
			used[t[0]], used[t[1]], used[t[2]] = true, true, true
		}
	}
	for _, v := range w.ring[1] {
		used[v] = true
	}
	n := 0
	for v, in := range used {
		if in {
			at[v], n = n, n+1
			m.verts, m.beta = append(m.verts, p.mesh.Vertices[v]), append(m.beta, p.beta[v])
		}
	}
	for k, v := range w.ring[1] {
		w.ring[1][k] = at[v]
	}
	return func(v int) int { return at[v] }, nil
}

// rod joins w, a rod that ends at a shoulder, to the plate: the strip from the shell's far rim to the ring, which is part
// of the shoulder's face, and the fan over its near rim about the corner centre, which is the rod's free end. It lowers
// m.flat to the figures of §5, steps 32 to 34. room is the plate's clearance.
func (m *mesh) rod(work *proofbound.WorkBudget, w *threaded, from, off, centre int, room float64) error {
	first := len(m.tris)
	if err := m.strips(work, w, from, off, w.ring); err != nil {
		return err
	}
	rim := w.shell.Rim[0]
	// The fan and the heights below, and the floors, which read each station as margin does.
	if err := work.SpendWork(uint64(16 * (len(m.tris) - first + len(rim) + len(w.at)))); err != nil {
		return err
	}
	c := w.in.Floors(w.at, w.gap, 0).Rim
	least := min(room, c)
	for _, t := range m.tris[first:] {
		least = min(least, m.height(t))
	}
	if err := m.foot(work, w, from, 1, least); err != nil {
		return err
	}
	near, _ := w.wallEnds()
	least = c
	for k, v := range rim {
		a, b := v+from, rim[(k+1)%len(rim)]+from
		if m.verts[a].Sub(m.verts[centre]).Cross(m.verts[b].Sub(m.verts[centre])).Dot(w.axis) > 0 {
			a, b = b, a // the free end faces back along the axis
		}
		m.tris, m.role = append(m.tris, [3]int{centre, a, b}), append(m.role, near)
		least = min(least, m.height([3]int{centre, a, b}))
	}
	return m.foot(work, w, from, 0, least)
}

// strips joins the rims of w, whose corners start at from, to the rings, whose corners start at off.
func (m *mesh) strips(work *proofbound.WorkBudget, w *threaded, from, off int, rings [2][]int) error {
	near, far := w.wallEnds()
	names, folds := [2]string{near, far}, false
	turns := 1.0 // the way the angles rise about the axis
	if w.req.Left {
		turns = -1
	}
	put := func(e, a, b, c int, sense float64) { // wound to face out of the end e
		n := m.verts[b].Sub(m.verts[a]).Cross(m.verts[c].Sub(m.verts[a])).Dot(w.axis)
		folds = folds || !(n*sense*turns > 0)
		if n < 0 != (e == 0 || w.boss) { // a shoulder's face looks back at the rod
			b, c = c, b
		}
		m.tris, m.role = append(m.tris, [3]int{a, b, c}), append(m.role, names[e])
	}
	for e, ring := range rings {
		if e == 0 && w.boss {
			continue // the fan closes it
		}
		if e == 1 && w.req.Blind != nil {
			break // fans close it
		}
		rim := w.shell.Rim[e]
		at := func(i int) int { return rim[i%len(rim)] + from }
		out := func(i int) int { return ring[i%len(ring)] + off }
		for k := range w.at {
			lo, hi := k, k+1
			if e == 1 && w.shell.First != nil {
				lo, hi = w.shell.First[k], w.shell.First[k+1]
			}
			if hi > len(rim) {
				return declined("the shell's rim does not match its stations")
			}
			if err := work.SpendWork(uint64(w.split + hi - lo)); err != nil {
				return err
			}
			mid := (lo + hi) / 2
			for i := lo; i < mid; i++ {
				put(e, out(k*w.split), at(i), at(i+1), -1)
			}
			for j := k * w.split; j < (k+1)*w.split; j++ {
				put(e, out(j), out(j+1), at(mid), 1)
			}
			for i := mid; i < hi; i++ {
				put(e, out((k+1)*w.split), at(i), at(i+1), -1)
			}
		}
	}
	if folds && (w.low != nil || w.boss) { // a plain ring's own figures rule it out (§5, step 6)
		return declined("a strip folds")
	}
	return nil
}

// recess joins w, wall i, to the plate through its recess: the band from the plate's ring to the lower one, whose corners
// start at low, the recess's floor and the far strip. room is the plate's clearance. It lowers m.flat to the figures of §5, steps 19 to 21.
func (m *mesh) recess(work *proofbound.WorkBudget, w *threaded, i, off, low int, room float64) error {
	n, near := len(w.around), w.ring[0]
	if err := work.SpendWork(uint64(16 * (n + len(w.shell.Rim[1]) + len(w.at)))); err != nil { // the facets here, and their heights below
		return err
	}
	first := len(m.tris)
	rings := [2][]int{make([]int, n), w.ring[1]}
	side := 0.0
	for k := range n {
		next := (k + 1) % n
		rings[0][k] = low + k - off
		a, b, c, d := near[k]+off, near[next]+off, low+k, low+next
		in := w.in.At(0, 0, 0).Sub(m.verts[c]) // the wall faces its axis
		if m.verts[b].Sub(m.verts[a]).Cross(m.verts[c].Sub(m.verts[a])).Dot(in) < 0 {
			a, b, c, d = b, a, d, c
		}
		m.tris, m.role = append(m.tris, [3]int{a, b, c}, [3]int{b, d, c}), append(m.role, ownRole, ownRole)
		m.beta[near[k]+off] = proofbound.AbsSumUpper(m.beta[near[k]+off], w.band.Sag, w.shell.Round)
		side = max(side, m.verts[d].Sub(m.verts[c]).Len())
	}
	floor := len(m.tris)
	m.own = append(m.own, ownFace{wall: i, first: first, end: floor, round: true})
	if err := m.strips(work, w, m.from[i], off, rings); err != nil {
		return err
	}
	end := floor + n + len(w.shell.Rim[0]) // the strip at the near end comes first
	m.own = append(m.own, ownFace{wall: i, first: floor, end: end})
	least := min(room, w.in.Floors(w.at, w.gap, 0).Rim)
	for x, t := range m.tris[floor:] {
		if floor+x < end {
			m.role[floor+x] = ownRole
		}
		least = min(least, m.height(t))
	}
	for e := range 2 {
		if err := m.foot(work, w, m.from[i], e, least); err != nil {
			return err
		}
	}
	m.flat = min(m.flat, least*w.req.Head.Depth/(w.req.Head.Depth+side)*(1-0x1p-40))
	return nil
}

// height is a floor under the least height of the facet t as its corners are held.
func (m *mesh) height(t [3]int) float64 {
	pa, pb, pc := m.verts[t[0]], m.verts[t[1]], m.verts[t[2]]
	long := max(pb.Sub(pa).Len(), pc.Sub(pb).Len(), pa.Sub(pc).Len())
	return pb.Sub(pa).Cross(pc.Sub(pa)).Len() / long * (1 - 0x1p-40)
}

// foot lowers m.flat for the shell of w, whose corners start at from, against what lies in the plane of its rim e and whose
// separate pieces are apart from each other: rule R3 at that plane. Every corner off the rim is at least rise from
// the plane, and a facet with a corner on it reaches at most along.
func (m *mesh) foot(work *proofbound.WorkBudget, w *threaded, from, e int, apart float64) error {
	rim := w.shell.Rim[e]
	if err := work.SpendWork(uint64(len(rim) + len(w.shell.Tris))); err != nil {
		return err
	}
	onRim := make(map[int]struct{}, len(rim))
	for _, v := range rim {
		onRim[v] = struct{}{}
	}
	rise, along := math.Inf(1), 0.0
	o := w.in.At(0, 0, float64(e)*w.req.Length)
	for _, t := range w.shell.Tris {
		foot, long := false, 0.0
		for k, v := range t {
			_, on := onRim[v]
			if foot = foot || on; !on {
				rise = min(rise, math.Abs(o.Sub(m.verts[v+from]).Dot(w.axis)))
			}
			long = max(long, m.verts[v+from].Sub(m.verts[t[(k+1)%3]+from]).Len())
		}
		if foot {
			along = max(along, long)
		}
	}
	m.flat = min(m.flat, apart, rise*(1-0x1p-40), apart*rise/(rise+along)*(1-0x1p-40))
	return nil
}

// ownRole is the role of the facets of an ownFace, which is none of the plain part's faces.
const ownRole = "own"

// fans closes a blind wall w, wall i: its floor over the shell's far rim, about the corner at, and the plate's far end over
// the ring, about the corner after it. It lowers m.flat to the figures of §5, steps 14 to 17, as the held corners give them.
func (m *mesh) fans(work *proofbound.WorkBudget, w *threaded, i, off, at int) error {
	_, far := w.ends()
	from, rim, ring := m.from[i], w.shell.Rim[1], w.ring[1]
	if err := work.SpendWork(uint64(2 * (len(rim) + len(ring)))); err != nil {
		return err
	}
	least := math.Inf(1)
	put := func(a, b, c int, out r3.Vec, role string) {
		if m.verts[b].Sub(m.verts[a]).Cross(m.verts[c].Sub(m.verts[a])).Dot(out) < 0 {
			b, c = c, b
		}
		m.tris, m.role = append(m.tris, [3]int{a, b, c}), append(m.role, role)
		least = min(least, m.height([3]int{a, b, c}))
	}
	first := len(m.tris)
	for k, v := range rim {
		put(at, v+from, rim[(k+1)%len(rim)]+from, w.axis.Scale(-1), ownRole) // the floor faces the mouth
	}
	m.own = append(m.own, ownFace{wall: i, first: first, end: len(m.tris)})
	for k, v := range ring {
		put(at+1, v+off, ring[(k+1)%len(ring)]+off, w.axis, far)
	}
	m.flat = min(m.flat, w.span()-w.req.Length)
	return m.foot(work, w, from, 1, least)
}

// flatRoom is half the least distance the pieces of m.flat keep, once every corner has moved by need, or infinite without
// a floor in a hole.
func (m *mesh) flatRoom(need float64) float64 {
	return (m.flat - 4*need) / 2 * (1 - 0x1p-40)
}

// up is an upper bound on the difference of a sum rounded up and one of its terms.
func up(sum, term float64) float64 { return max(0, intervaljet.Up(sum-term)) }
