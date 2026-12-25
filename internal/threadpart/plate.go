package threadpart

import (
	"context"
	"math"
	"math/bits"
	"slices"

	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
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
}

func newPlate(ctx context.Context, work *proofbound.WorkBudget, hooks Hooks, part *topo.Body, walls []*threaded) (*plate, error) {
	if err := take(work, len(walls[0].loops)); err != nil {
		return nil, err
	}
	pp, loops := walls[0].part, slices.Clone(walls[0].loops)
	chord, gap := math.Inf(1), math.Inf(1)
	for _, w := range walls {
		ring, err := w.site.ring(work, w.at, w.ringRadius())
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
	body, err := prismrecord.Build(topo.WithTransientIDs(ctx, part.Doc), hooks.Env(part.Origin.Producer), prismrecord.Payload{
		Profile: momentinput.Profile{Outer: loops[0], Holes: loops[1:]}, Frame: pp.Frame, Xform: pp.Xform,
		Z0: pp.Z0, Z1: pp.Z1, Z0Denoted: pp.Z0Denoted, Z1Denoted: pp.Z1Denoted}, freeform.NewFreeformWork())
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
	p := &plate{site: walls[0].site, mesh: m, role: make([]string, len(m.Triangles))}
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
	if p.clear, err = screwshell.ClearanceWithin(work, flat, sides, thin); err != nil {
		return nil, err
	}
	for _, w := range walls {
		if err := w.stations(work, p, end, onRing[w.loop]); err != nil {
			return nil, err
		}
	}
	return p, nil
}

// reference reads the exact prism the plate's corners belong to: over the plane loops flat, whose floats are taken as
// exact numbers, between the heights 0 and the wall's length. The mesher lists the two corners over one section point one
// after the other, so flat is taken from the first and kept for the second. end is 0 for a corner at the near end, 1 at
// the far one.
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
	o, u := s.req.Frame.Origin(), s.req.Frame.U()
	seen := s.turn.Scale(-math.Copysign(1, u.Cross(s.turn).Dot(s.axis))) // so that flat is the near end seen from outside
	for i, v := range verts {
		if err := work.Step(); err != nil {
			return nil, nil, err
		}
		d := v.Sub(o)
		z := 0.0
		if d.Dot(s.axis) > s.span()/2 {
			end[i], z = 1, s.span()
		}
		if flat[i] = [2]float64{d.Dot(u), d.Dot(seen)}; i%2 == 1 {
			if flat[i] = flat[i-1]; end[i] == end[i-1] {
				return nil, nil, declined("the plate has a corner between its ends")
			}
		}
		x, y := flat[i][0], flat[i][1]
		off := v.Sub(o.Add(u.Scale(x)).Add(seen.Scale(y)).Add(s.axis.Scale(z))).Len()
		p.stray = max(p.stray, off*(1+0x1p-40)+0x1p-48*(taxi(v)+taxi(o)+math.Abs(x)+math.Abs(y)+z))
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
		if role == near || role == far {
			p.role[i] = role
			a, b, c := flat[t[0]], flat[t[1]], flat[t[2]]
			if role == far {
				b, c = c, b
			}
			thin = min(thin, screwshell.Height(a, b, c))
			continue
		}
		li, side, _ := displacedface.FaceLoop(p.mesh.Source[i])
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
			if end[a] == 0 { // the end face runs the other way along it
				sides = append(sides, [2]int{b, a})
			}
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

// stations finds the ring's two corners over each station. end is 1 at the far end of the plate's own site.
func (s *threaded) stations(work *proofbound.WorkBudget, p *plate, end []int, onRing map[int]struct{}) error {
	at, turned := s.at, 0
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
		s.ring[end[v]^turned][k%len(at)] = v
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
	// floor is the facet each blind wall's floor starts at, by wall, and blind a floor under the least distance between
	// two pieces that share no corner, one of them a floor's or a far fan's (§5, steps 14 to 17).
	floor map[int]int
	blind float64
}

// join puts the shells, the plate and the flat strips between their rims and rings into one mesh.
func join(work *proofbound.WorkBudget, walls []*threaded, p *plate) (*mesh, error) {
	corners, facets := len(p.mesh.Vertices), len(p.mesh.Triangles)
	for _, w := range walls { // a strip has a facet for each side of the ring and each side of the rim
		corners += len(w.shell.Verts)
		facets += len(w.shell.Tris) + 2*len(w.at) + len(w.shell.Rim[0]) + len(w.shell.Rim[1])
	}
	if err := work.Reserve(uint64(2 * (corners + facets))); err != nil {
		return nil, err
	}
	m := &mesh{verts: make([]r3.Vec, 0, corners+2*len(walls)), beta: make([]float64, 0, corners+2*len(walls)), tris: make([][3]int, 0, facets),
		role: make([]string, 0, facets), floor: map[int]int{}, blind: math.Inf(1)}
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
	}
	off := len(m.verts)
	m.shells, m.facets, m.role = off, len(m.tris), m.role[:len(m.tris)]
	if err := work.SpendWork(uint64(len(p.mesh.Vertices))); err != nil {
		return nil, err
	}
	m.verts, m.beta = append(m.verts, p.mesh.Vertices...), append(m.beta, p.beta...)
	for i, t := range p.mesh.Triangles {
		if err := work.Step(); err != nil {
			return nil, err
		}
		if p.role[i] != "" {
			m.tris, m.role = append(m.tris, [3]int{t[0] + off, t[1] + off, t[2] + off}), append(m.role, p.role[i])
		}
	}
	for i, w := range walls {
		if err := m.strips(work, w, m.from[i], off); err != nil {
			return nil, err
		}
		if w.req.Blind != nil {
			m.floor[i] = len(m.tris)
			if err := m.fans(work, w, m.from[i], off, centres); err != nil {
				return nil, err
			}
			centres += 2
		}
	}
	return m, nil
}

// floorRole is the role of the facets of a blind wall's floor, which is none of the part's faces.
const floorRole = "floor"

// fans closes a blind wall w: its floor over the shell's far rim, about the corner at, and the plate's far end over the
// ring, about the corner after it. It lowers m.blind to the figures of §5, steps 14 to 17, as the held corners give them.
func (m *mesh) fans(work *proofbound.WorkBudget, w *threaded, from, off, at int) error {
	_, far := w.ends()
	rim, ring := w.shell.Rim[1], w.ring[1]
	if err := work.SpendWork(uint64(2*(len(rim)+len(ring)) + len(w.shell.Tris))); err != nil {
		return err
	}
	put := func(a, b, c int, out r3.Vec, role string) {
		if m.verts[b].Sub(m.verts[a]).Cross(m.verts[c].Sub(m.verts[a])).Dot(out) < 0 {
			b, c = c, b
		}
		m.tris, m.role = append(m.tris, [3]int{a, b, c}), append(m.role, role)
		pa, pb, pc := m.verts[a], m.verts[b], m.verts[c]
		long := max(pb.Sub(pa).Len(), pc.Sub(pb).Len(), pa.Sub(pc).Len())
		m.blind = min(m.blind, pb.Sub(pa).Cross(pc.Sub(pa)).Len()/long*(1-0x1p-40)) // the facet's least height
	}
	onRim := make(map[int]struct{}, len(rim))
	for i, v := range rim {
		onRim[v] = struct{}{}
		put(at, v+from, rim[(i+1)%len(rim)]+from, w.axis.Scale(-1), floorRole) // the floor faces the mouth
	}
	for k, v := range ring {
		put(at+1, v+off, ring[(k+1)%len(ring)]+off, w.axis, far)
	}
	// R3 at the floor's plane: every corner off the rim is at least rise above it, and a facet with one on it reaches at most along.
	rise, along := math.Inf(1), 0.0
	o := m.verts[at]
	for _, t := range w.shell.Tris {
		foot, long := false, 0.0
		for k, v := range t {
			_, on := onRim[v]
			if foot = foot || on; !on {
				rise = min(rise, o.Sub(m.verts[v+from]).Dot(w.axis))
			}
			long = max(long, m.verts[v+from].Sub(m.verts[t[(k+1)%3]+from]).Len())
		}
		if foot {
			along = max(along, long)
		}
	}
	m.blind = min(m.blind, w.span()-w.req.Length, rise*(1-0x1p-40), m.blind*rise/(rise+along)*(1-0x1p-40))
	return nil
}

// blindRoom is half the least distance the blind walls' floors and far fans keep, once every corner has moved by need,
// or infinite without a blind wall.
func (m *mesh) blindRoom(need float64) float64 {
	return (m.blind - 4*need) / 2 * (1 - 0x1p-40)
}

// strips joins the rims of w, whose corners start at from, to its rings on the plate, whose corners start at off.
func (m *mesh) strips(work *proofbound.WorkBudget, w *threaded, from, off int) error {
	near, far := w.ends()
	names := [2]string{near, far}
	put := func(e, a, b, c int) { // wound to face out of the end e
		if n := m.verts[b].Sub(m.verts[a]).Cross(m.verts[c].Sub(m.verts[a])).Dot(w.axis); n < 0 != (e == 0) {
			b, c = c, b
		}
		m.tris, m.role = append(m.tris, [3]int{a, b, c}), append(m.role, names[e])
	}
	for e, ring := range w.ring {
		if e == 1 && w.req.Blind != nil {
			break // fans close it
		}
		n, rim := len(ring), w.shell.Rim[e]
		at := func(i int) int { return rim[i%len(rim)] + from }
		for k := range n {
			a, b := ring[k]+off, ring[(k+1)%n]+off
			lo, hi := k, k+1
			if e == 1 && w.shell.First != nil {
				lo, hi = w.shell.First[k], w.shell.First[k+1]
			}
			if hi > len(rim) {
				return declined("the shell's rim does not match its stations")
			}
			if err := work.SpendWork(uint64(1 + hi - lo)); err != nil {
				return err
			}
			mid := (lo + hi) / 2
			for i := lo; i < mid; i++ {
				put(e, a, at(i), at(i+1))
			}
			put(e, a, b, at(mid))
			for i := mid; i < hi; i++ {
				put(e, b, at(i), at(i+1))
			}
		}
	}
	return nil
}

// up is an upper bound on the difference of a sum rounded up and one of its terms.
func up(sum, term float64) float64 { return max(0, intervaljet.Up(sum-term)) }
