package threadpart

import (
	"context"
	"fmt"
	"math"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/screwshell"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// plate is the part with the threaded circle moved past the groove's root, as a mesh whose ring corners stand at the
// shell's own stations. Its wall over the ring is left out of the part: the threaded wall replaces it.
type plate struct {
	mesh *topo.Mesh
	beta []float64
	role []string // each facet's role in the part, or empty for the wall over the ring
	// ring lists the corners over each station, at the near end and the far one.
	ring [2][]int
	// The corners' reference is an exact prism (§5). stray is the most a held corner stands off its own there, and clear a
	// floor under the least distance between two separate pieces of the reference's section and end face.
	stray, clear float64
}

func (s *site) plate(ctx context.Context, hooks Hooks, in screwshell.Input, at []float64, chord, gap float64) (*plate, error) {
	pp := s.part
	radius := in.Q[1][0] + gap
	if s.req.External {
		radius = in.Q[1][0] - gap
	}
	loops := slices.Clone(s.loops)
	loops[s.loop] = s.ring(at, radius)
	body, err := prismrecord.Build(ctx, hooks.Env(s.req.Part.Origin.Producer), prismrecord.Payload{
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
	p := &plate{mesh: m, role: make([]string, len(m.Triangles))}
	if p.beta, err = topobuild.VertexBounds(m); err != nil {
		return nil, err
	}
	flat, end, err := s.reference(p, in.Gap)
	if err != nil {
		return nil, err
	}
	thin, sides, onRing, err := s.faces(p, flat, end)
	if err != nil {
		return nil, err
	}
	if p.clear, err = screwshell.Clearance(ctx, flat, sides, thin); err != nil {
		return nil, err
	}
	return p, s.stations(p, at, end, onRing)
}

// reference reads the exact prism the plate's corners belong to: over the plane loops flat, whose floats are taken as
// exact numbers, between the heights 0 and the wall's length. The mesher lists the two corners over one section point one
// after the other, so flat is taken from the first and kept for the second. end is 0 for a corner at the near end, 1 at
// the far one.
func (s *site) reference(p *plate, room float64) (flat [][2]float64, end []int, err error) {
	verts := p.mesh.Vertices
	if len(verts)%2 != 0 {
		return nil, nil, declined("the plate has a corner between its ends")
	}
	flat, end = make([][2]float64, len(verts)), make([]int, len(verts))
	o, u := s.req.Frame.Origin(), s.req.Frame.U()
	seen := s.turn.Scale(-math.Copysign(1, u.Cross(s.turn).Dot(s.axis))) // so that flat is the near end seen from outside
	for i, v := range verts {
		d := v.Sub(o)
		z := 0.0
		if d.Dot(s.axis) > s.req.Length/2 {
			end[i], z = 1, s.req.Length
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
// floor under the least height of an end face's facets, and onRing the corners the wall over the ring uses.
func (s *site) faces(p *plate, flat [][2]float64, end []int) (thin float64, sides [][2]int, onRing map[int]struct{}, err error) {
	drop := fmt.Sprintf("side(%d,", s.loop)
	near, far := s.ends()
	thin, onRing = math.Inf(1), map[int]struct{}{}
	for i, t := range p.mesh.Triangles {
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
		dropped := strings.HasPrefix(role, drop)
		if !dropped {
			p.role[i] = role
		}
		// A wall's facet stands on one side of the section, with its third corner over an end of that side.
		for k := range t {
			if dropped {
				onRing[t[k]] = struct{}{}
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

// stations finds the ring's two corners over each station.
func (s *site) stations(p *plate, at []float64, end []int, onRing map[int]struct{}) error {
	for e := range p.ring {
		p.ring[e] = slices.Repeat([]int{-1}, len(at))
	}
	if len(onRing) != 2*len(at) {
		return declined("the plate's ring lost a corner")
	}
	for v := range onRing {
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
		p.ring[end[v]][k%len(at)] = v
	}
	if slices.Contains(p.ring[0], -1) || slices.Contains(p.ring[1], -1) {
		return declined("the plate's ring lost a corner")
	}
	return nil
}

// mesh is the whole part's.
type mesh struct {
	verts []r3.Vec
	beta  []float64
	tris  [][3]int
	// role names each facet's face of the part, or is empty for a facet of the threaded wall, whose place in the shell's
	// list is the facet's own.
	role  []string
	shell int // how many of the corners and of the facets are the shell's
	walls int
}

// join puts the shell, the plate and the flat strips between their rims and rings into one mesh.
func (s *site) join(sh *screwshell.Shell, p *plate) (*mesh, error) {
	off := len(sh.Verts)
	m := &mesh{verts: append(slices.Clip(sh.Verts), p.mesh.Vertices...), beta: append(slices.Clip(sh.Beta), p.beta...),
		tris: slices.Clone(sh.Tris), role: make([]string, len(sh.Tris)), shell: off, walls: len(sh.Tris)}
	near, far := s.ends()
	names := [2]string{near, far}
	put := func(e, a, b, c int) { // wound to face out of the end e
		if n := m.verts[b].Sub(m.verts[a]).Cross(m.verts[c].Sub(m.verts[a])).Dot(s.axis); n < 0 != (e == 0) {
			b, c = c, b
		}
		m.tris, m.role = append(m.tris, [3]int{a, b, c}), append(m.role, names[e])
	}
	for i, t := range p.mesh.Triangles {
		if p.role[i] != "" {
			m.tris, m.role = append(m.tris, [3]int{t[0] + off, t[1] + off, t[2] + off}), append(m.role, p.role[i])
		}
	}
	for e := range p.ring {
		n, rim := len(p.ring[e]), sh.Rim[e]
		for k := range n {
			from, to := p.ring[e][k]+off, p.ring[e][(k+1)%n]+off
			lo, hi := k, k+1
			if e == 1 && sh.First != nil {
				lo, hi = sh.First[k], sh.First[k+1]
			}
			if hi > len(rim) {
				return nil, declined("the shell's rim does not match its stations")
			}
			mid := (lo + hi) / 2
			for i := lo; i < mid; i++ {
				put(e, from, rim[i], rim[(i+1)%len(rim)])
			}
			put(e, from, to, rim[mid%len(rim)])
			for i := mid; i < hi; i++ {
				put(e, to, rim[i], rim[(i+1)%len(rim)])
			}
		}
	}
	return m, nil
}

// up is an upper bound on the difference of a sum rounded up and one of its terms.
func up(sum, term float64) float64 { return max(0, intervaljet.Up(sum-term)) }
