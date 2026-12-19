package prismtess

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

type xy struct{ x, y float64 }

func valid(p r3.Vec) bool {
	return math.Abs(p.X) <= 1024 && math.Abs(p.Y) <= 1024 && math.Abs(p.Z) <= 1024
}
func up(x float64) float64 { return math.Nextafter(x, math.Inf(1)) }
func exactSum(a, b float64) bool {
	s := a + b
	z := s - a
	return (a-(s-z))+(b-z) == 0
}
func (o *Observation) project(v r3.Vec) xy {
	if o.flip {
		return xy{v.X, -v.Y}
	}
	return xy{v.X, v.Y}
}
func (o *Observation) at(i int) xy         { return o.project(o.samples[i].lo) }
func (o *Observation) edge(i int) (xy, xy) { return o.at(i), o.at(o.samples[i].next) }

// sign certifies the determinant sign throughout the component boxes.
// Subtraction, product and final difference cost fewer than 16 unit
// roundoffs on the sum of product magnitudes. The larger padding also
// covers rounding the perturbation bound and absolute underflow.
func sign(a, b, c xy, e float64) int {
	x, y, u, v := b.x-a.x, b.y-a.y, c.x-a.x, c.y-a.y
	left, right := float64(x*v), float64(y*u)
	d := left - right
	perturb := 2*e*(math.Abs(x)+math.Abs(y)+math.Abs(u)+math.Abs(v)) + 8*e*e
	margin := perturb*1.00000000000001 + 1e-14*(math.Abs(left)+math.Abs(right)) + 1e-280
	if d > margin {
		return 1
	}
	if d < -margin {
		return -1
	}
	return 0
}

func (o *Observation) propose(ctx context.Context, r *rim) bool {
	w := r.forward
	f, t := o.pp.Frame.Origin(), o.pp.Xform.Translation()
	b := o.pp.Xform.Basis()
	if !exactSum(f.X, w.CU) || !exactSum(f.Y, w.CV) || !exactSum((f.X+w.CU)*b.EX.X, t.X) || !exactSum((f.Y+w.CV)*b.EY.Y, t.Y) {
		return false
	}
	center := o.pp.Point(w.CU, w.CV, o.pp.Z0)
	if !valid(center) {
		return false
	}
	r.center = o.project(center)
	n := r.end - r.first
	for k := range n {
		if !o.take(ctx, 8) {
			return false
		}
		i := r.first + k
		p := tessellation.CircularStation(w, (n-k)%n, n)
		old := o.samples[i].lo
		cur := o.pp.Point(p.U, p.V, o.pp.Z0)
		if !valid(cur) || cur.Z != old.Z {
			return false
		}
		hi := o.pp.Point(p.U, p.V, o.pp.Z1)
		if hi.X != cur.X || hi.Y != cur.Y || hi.Z != o.samples[i].hi.Z {
			return false
		}
		o.output.vertices[2*i], o.output.vertices[2*i+1] = cur, hi
		shift := up(up(math.Abs(cur.X-old.X)) + up(math.Abs(cur.Y-old.Y)))
		o.move = max(o.move, shift)
		x, y := up(math.Abs(old.X-center.X)), up(math.Abs(old.Y-center.Y))
		r.radius = max(r.radius, up(math.Sqrt(up(up(x*x)+up(y*y)))))
	}
	return true
}

// A separating direction is only a guess. Both endpoint projections
// must independently clear the disk.
func beyond(a, b, c xy, r float64) bool {
	x, y := b.x-a.x, b.y-a.y
	t := 0.0
	if a != b {
		t = max(0, min(1, ((c.x-a.x)*x+(c.y-a.y)*y)/(x*x+y*y)))
	}
	dx, dy := a.x-c.x+t*x, a.y-c.y+t*y
	// Use an outward Euclidean length for narrow diagonal clearances.
	length := up(math.Sqrt(up(up(dx*dx) + up(dy*dy))))
	limit := up(r * length)
	positive := func(p xy) bool {
		l, h := (p.x-c.x)*dx, (p.y-c.y)*dy
		return l+h > up(limit+1e-14*(math.Abs(l)+math.Abs(h))+1e-280)
	}
	return positive(a) && positive(b)
}

func (o *Observation) disks(ctx context.Context) bool {
	// Every held coordinate is bounded by 1024. Thus 1e-5 exceeds the
	// clearance floor (1e-9 times the diagonal plus four ulps).
	for i := range o.loops {
		r := &o.rims[i]
		if !r.circle {
			continue
		}
		for j := r.first; j < r.end; j++ {
			a, b := o.edge(j)
			if !o.take(ctx, 1) || sign(a, b, r.center, r.reach) != -1 {
				return false
			}
			for k := r.first; k < r.end; k++ {
				if !o.take(ctx, 2) {
					return false
				}
				if k != j && k != o.samples[j].next && sign(a, b, o.at(k), r.reach) != -1 {
					return false
				}
			}
		}
		for h := range o.loops {
			if !o.take(ctx, 1) {
				return false
			}
			if h == i {
				continue
			}
			other := &o.rims[h]
			gate := up(up(up(r.radius+r.sag)+2*r.reach) + 1e-5)
			gate = up(up(gate+other.sag) + 2*other.reach)
			if other.circle {
				if !beyond(other.center, other.center, r.center, up(gate+other.radius)) {
					return false
				}
				continue
			}
			for k := other.first; k < other.end; k++ {
				if !o.take(ctx, 3) {
					return false
				}
				a, b := o.edge(k)
				if !beyond(a, b, r.center, gate) {
					return false
				}
			}
		}
	}
	return true
}

// Select never edits the baseline. Corresponding triangle points move
// by at most the largest displacement of their three corners.
func (o *Observation) Select(ctx context.Context, m *topo.Mesh, out *STLResult) {
	if !o.take(ctx, 1) || ctx.Err() != nil || o.node == nil || o.n == 0 || o.lifts != o.n || o.loops != 1+len(o.pp.Profile.Holes) ||
		!m.BoundaryOK || !m.SymDiffOK || len(m.Vertices) != 2*o.n || len(m.Triangles) > maxFacets || len(m.Triangles) < 2*o.n ||
		len(m.Source) != len(m.Triangles) || &m.Vertices[0] != &o.node.Vertices[0] || &m.Triangles[0] != &o.node.Triangles[0] {
		return
	}
	p := &o.output
	p.nv, p.nt = len(m.Vertices), len(m.Triangles)
	for i := range o.n {
		if !o.take(ctx, 2) {
			return
		}
		a, b := m.Vertices[2*i], m.Vertices[2*i+1]
		if a != o.samples[i].lo || b != o.samples[i].hi || a.Z != m.Vertices[0].Z || b.Z != m.Vertices[1].Z {
			return
		}
		p.vertices[2*i], p.vertices[2*i+1] = a, b
	}
	changed := false
	for i := range o.loops {
		if !o.take(ctx, 1) {
			return
		}
		r := &o.rims[i]
		if r.circle {
			if !o.propose(ctx, r) {
				return
			}
			changed = true
		}
	}
	if !changed || !(m.Bound >= 0 && up(m.Bound+o.move) <= o.tol) {
		return
	}
	for i := range o.loops {
		if !o.take(ctx, 1) {
			return
		}
		r := &o.rims[i]
		r.reach = up(r.reach + 2*o.move)
		if !(r.reach < 1) {
			return
		}
	}
	if !o.disks(ctx) || !o.simple(ctx) || !o.caps(ctx, m) || o.off || ctx.Err() != nil {
		return
	}
	out.Mesh, out.Aligned = p, true
}
