package prismtess

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/topo"
)

type capEdge struct{ from, to, third int }
type capAudit struct {
	order, tmp [maxStations]int
	edges      [32768]capEdge
	degree     [maxStations]int
}

func between(a, b, c float64) bool { return a < b && b < c || a > b && b > c }
func separate(a, b, c, d xy) bool {
	if max(a.y, b.y) < min(c.y, d.y) || max(c.y, d.y) < min(a.y, b.y) {
		return true
	}
	x, y := sign(a, b, c, 0), sign(a, b, d, 0)
	if x*y > 0 {
		return true
	}
	return sign(c, d, a, 0)*sign(c, d, b, 0) > 0
}

func (o *Observation) leftX(i int) float64 {
	a, b := o.edge(i)
	return min(a.x, b.x)
}

// Sort boundary segments by left endpoint with a metered bottom-up merge.
func (o *Observation) simple(ctx context.Context) bool {
	src, dst := o.audit.order[:o.n], o.audit.tmp[:o.n]
	for i := range src {
		if !o.take(ctx, 1) {
			return false
		}
		src[i] = i
	}
	for width := 1; width < o.n; width *= 2 {
		for start := 0; start < o.n; start += 2 * width {
			if !o.take(ctx, 1) {
				return false
			}
			middle, end := min(o.n, start+width), min(o.n, start+2*width)
			i, j := start, middle
			for k := start; k < end; k++ {
				if !o.take(ctx, 2) {
					return false
				}
				if j == end || i < middle && o.leftX(src[i]) <= o.leftX(src[j]) {
					dst[k] = src[i]
					i++
				} else {
					dst[k] = src[j]
					j++
				}
			}
		}
		src, dst = dst, src
	}
	for k, i := range src {
		if !o.take(ctx, 2) {
			return false
		}
		a, b := o.edge(i)
		c := o.at(o.samples[o.samples[i].next].next)
		if a == b || sign(a, b, c, 0) == 0 && !between(a.x, b.x, c.x) && !between(a.y, b.y, c.y) {
			return false
		}
		for _, j := range src[k+1:] {
			if !o.take(ctx, 1) {
				return false
			}
			if o.leftX(j) > max(a.x, b.x) {
				break
			}
			if j == o.samples[i].next || i == o.samples[j].next {
				continue
			}
			u, v := o.edge(j)
			if !o.take(ctx, 5) || !separate(a, b, u, v) {
				return false
			}
		}
	}
	for i := range o.loops {
		if !o.take(ctx, 1) {
			return false
		}
		r := &o.rims[i]
		extreme := r.first
		for j := r.first + 1; j < r.end; j++ {
			if !o.take(ctx, 1) {
				return false
			}
			a, b := o.at(j), o.at(extreme)
			if a.x < b.x || a.x == b.x && a.y < b.y {
				extreme = j
			}
		}
		prev := extreme - 1
		if prev < r.first {
			prev = r.end - 1
		}
		a, b := o.edge(extreme)
		want := -1
		if i == 0 {
			want = 1
		}
		if sign(o.at(prev), a, b, 0) != want {
			return false
		}
		for j := range o.loops {
			if !o.take(ctx, 1) {
				return false
			}
			if j == i {
				continue
			}
			inside := false
			s := &o.rims[j]
			for k := s.first; k < s.end; k++ {
				if !o.take(ctx, 2) {
					return false
				}
				u, v := o.edge(k)
				if (u.y > a.y) == (v.y > a.y) {
					continue
				}
				det := sign(u, v, a, 0)
				if det == 0 {
					return false
				}
				if (det > 0) == (v.y > u.y) {
					inside = !inside
				}
			}
			if inside != (j == 0) {
				return false
			}
		}
	}
	return true
}

// Index the positive triangle on the left of a directed edge. Probing
// stops at the shared work ceiling, including on adversarial collisions.
func (o *Observation) slot(ctx context.Context, a, b int) *capEdge {
	for k := uint64(a*8192+b) * 2654435761; ; k++ {
		if !o.take(ctx, 1) {
			return nil
		}
		e := &o.audit.edges[(k^(k>>16))&32767]
		if e.from == e.to || e.from == a && e.to == b {
			return e
		}
	}
}

func (o *Observation) caps(ctx context.Context, m *topo.Mesh) bool {
	p := &o.output
	if p.nt != 2*o.n+2*(o.n+2*(o.loops-1)-2) || o.bottom == nil || o.top == nil || o.bottom == o.top {
		return false
	}
	for i, t := range m.Triangles {
		if !o.take(ctx, 2) {
			return false
		}
		p.triangles[i] = t
		if o.flip {
			t[1], t[2] = t[2], t[1]
		}
		if i < 2*o.n {
			a, b := 2*(i/2), 2*o.samples[i/2].next
			want := [3]int{a, b, b + 1}
			if i%2 != 0 {
				want = [3]int{a, b + 1, a + 1}
			}
			if t != want || m.Source[i] != o.samples[i/2].face {
				return false
			}
			continue
		}
		if i%2 != 0 {
			prior := m.Triangles[i-1]
			if o.flip {
				prior[1], prior[2] = prior[2], prior[1]
			}
			if t != ([3]int{prior[0] - 1, prior[2] - 1, prior[1] - 1}) || m.Source[i] != o.bottom {
				return false
			}
			continue
		}
		if m.Source[i] != o.top {
			return false
		}
		for j, q := range t {
			if q < 0 || q >= p.nv || q%2 != 1 {
				return false
			}
			t[j] = q / 2
		}
		a, b, c := t[0], t[1], t[2]
		if !o.take(ctx, 5) || sign(o.at(a), o.at(b), o.at(c), 0) != 1 ||
			sign(o.project(p.vertices[2*a]), o.project(p.vertices[2*b]), o.project(p.vertices[2*c]), 0) != 1 {
			return false
		}
		for j, u := range t {
			v := t[(j+1)%3]
			e := o.slot(ctx, u, v)
			if e == nil || e.from != e.to {
				return false
			}
			*e = capEdge{u, v, t[(j+2)%3]}
			o.audit.degree[u]++
		}
	}
	// Walk each vertex fan from its outgoing boundary edge to its
	// incoming boundary edge. All other incidences must pair in reverse.
	for a := range o.n {
		if !o.take(ctx, 1) {
			return false
		}
		b := o.samples[a].next
		reverse := o.slot(ctx, b, a)
		if reverse == nil || reverse.from != reverse.to || o.audit.degree[a] == 0 {
			return false
		}
		for k := range o.audit.degree[a] {
			if !o.take(ctx, 1) {
				return false
			}
			e := o.slot(ctx, a, b)
			if e == nil || e.from == e.to {
				return false
			}
			b = e.third
			if (o.samples[b].next == a) != (k+1 == o.audit.degree[a]) {
				return false
			}
		}
	}
	return true
}
