package meshthick

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// A ray between two facing surfaces measures a wall only where a ball spans it (agent-docs/mesh-wall-survey-design.md
// W1c). Faces 8 mm apart over a strip 1 mm wide hold no ball that touches both, and the wall rule finds none there.

// contactSlack is the angle in radians by which a contact may pass the allowance, for the float rounding of the ball's
// centre and of the contact.
const contactSlack = 1e-9

// spans reports whether a ball spans the ray of length d from p, on triangle skip, along the unit inward direction m.
// It does where the ball as wide as the ray, which touches both its ends, holds no triangle deeper than slack. A wall
// drafted within the allowance holds no ball that wide, so failing that it does where the largest ball in the mesh that
// touches skip at p also touches the mesh within allowance of opposite to p. A contact within slack of touching counts.
func (t *Tree) spans(budget *proofbound.WorkBudget, p, m r3.Vec, skip int, d, allowance, slack float64) (bool, error) {
	radius := d / 2
	center := p.Add(m.Scale(radius))
	hollow := true
	err := t.within(budget, p, m, &radius, 0, func(i int) bool {
		if i != skip {
			a, b, c := t.corners(i)
			hollow = closestOn(center, a, b, c).Sub(center).Len() >= radius-slack
		}
		return !hollow
	})
	if err != nil || hollow {
		return hollow, err
	}
	err = t.within(budget, p, m, &radius, 0, func(i int) bool {
		if i != skip {
			a, b, c := t.corners(i)
			center := p.Add(m.Scale(radius))
			if closestOn(center, a, b, c).Sub(center).Len() < radius {
				radius = tangentRadius(p, m, a, b, c, radius)
			}
		}
		return false
	})
	if err != nil {
		return false, err
	}
	// No first touch is solved with a triangle through p itself, which the ball at p cuts where p is on a sharp edge, so
	// the ball found is read against every triangle once more.
	found, cut := false, false
	center = p.Add(m.Scale(radius))
	err = t.within(budget, p, m, &radius, slack, func(i int) bool {
		if i != skip {
			a, b, c := t.corners(i)
			to := closestOn(center, a, b, c).Sub(center)
			length := to.Len()
			cut = length < radius-slack
			found = found || length <= radius+slack && math.Atan2(to.Cross(m).Len(), to.Dot(m)) <= allowance+contactSlack
		}
		return cut
	})
	return found && !cut, err
}

func (t *Tree) corners(i int) (r3.Vec, r3.Vec, r3.Vec) {
	tri := t.tris[i]
	return t.verts[tri[0]], t.verts[tri[1]], t.verts[tri[2]]
}

// within calls visit for each triangle whose box comes within slack of the ball of *radius at p + *radius·m, until
// visit returns true. visit may shrink *radius: each smaller ball lies inside the larger one, so no box is missed.
func (t *Tree) within(budget *proofbound.WorkBudget, p, m r3.Vec, radius *float64, slack float64, visit func(int) bool) error {
	var held [64]int
	stack := append(held[:0], 0)
	for len(stack) > 0 {
		if err := budget.Step(); err != nil {
			return err
		}
		n := &t.nodes[stack[len(stack)-1]]
		stack = stack[:len(stack)-1]
		center := p.Add(m.Scale(*radius))
		near := r3.Vec{
			X: min(max(center.X, n.box.lo.X), n.box.hi.X),
			Y: min(max(center.Y, n.box.lo.Y), n.box.hi.Y),
			Z: min(max(center.Z, n.box.lo.Z), n.box.hi.Z),
		}
		if near.Sub(center).Len() > *radius+slack {
			continue
		}
		if n.left >= 0 {
			stack = append(stack, n.left, n.right)
			continue
		}
		for _, i := range t.order[n.first:n.end] {
			if err := budget.Step(); err != nil {
				return err
			}
			if visit(i) {
				return nil
			}
		}
	}
	return nil
}

// tangentRadius returns the least radius below limit at which the ball of that radius at p + radius·m touches the
// triangle, or limit where there is none. The first touch is on the triangle's plane, on an edge's line or at a
// corner, and each such touch is solved in closed form.
func tangentRadius(p, m, a, b, c r3.Vec, limit float64) float64 {
	best := limit
	corners := [3]r3.Vec{a, b, c}
	if n, ok := b.Sub(a).Cross(c.Sub(a)).Normalize(); ok {
		s, k := p.Sub(a).Dot(n), m.Dot(n)
		for _, r := range [2]float64{s / (1 - k), -s / (1 + k)} {
			if !(r > 0 && r < best) {
				continue
			}
			center := p.Add(m.Scale(r))
			foot := center.Sub(n.Scale(center.Sub(a).Dot(n)))
			inside := true
			for j, from := range corners {
				inside = inside && corners[(j+1)%3].Sub(from).Cross(foot.Sub(from)).Dot(n) >= 0
			}
			if inside {
				best = r
			}
		}
	}
	for j, from := range corners {
		edge := corners[(j+1)%3].Sub(from)
		w := p.Sub(from)
		if h := -w.Dot(m); h > 0 { // the corner
			if r := w.Dot(w) / (2 * h); r < best {
				best = r
			}
		}
		e, ok := edge.Normalize()
		if !ok {
			continue
		}
		// |w + r·m|² − ((w + r·m)·e)² = r², that is A·r² − 2B·r − C = 0.
		along := m.Dot(e)
		qa := along * along
		qb := w.Dot(m) - w.Dot(e)*along
		qc := w.Cross(e).Dot(w.Cross(e))
		denom := math.Sqrt(qb*qb+qa*qc) - qb
		if !(denom > 0) {
			continue
		}
		r := qc / denom
		if !(r > 0 && r < best) {
			continue
		}
		if at := w.Add(m.Scale(r)).Dot(e); at >= 0 && at <= edge.Len() {
			best = r
		}
	}
	return best
}

// closestOn returns the point of triangle abc nearest to p.
func closestOn(p, a, b, c r3.Vec) r3.Vec {
	ab, ac, ap := b.Sub(a), c.Sub(a), p.Sub(a)
	d1, d2 := ab.Dot(ap), ac.Dot(ap)
	if d1 <= 0 && d2 <= 0 {
		return a
	}
	bp := p.Sub(b)
	d3, d4 := ab.Dot(bp), ac.Dot(bp)
	if d3 >= 0 && d4 <= d3 {
		return b
	}
	vc := d1*d4 - d3*d2
	if vc <= 0 && d1 >= 0 && d3 <= 0 {
		return a.Add(ab.Scale(d1 / (d1 - d3)))
	}
	cp := p.Sub(c)
	d5, d6 := ab.Dot(cp), ac.Dot(cp)
	if d6 >= 0 && d5 <= d6 {
		return c
	}
	vb := d5*d2 - d1*d6
	if vb <= 0 && d2 >= 0 && d6 <= 0 {
		return a.Add(ac.Scale(d2 / (d2 - d6)))
	}
	va := d3*d6 - d5*d4
	if va <= 0 && d4-d3 >= 0 && d5-d6 >= 0 {
		return b.Add(c.Sub(b).Scale((d4 - d3) / ((d4 - d3) + (d5 - d6))))
	}
	sum := va + vb + vc
	return a.Add(ab.Scale(vb / sum)).Add(ac.Scale(vc / sum))
}
