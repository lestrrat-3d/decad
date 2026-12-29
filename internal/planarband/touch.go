package planarband

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/pair/planar"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// Static reports whether ctx answers one static query (WithStaticTouch).
func Static(ctx context.Context) bool {
	static, _ := ctx.Value(staticTouchKey{}).(bool)
	return static
}

// staticTouchKey marks a context whose reports answer one static query.
type staticTouchKey struct{}

// WithStaticTouch marks ctx as a static contact query, whose held touch may
// take the narrower axis band of multibody-dynamics-design.md §10.4. A sweep
// reads its pair reports without the mark and keeps the 2δ band.
func WithStaticTouch(ctx context.Context) context.Context {
	return context.WithValue(ctx, staticTouchKey{}, true)
}

// touchWidth is the band width of a held touch. With d = dA + dB it is 2d,
// unless ctx is a static query and some signed coordinate axis n separates the
// two bodies near their touch (axisExcess, tried with each body in turn): then
// it is the smaller of d + s, s the least excess found, and 2·max(dA, dB).
func (p *bandPair) touchWidth(ctx context.Context, budget *proofbound.WorkBudget) (proofarith.Dyadic, error) {
	d := proofarith.DyAdd(p.deltaA, p.deltaB)
	whole := proofarith.DyAdd(d, d)
	if static, _ := ctx.Value(staticTouchKey{}).(bool); !static {
		return whole, nil
	}
	var best proofarith.Dyadic
	found := false
	for _, order := range [2][2]*planar.PlanarSolid{{p.a, p.b}, {p.b, p.a}} {
		s, ok, err := axisExcess(budget, order[0], order[1], d)
		if err != nil {
			return proofarith.Dyadic{}, err
		}
		if ok && (!found || proofarith.DyCmp(s, best) < 0) {
			best, found = s, true
		}
	}
	if !found {
		return whole, nil
	}
	larger := p.deltaA
	if proofarith.DyCmp(p.deltaB, larger) > 0 {
		larger = p.deltaB
	}
	width, narrow := proofarith.DyAdd(larger, larger), proofarith.DyAdd(d, best)
	if proofarith.DyCmp(narrow, width) < 0 {
		width = narrow
	}
	return width, nil
}

// axisExcess looks for a signed coordinate axis n along which b stands clear
// of a near their held touch. With m the least n·v over b, s is how far the
// triangles of a whose boxes meet b's box grown by 3d rise past m, or zero. An
// axis passes when s < d and b reaches past m + s; the least passing s is
// returned.
//
// The claim that s + d then bounds a held touch reads only the whole-body
// displacements (d their sum). No boundary of a lies in the grown box above
// m + s, and b has interior points there, which the touch puts outside a, so
// that whole region is outside a. A point x inside both true bodies has
// n·x ≤ m + s + dA, so x − (d + s + ε)·n is below m − dB, outside the true b,
// and x + (d + s + ε)·n stays farther than dA inside that region, outside the
// true a. Both true boundaries are therefore within d + s of x.
func axisExcess(budget *proofbound.WorkBudget, a, b *planar.PlanarSolid,
	d proofarith.Dyadic) (proofarith.Dyadic, bool, error) {
	var none proofarith.Dyadic
	var lo, hi proofarith.DyV3
	for i, tri := range b.Tris {
		if err := budget.Step(); err != nil {
			return none, false, err
		}
		tlo, thi := triangleBox(b, tri)
		if i == 0 {
			lo, hi = tlo, thi
			continue
		}
		widenBox(&lo, &hi, tlo, thi)
	}
	if len(b.Tris) == 0 {
		return none, false, nil
	}
	grow := proofarith.DyAdd(d, proofarith.DyAdd(d, d))
	var glo, ghi proofarith.DyV3
	for axis := range 3 {
		glo[axis], ghi[axis] = proofarith.DySubScalar(lo[axis], grow), proofarith.DyAdd(hi[axis], grow)
	}
	var nlo, nhi proofarith.DyV3
	near := false
	for _, tri := range a.Tris {
		if err := budget.Step(); err != nil {
			return none, false, err
		}
		tlo, thi := triangleBox(a, tri)
		if !boxesMeet(tlo, thi, glo, ghi) {
			continue
		}
		if !near {
			nlo, nhi, near = tlo, thi, true
			continue
		}
		widenBox(&nlo, &nhi, tlo, thi)
	}
	if !near {
		return none, false, nil
	}
	var best proofarith.Dyadic
	found := false
	for axis := range 3 {
		extent := proofarith.DySubScalar(hi[axis], lo[axis])
		// n = +axis, then n = −axis.
		for _, s := range [2]proofarith.Dyadic{
			proofarith.DySubScalar(nhi[axis], lo[axis]), proofarith.DySubScalar(hi[axis], nlo[axis]),
		} {
			if s.Sign() < 0 {
				s = proofarith.DyZero()
			}
			if proofarith.DyCmp(s, d) >= 0 || proofarith.DyCmp(extent, s) <= 0 {
				continue
			}
			if !found || proofarith.DyCmp(s, best) < 0 {
				best, found = s, true
			}
		}
	}
	return best, found, nil
}

// triangleBox is the exact box of one triangle of s.
func triangleBox(s *planar.PlanarSolid, tri [3]int) (proofarith.DyV3, proofarith.DyV3) {
	lo, hi := s.Verts[tri[0]], s.Verts[tri[0]]
	for _, i := range tri[1:] {
		widenBox(&lo, &hi, s.Verts[i], s.Verts[i])
	}
	return lo, hi
}

// widenBox widens [lo, hi] to hold [olo, ohi].
func widenBox(lo, hi *proofarith.DyV3, olo, ohi proofarith.DyV3) {
	for axis := range 3 {
		lo[axis], hi[axis] = proofarith.DyMin(lo[axis], olo[axis]), proofarith.DyMax(hi[axis], ohi[axis])
	}
}

// boxesMeet reports whether two closed boxes share a point.
func boxesMeet(alo, ahi, blo, bhi proofarith.DyV3) bool {
	for axis := range 3 {
		if proofarith.DyCmp(ahi[axis], blo[axis]) < 0 || proofarith.DyCmp(bhi[axis], alo[axis]) < 0 {
			return false
		}
	}
	return true
}
