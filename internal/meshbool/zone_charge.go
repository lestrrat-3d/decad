package meshbool

import (
	"math"
	"math/big"
	"sort"

	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file routes the charge of the result near a crossing of two circle intervals (agent-docs/flush-contact-design.md
// §4.4.1, "Routing"): it selects the kept facets near each zone and hands the planar ones to the corner certificate
// (zone_corner.go) and the others to the band certificate (zone_band.go).

// zoneCharge is one crossing's zone, the exact plane the two carrier faces lie in, and what the band certificate reads
// of each carrier face's operand.
type zoneCharge struct {
	*flushface.Zone
	plane exactPlane
	bands [2]bandSide
}

// zoneBoxSlack is how many floats a kept corner's rounded position may differ from its exact one, in each direction.
const zoneBoxSlack = 2

// chargeZones raises the bounds of the kept facets near each zone. The planar ones must pass the corner certificate
// (chargeCorner), the others the band certificate (chargeBand). Both read only the exact kept corners.
func chargeZones(zones []*zoneCharge, kept []KeptFacet) error {
	if len(zones) == 0 {
		return nil
	}
	boxes := make([][2]r3.Vec, len(kept))
	for i := range kept {
		boxes[i] = keptBox(kept[i])
	}
	claimed := make([]int, len(kept))
	for zi, z := range zones {
		var planar, band []int
		for i := range kept {
			if !boxesMeet(boxes[i], z.Box) || !keptMeets(kept[i], z.Box) {
				continue
			}
			if claimed[i] != 0 {
				return ErrUnclassifiableContact(`two flush crossings charge one result triangle`)
			}
			claimed[i] = zi + 1
			if z.plane.holdsX(kept[i].V[:]...) {
				planar = append(planar, i)
			} else {
				band = append(band, i)
			}
		}
		if len(planar) == 0 {
			return ErrUnclassifiableContact(`a flush crossing has no result triangle`)
		}
		fr, err := z.frame()
		if err != nil {
			return err
		}
		if err := z.chargeCorner(fr, kept, boxes, planar); err != nil {
			return err
		}
		if len(band) > 0 {
			if err := z.chargeBand(fr, kept, boxes, planar, band); err != nil {
				return err
			}
		}
	}
	return nil
}

// atCrossing reports whether the exact point p is the held crossing.
func (z *zoneCharge) atCrossing(p proof.Xpt) bool {
	at := xptRat(p)
	for i := range at {
		if at[i].Cmp(z.XH[i]) != 0 {
			return false
		}
	}
	return true
}

// onSegment reports whether the exact point p lies on the held segment e: collinear and between its ends.
func onSegment(p [3]*big.Rat, e [2]r3.Vec) bool {
	// A point of the segment lies in its box: rounded down it stays at or below the box's top, rounded up at or above
	// its bottom.
	for i, ends := range [3][2]float64{{e[0].X, e[1].X}, {e[0].Y, e[1].Y}, {e[0].Z, e[1].Z}} {
		if proofbound.RatFloatDown(p[i]) > max(ends[0], ends[1]) || proofbound.RatFloatUp(p[i]) < min(ends[0], ends[1]) {
			return false
		}
	}
	a, b := ratVec(e[0]), ratVec(e[1])
	d, w := ratSub(b, a), ratSub(p, a)
	if !ratIsZero(ratCross(d, w)) {
		return false
	}
	t := ratDot(d, w)
	return t.Sign() >= 0 && t.Cmp(ratDot(d, d)) <= 0
}

func xptRat(p proof.Xpt) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).SetFrac(p.X, p.W), new(big.Rat).SetFrac(p.Y, p.W), new(big.Rat).SetFrac(p.Z, p.W)}
}

// holdsX reports whether every exact point lies in the plane.
func (p *exactPlane) holdsX(pts ...proof.Xpt) bool {
	for _, x := range pts {
		if ratDot(p.n, ratSub(xptRat(x), p.o)).Sign() != 0 {
			return false
		}
	}
	return true
}

func keyOfKept(f KeptFacet, k int) string {
	if f.Keys[k] != "" {
		return f.Keys[k]
	}
	return f.V[k].Key()
}

// sidePiece is a part of one side of a kept triangle: the side, or the stretch between two of the vertices that lie
// on it.
type sidePiece struct {
	a, b   string
	pa, pb proof.Xpt
}

func (p sidePiece) key() [2]string {
	if p.b < p.a {
		return [2]string{p.b, p.a}
	}
	return [2]string{p.a, p.b}
}

// zoneVerts holds the corners of a zone's facets by key, each with the box of its rounded position, so a side reads
// exactly only the vertices whose boxes meet its own.
type zoneVerts struct {
	at   map[string]proof.Xpt
	list []zoneVert
}

type zoneVert struct {
	key string
	at  proof.Xpt
	box [2]r3.Vec
}

func newZoneVerts() *zoneVerts { return &zoneVerts{at: map[string]proof.Xpt{}} }

// add records corner key at the exact point at, once.
func (vs *zoneVerts) add(key string, at proof.Xpt) {
	if _, ok := vs.at[key]; ok {
		return
	}
	vs.at[key] = at
	vs.list = append(vs.list, zoneVert{key: key, at: at, box: roundedBox(at)})
}

// sidePieces splits side k of f at every vertex of verts that lies exactly inside it, in order from corner k. A vertex
// inside the side lies in the side's exact box, so its rounded box meets the side's: only those vertices are read
// exactly.
func sidePieces(f KeptFacet, k int, verts *zoneVerts) []sidePiece {
	a, b := f.V[k], f.V[(k+1)%3]
	ka, kb := keyOfKept(f, k), keyOfKept(f, (k+1)%3)
	box := roundedBox(a, b)
	// The side's direction d and each offset w = v − a stay homogeneous integers over positive weights, so v lies on
	// the side's line when d × w is zero, and inside the side when 0 < d·w < d·d, with d·w = n/(d.W·w.W) and
	// d·d = m/d.W²: then 0 < n and n·d.W < m·w.W.
	var d proof.Xpt
	var dd *big.Int
	type onSide struct {
		key string
		at  proof.Xpt
		t   *big.Rat
	}
	var inner []onSide
	for _, zv := range verts.list {
		key, v := zv.key, zv.at
		if key == ka || key == kb || !boxesMeet(box, zv.box) {
			continue
		}
		if dd == nil {
			d = proof.Xsub(b, a)
			dd = proof.XdotNum(d, d)
		}
		w := proof.Xsub(v, a)
		c := proof.XhpCross(proof.Xhp(d), proof.Xhp(w))
		if c.X.Sign() != 0 || c.Y.Sign() != 0 || c.Z.Sign() != 0 {
			continue
		}
		n := proof.XdotNum(d, w)
		if n.Sign() <= 0 || new(big.Int).Mul(n, d.W).Cmp(new(big.Int).Mul(dd, w.W)) >= 0 {
			continue
		}
		inner = append(inner, onSide{key, v, new(big.Rat).SetFrac(n, new(big.Int).Mul(d.W, w.W))})
	}
	sort.Slice(inner, func(i, j int) bool { return inner[i].t.Cmp(inner[j].t) < 0 })
	out := make([]sidePiece, 0, len(inner)+1)
	from, fromKey := a, ka
	for _, v := range inner {
		out = append(out, sidePiece{fromKey, v.key, from, v.at})
		from, fromKey = v.at, v.key
	}
	return append(out, sidePiece{fromKey, kb, from, b})
}

// keptBox is the box of a kept facet's rounded corners, widened by zoneBoxSlack floats each way.
func keptBox(f KeptFacet) [2]r3.Vec { return roundedBox(f.V[:]...) }

// roundedBox is the box of the points' rounded positions, widened by zoneBoxSlack floats each way, so it holds the
// exact points.
func roundedBox(pts ...proof.Xpt) [2]r3.Vec {
	inf := math.Inf(1)
	lo, hi := r3.Vec{X: inf, Y: inf, Z: inf}, r3.Vec{X: -inf, Y: -inf, Z: -inf}
	for _, p := range pts {
		v := p.Vec()
		lo = r3.Vec{X: min(lo.X, v.X), Y: min(lo.Y, v.Y), Z: min(lo.Z, v.Z)}
		hi = r3.Vec{X: max(hi.X, v.X), Y: max(hi.Y, v.Y), Z: max(hi.Z, v.Z)}
	}
	step := func(x, to float64) float64 {
		for range zoneBoxSlack {
			x = math.Nextafter(x, to)
		}
		return x
	}
	return [2]r3.Vec{
		{X: step(lo.X, -inf), Y: step(lo.Y, -inf), Z: step(lo.Z, -inf)},
		{X: step(hi.X, inf), Y: step(hi.Y, inf), Z: step(hi.Z, inf)},
	}
}

// boxesMeet reports whether two boxes share a point, or may.
// keptMeets reports whether the kept facet may meet the box: false only when an axis separates them exactly, the box
// axes having been read by its box already. The other axes are the facet's normal and the cross products of its sides
// with the box axes.
func keptMeets(f KeptFacet, box [2]r3.Vec) bool {
	var v [3][3]*big.Rat
	for k := range 3 {
		v[k] = xptRat(f.V[k])
	}
	lo, hi := ratVec(box[0]), ratVec(box[1])
	half := big.NewRat(1, 2)
	var c, e [3]*big.Rat
	for i := range 3 {
		c[i] = new(big.Rat).Mul(new(big.Rat).Add(lo[i], hi[i]), half)
		e[i] = new(big.Rat).Mul(new(big.Rat).Sub(hi[i], lo[i]), half)
	}
	separates := func(a [3]*big.Rat) bool {
		if isZero(a) {
			return false
		}
		var pmin, pmax *big.Rat
		for k := range 3 {
			p := ratDot(ratSub(v[k], c), a)
			if pmin == nil || p.Cmp(pmin) < 0 {
				pmin = p
			}
			if pmax == nil || p.Cmp(pmax) > 0 {
				pmax = p
			}
		}
		r := new(big.Rat)
		for i := range 3 {
			r.Add(r, new(big.Rat).Mul(e[i], new(big.Rat).Abs(a[i])))
		}
		return pmin.Cmp(r) > 0 || pmax.Cmp(new(big.Rat).Neg(r)) < 0
	}
	sides := [3][3]*big.Rat{ratSub(v[1], v[0]), ratSub(v[2], v[1]), ratSub(v[0], v[2])}
	if separates(ratCross(sides[0], sides[1])) {
		return false
	}
	for _, side := range sides {
		for i := range 3 {
			var axis [3]*big.Rat
			for j := range 3 {
				axis[j] = new(big.Rat)
			}
			axis[i].SetInt64(1)
			if separates(ratCross(side, axis)) {
				return false
			}
		}
	}
	return true
}

func boxesMeet(a, b [2]r3.Vec) bool {
	return !(a[0].X > b[1].X || b[0].X > a[1].X || a[0].Y > b[1].Y || b[0].Y > a[1].Y ||
		a[0].Z > b[1].Z || b[0].Z > a[1].Z)
}

func joinBoxes(a, b [2]r3.Vec) [2]r3.Vec {
	return [2]r3.Vec{
		{X: min(a[0].X, b[0].X), Y: min(a[0].Y, b[0].Y), Z: min(a[0].Z, b[0].Z)},
		{X: max(a[1].X, b[1].X), Y: max(a[1].Y, b[1].Y), Z: max(a[1].Z, b[1].Z)},
	}
}
