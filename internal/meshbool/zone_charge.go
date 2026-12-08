package meshbool

import (
	"math"
	"math/big"
	"sort"

	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// This file routes the charge of the result near a crossing of two circle intervals (agent-docs/flush-contact-design.md
// §4.4.1, "The charge"): it selects the kept facets near each zone, refuses a zone that charges a facet off the carrier
// plane, and hands the planar ones to the corner certificate (zone_corner.go).

// zoneCharge is one crossing's zone and the exact plane the two carrier faces lie in.
type zoneCharge struct {
	*flushface.Zone
	plane exactPlane
}

// zoneBoxSlack is how many floats a kept corner's rounded position may differ from its exact one, in each direction.
const zoneBoxSlack = 2

// chargeZones raises the bounds of the kept facets near each zone. A zone whose charged facets are not all planar
// refuses (refuseBandZone); the planar ones must pass the corner certificate (chargeCorner). Both read only the exact
// kept corners.
func chargeZones(zones []*zoneCharge, kept []KeptFacet) error {
	boxes := make([][2]r3.Vec, len(kept))
	for i := range kept {
		boxes[i] = keptBox(kept[i])
	}
	claimed := make([]int, len(kept))
	for zi, z := range zones {
		var charged []int
		for i := range kept {
			if boxesMeet(boxes[i], z.Box) {
				charged = append(charged, i)
			}
		}
		if err := refuseBandZone(z, kept, charged); err != nil {
			return err
		}
		for _, i := range charged {
			if claimed[i] != 0 {
				return ErrUnclassifiableContact(`two flush crossings charge one result triangle`)
			}
			claimed[i] = zi + 1
		}
		if err := z.chargeCorner(kept, boxes, charged); err != nil {
			return err
		}
	}
	return nil
}

// refuseBandZone is the stand-in for the band charge of agent-docs/flush-contact-design.md §4.4.1 ("The band near the
// corner"): a crossing whose zone charges a kept facet that is not in the carrier plane, a band or a wall meeting the
// outline, refuses the pair as it was refused before the rule existed. The band charge replaces this function.
func refuseBandZone(z *zoneCharge, kept []KeptFacet, charged []int) error {
	for _, i := range charged {
		if !z.plane.holdsX(kept[i].V[:]...) {
			return ErrUnclassifiableContact(`a flush crossing's zone charges a facet off the carrier plane`)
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

// sidePieces splits side k of f at every vertex of verts that lies exactly inside it, in order from corner k.
func sidePieces(f KeptFacet, k int, verts map[string]proof.Xpt) []sidePiece {
	a, b := f.V[k], f.V[(k+1)%3]
	ka, kb := keyOfKept(f, k), keyOfKept(f, (k+1)%3)
	pa, pb := xptRat(a), xptRat(b)
	d := ratSub(pb, pa)
	type onSide struct {
		key string
		at  proof.Xpt
		t   *big.Rat
	}
	var inner []onSide
	for key, v := range verts {
		if key == ka || key == kb {
			continue
		}
		w := ratSub(xptRat(v), pa)
		if !ratIsZero(ratCross(d, w)) {
			continue
		}
		if t := ratDot(d, w); t.Sign() > 0 && t.Cmp(ratDot(d, d)) < 0 {
			inner = append(inner, onSide{key, v, t})
		}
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
func keptBox(f KeptFacet) [2]r3.Vec {
	inf := math.Inf(1)
	lo, hi := r3.Vec{X: inf, Y: inf, Z: inf}, r3.Vec{X: -inf, Y: -inf, Z: -inf}
	for _, p := range f.V {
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
