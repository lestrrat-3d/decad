package survey2d

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// diskContact is an element a disk is read as touching. touched is false where the
// element lies off the rim by more than TouchTol.
type diskContact struct {
	elem    SurveyElem
	dir     DirArc
	touched bool
}

// contactGap is a contact read exactly from a disk's held centre: one of the element's
// points lies along (u, v), no farther than far. u is nil where the element is as near
// in every direction of a range. round is set where the point lies on a circle or is
// a junction vertex.
type contactGap struct {
	far, u, v *big.Rat
	round     *roundContact
}

// roundContact is a contact with the circle about (x, y), a vertex being one of radius
// zero. angle is the held direction from there to the disk's centre.
type roundContact struct {
	x, y, radius, slack *big.Rat
	inside              bool // the disk lies inside the circle
	angle               float64
}

// spanUpper is an upper end of the diameter of a wall that a spanning pair of c's
// contacts proves, or nil where no pair the disk touches spans. No rounded distance
// takes part in it, so a pair exactly as wide as the disk gives that width.
//
// Two points at distances a and b from one centre stand at most a+b apart, and that
// sum is the diameter of a disk through both where they lie opposite each other. A
// pair that is not exactly opposite widens that disk by a square of a−b. An element
// that cuts into the disk elsewhere is left to the disks of its own pairs: it stands
// nearer to one of this pair than the other does.
func (k *WallKernel) spanUpper(c DiskCand, contacts []diskContact, wedge bool) *big.Rat {
	x, y := proofarith.FloatRat(c.X), proofarith.FloatRat(c.Y)
	if x == nil || y == nil {
		return nil
	}
	gaps := make([]*contactGap, len(contacts))
	for i, t := range contacts {
		if !t.touched {
			continue
		}
		gaps[i] = k.contactGap(t.elem, c, x, y)
	}
	var least *big.Rat
	take := func(upper *big.Rat) {
		if upper != nil && (least == nil || upper.Cmp(least) < 0) {
			least = upper
		}
	}
	if wedge {
		take(k.wedgeUpper(y))
	}
	need := k.spanNeed()
	for i := range contacts {
		for j := i; j < len(contacts); j++ {
			a, b := contacts[i], contacts[j]
			if gaps[i] != nil && gaps[j] != nil && opposed(a.dir, b.dir, need) {
				take(pairUpper(gaps[i], gaps[j]))
			}
		}
	}
	return least
}

// pairUpper is spanUpper for one pair of contacts.
func pairUpper(a, b *contactGap) *big.Rat {
	sum := new(big.Rat).Add(a.far, b.far)
	if direct := roundUpper(a.round, b.round); direct != nil && direct.Cmp(sum) < 0 {
		return direct
	}
	if sum.Sign() <= 0 || exactlyOpposite(a, b) {
		return sum
	}
	// The disk through both points under the angle t they are seen at has the
	// diameter √(sum² + (a−b)²·cot²(t/2)) at most, and cot ≤ 1: the draft
	// allowance is below a right angle.
	diff := new(big.Rat).Sub(a.far, b.far)
	return diff.Add(sum, diff.Quo(diff.Mul(diff, diff), sum))
}

// roundUpper is the width between two circles along the line through their centres,
// or nil where the disk's centre does not lie on that line or one of the circles has
// no contact there. It does not read the disk's centre, whose own rounding would keep
// a ring or a web between two holes from reading exactly. Neither contact is changed:
// a contact is read again for every other pair it is in.
func roundUpper(a, b *roundContact) *big.Rat {
	if a == nil || b == nil || (a.inside && b.inside) {
		return nil
	}
	if b.inside {
		a, b = b, a
	}
	lo, hi := sqrtBounds(squaredNorm(new(big.Rat).Sub(a.x, b.x), new(big.Rat).Sub(a.y, b.y)))
	width := new(big.Rat).Add(a.slack, b.slack)
	width.Sub(width, b.radius)
	apart := AngDist(a.angle, b.angle)
	if a.inside {
		// The disk lies between a circle and another one inside it.
		if hi.Sign() != 0 && apart > SurvAngTol {
			return nil
		}
		width.Add(width, a.radius)
		return width.Sub(width, lo)
	}
	if math.Pi-apart > SurvAngTol {
		return nil
	}
	width.Sub(width, a.radius)
	return width.Add(width, hi)
}

// vertexContact is the round contact with the vertex (px, py).
func vertexContact(c DiskCand, px, py float64) *roundContact {
	return &roundContact{
		x: proofarith.FloatRat(px), y: proofarith.FloatRat(py),
		radius: new(big.Rat), slack: new(big.Rat),
		angle: math.Atan2(c.Y-py, c.X-px),
	}
}

// arcContact is the round contact with an arc, or nil where the held angle lies too
// near an end of the walked range to prove that the arc reaches it.
func arcContact(e SurveyElem, angle float64, inside bool) *roundContact {
	const margin = 10 * SurvAngTol
	lo, hi := e.ArcRange()
	if off := Mod2pi(angle - lo); !e.Closed && !(off > margin && off < hi-lo-margin) {
		return nil
	}
	return &roundContact{
		x: proofarith.FloatRat(e.Qx), y: proofarith.FloatRat(e.Qy),
		radius: proofarith.FloatRat(e.Rr), slack: proofarith.FloatRat(e.RrBound),
		inside: inside, angle: angle,
	}
}

// wedgeUpper is spanUpper for the two caps of a partial revolve, both as far from
// the centre as its height times the wedge's sine.
func (k *WallKernel) wedgeUpper(y *big.Rat) *big.Rat {
	sine, bound := proofarith.FloatRat(k.WedgeS.Value), proofarith.FloatRat(k.WedgeS.Bound)
	if sine == nil || bound == nil {
		return nil
	}
	room := new(big.Rat).Add(sine, bound)
	room.Mul(room, y)
	return room.Mul(room, big.NewRat(2, 1))
}

// exactlyOpposite reports that the two contact points lie on one line through the
// centre, one on each side.
func exactlyOpposite(a, b *contactGap) bool {
	if a.u == nil || b.u == nil {
		return false
	}
	cross := new(big.Rat).Sub(new(big.Rat).Mul(a.u, b.v), new(big.Rat).Mul(a.v, b.u))
	dot := new(big.Rat).Add(new(big.Rat).Mul(a.u, b.u), new(big.Rat).Mul(a.v, b.v))
	return cross.Sign() == 0 && dot.Sign() < 0
}

// contactGap reads e from the centre of c, (x, y) exactly, or gives nil where the
// element has no exact point to read.
func (k *WallKernel) contactGap(e SurveyElem, c DiskCand, x, y *big.Rat) *contactGap {
	if e.Kind == SurveyLine {
		return lineGap(e, c, x, y)
	}
	qx, qy := proofarith.FloatRat(e.Qx), proofarith.FloatRat(e.Qy)
	radius, slack := proofarith.FloatRat(e.Rr), proofarith.FloatRat(e.RrBound)
	if qx == nil || qy == nil || radius == nil || slack == nil {
		return nil
	}
	cx, cy := c.X-e.Qx, c.Y-e.Qy
	u, v := new(big.Rat).Sub(qx, x), new(big.Rat).Sub(qy, y)
	lo, hi := sqrtBounds(squaredNorm(u, v))
	if math.Hypot(cx, cy) <= SurvTiny*k.Scale {
		// Every point of the walked range is a contact, the far ones too.
		return &contactGap{far: hi.Add(hi, slack.Add(slack, radius))}
	}
	angle := math.Atan2(cy, cx)
	if !e.ArcContains(angle) {
		return k.arcEndGap(e, c, x, y)
	}
	// The nearest point lies on the line through both centres.
	switch {
	case lo.Cmp(radius) >= 0:
		return &contactGap{far: hi.Add(hi, slack.Sub(slack, radius)), u: u, v: v, round: arcContact(e, angle, false)}
	case hi.Cmp(radius) <= 0:
		return &contactGap{far: radius.Add(radius, slack.Sub(slack, lo)), u: u.Neg(u), v: v.Neg(v), round: arcContact(e, angle, true)}
	}
	return nil // the centre may lie on the arc
}

// lineGap is contactGap for a segment, which is read as its held ends state it.
func lineGap(e SurveyElem, c DiskCand, x, y *big.Rat) *contactGap {
	ax, ay := proofarith.FloatRat(e.Ax), proofarith.FloatRat(e.Ay)
	bx, by := proofarith.FloatRat(e.Bx), proofarith.FloatRat(e.By)
	if ax == nil || ay == nil || bx == nil || by == nil {
		return nil
	}
	ex, ey := bx.Sub(bx, ax), by.Sub(by, ay)
	u, v := ax.Sub(ax, x), ay.Sub(ay, y)
	length := squaredNorm(ex, ey)
	if length.Sign() == 0 {
		return nil
	}
	// The foot lies at the parameter t = −(u, v)·e / |e|² of the segment.
	t := new(big.Rat).Add(new(big.Rat).Mul(u, ex), new(big.Rat).Mul(v, ey))
	t.Quo(t.Neg(t), length)
	var end *roundContact
	if t.Sign() <= 0 {
		t.SetInt64(0)
		end = vertexContact(c, e.Ax, e.Ay)
	} else if one := big.NewRat(1, 1); t.Cmp(one) >= 0 {
		t.Set(one)
		end = vertexContact(c, e.Bx, e.By)
	}
	u.Add(u, ex.Mul(ex, t))
	v.Add(v, ey.Mul(ey, t))
	_, far := sqrtBounds(squaredNorm(u, v))
	return &contactGap{far: far, u: u, v: v, round: end}
}

// arcEndGap reads the nearer end of an arc from the recorded junction vertex it
// stands on. The end its angle gives is only a held value.
func (k *WallKernel) arcEndGap(e SurveyElem, c DiskCand, x, y *big.Rat) *contactGap {
	var out *contactGap
	lo, hi := e.ArcRange()
	for _, th := range []float64{lo, hi} {
		ex, ey := e.Qx+e.Rr*math.Cos(th), e.Qy+e.Rr*math.Sin(th)
		near, at := k.Tol, -1
		for i, p := range k.Verts {
			if d := math.Hypot(p[0]-ex, p[1]-ey); d <= near {
				near, at = d, i
			}
		}
		if at < 0 {
			return nil
		}
		vx, vy := proofarith.FloatRat(k.Verts[at][0]), proofarith.FloatRat(k.Verts[at][1])
		if vx == nil || vy == nil {
			return nil
		}
		u, v := vx.Sub(vx, x), vy.Sub(vy, y)
		_, far := sqrtBounds(squaredNorm(u, v))
		if out == nil || far.Cmp(out.far) < 0 {
			out = &contactGap{far: far, u: u, v: v, round: vertexContact(c, k.Verts[at][0], k.Verts[at][1])}
		}
	}
	return out
}

func squaredNorm(u, v *big.Rat) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(u, u), new(big.Rat).Mul(v, v))
}

// sqrtBounds encloses √q for q ≥ 0, with both ends equal where the root is a
// rational number. The enclosure is 2⁻⁹⁶ wide over q's denominator.
func sqrtBounds(q *big.Rat) (*big.Rat, *big.Rat) {
	const shift = 96
	// √(n/d) = √(n·d·4^shift) / (d·2^shift)
	n := new(big.Int).Mul(q.Num(), q.Denom())
	n.Lsh(n, 2*shift)
	den := new(big.Int).Lsh(q.Denom(), shift)
	root := new(big.Int).Sqrt(n)
	lo := new(big.Rat).SetFrac(root, den)
	if new(big.Int).Mul(root, root).Cmp(n) == 0 {
		return lo, new(big.Rat).Set(lo)
	}
	return lo, new(big.Rat).SetFrac(new(big.Int).Add(root, big.NewInt(1)), den)
}
