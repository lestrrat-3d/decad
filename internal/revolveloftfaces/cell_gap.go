package revolveloftfaces

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/loftface"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

type (
	iv  = intervaljet.Interval
	iv3 = [3]iv
)

// cellGap is what parts one wall cell of a LoftFaces body from its two held
// triangles (agent-docs/loft-face-sections-design.md "Cell bounds").
type cellGap struct {
	// region bounds the volume between the fitted and the polygonal solid at the cell, and wall how far the area
	// of the true wall is from that of the two held triangles. part bounds the same of any part of the wall and the
	// part of the triangles at equal parameters, which wall does not.
	region, wall, part float64
	// leave bounds how far the true end curves leave the cell's held ring chords.
	leave float64
}

// capCell is a cap map over the source box of one wall cell.
type capCell struct {
	du, dv iv3 // the map's partial derivatives
	at     iv3 // the map's value
	normal iv3 // du × dv
	lip    float64
	ok     bool
}

// ivMap is a cap map with each coefficient in an interval.
type ivMap struct {
	constant, q0, qu, qv iv3
	g0, gu, gv           iv
}

func ratIv(q *big.Rat) iv { return iv{Lo: proofbound.RatFloatDown(q), Hi: proofbound.RatFloatUp(q)} }

func ratIv3(v loftface.RatVec) iv3 { return iv3{ratIv(v[0]), ratIv(v[1]), ratIv(v[2])} }

func newIvMap(m loftface.Map) ivMap {
	return ivMap{constant: ratIv3(m.Constant), q0: ratIv3(m.Q0), qu: ratIv3(m.QU), qv: ratIv3(m.QV),
		g0: ratIv(m.G0), gu: ratIv(m.GU), gv: ratIv(m.GV)}
}

// over reads the map over the box u × v. With F = Q/G its derivative along u is (QU − F·GU)/G.
func (m ivMap) over(u, v iv) capCell {
	g := m.g0.Add(m.gu.Mul(u)).Add(m.gv.Mul(v))
	if !(g.Lo > 0) {
		return capCell{}
	}
	var c capCell
	for k := range 3 {
		f, ok := m.q0[k].Add(m.qu[k].Mul(u)).Add(m.qv[k].Mul(v)).Div(g)
		if !ok {
			return capCell{}
		}
		c.at[k] = m.constant[k].Add(f)
		if c.du[k], ok = m.qu[k].Sub(f.Mul(m.gu)).Div(g); !ok {
			return capCell{}
		}
		if c.dv[k], ok = m.qv[k].Sub(f.Mul(m.gv)).Div(g); !ok {
			return capCell{}
		}
	}
	c.normal = intervaljet.Cross3V(c.du, c.dv)
	// The largest stretch squared is the larger eigenvalue of the derivative's Gram matrix.
	x, y, z := intervaljet.Dot3V(c.du, c.du), intervaljet.Dot3V(c.dv, c.dv), intervaljet.Dot3V(c.du, c.dv)
	half := intervaljet.Point(0.5)
	root, ok := x.Sub(y).Mul(half).Sq().Add(z.Sq()).Sqrt()
	if !ok {
		return capCell{}
	}
	c.lip = intervaljet.Up(math.Sqrt(x.Add(y).Mul(half).Add(root).Hi))
	c.ok = !proofbound.IsNonFinite(c.lip)
	return c
}

func vecIv(v r3.Vec) iv3 {
	return iv3{intervaljet.Point(v.X), intervaljet.Point(v.Y), intervaljet.Point(v.Z)}
}

func subIv(a, b iv3) iv3 { return iv3{a[0].Sub(b[0]), a[1].Sub(b[1]), a[2].Sub(b[2])} }

func addIv(a, b iv3) iv3 { return iv3{a[0].Add(b[0]), a[1].Add(b[1]), a[2].Add(b[2])} }

func normIv(v iv3) float64 {
	return proofbound.DvLenUpper(proofbound.HeldDelta(r3.NewVec(v[0].Abs(), v[1].Abs(), v[2].Abs()), r3.Vec{}))
}

// cellBox is the source box of the cell from a to b, whose curve lies within
// sag of the chord at equal parameters.
func cellBox(a, b sectionrecord.Point2, sag float64) (iv, iv) {
	return iv{Lo: intervaljet.Down(min(a.U, b.U) - sag), Hi: intervaljet.Up(max(a.U, b.U) + sag)},
		iv{Lo: intervaljet.Down(min(a.V, b.V) - sag), Hi: intervaljet.Up(max(a.V, b.V) + sag)}
}

// regionVolume bounds the volume of the image of a part of the source region of
// area sliver that lies in the cell's box. The Jacobian of the ruled map at t is
// ((1−t)·lo.du + t·hi.du) × ((1−t)·lo.dv + t·hi.dv) · (hi − lo), a quadratic in t
// with the three Bernstein coefficients below, so no value of it exceeds the
// largest of them.
func regionVolume(lo, hi *capCell, sliver float64) float64 {
	if sliver == 0 {
		return 0
	}
	d := subIv(hi.at, lo.at)
	mixed := addIv(intervaljet.Cross3V(lo.du, hi.dv), intervaljet.Cross3V(hi.du, lo.dv))
	jac := max(intervaljet.Dot3V(lo.normal, d).Abs(), 0.5*intervaljet.Dot3V(mixed, d).Abs(), intervaljet.Dot3V(hi.normal, d).Abs())
	return proofbound.ProductUpper(sliver, jac)
}

// wallCell is the corners of one cell, v on the lower ring and w on the upper
// one, and what the source states of its curve. The held diagonal runs from vLo
// to wHi.
type wallCell struct {
	vLo, vHi, wLo, wHi r3.Vec
	// step is the source chord and turn bounds, in each source coordinate, how far the curve's velocity leaves it.
	step [2]iv
	turn float64
	// sliver is the source area between the curve and its chord, and round how far a held corner may lie from the
	// true end of the curve it stands for.
	sliver, round float64
}

// areaGap bounds how far the area of the true wall is from that of the two held
// triangles (vLo, wHi, wLo) and (vLo, vHi, wHi): whole for all of it, and part
// for any part of it against the triangles at equal parameters. ok is false where the wall may
// turn too far from the cell's mean normal.
//
// Write Y(s,t) for the bilinear patch on the corners and X for the true wall,
// ruled between the images x0 and x1 of the source curve. With E = vHi−vLo,
// F = wLo−vLo and D = wHi−wLo−E, the normal N = Ys × Yt = (E + tD) × (F + sD)
// is affine in s and in t. Its mean is N(½,½), and the held triangles have the
// normals N(1,0) and N(0,1), whose mean is the same. Let n be the unit vector
// along it.
//
// For a vector M with M·n > 0, |M| − M·n is between 0 and |M⊥|²/(2·M·n). So the
// held area is ∫N·n plus at most the mean of that over N(1,0) and N(0,1), and
// the true area is ∫(Xs × Xt)·n plus at most its greatest value over the wall.
//
// The integral of Xs × Xt is the vector area of the patch, which depends on its
// border alone. Both patches have straight sides, and the border of X differs
// from that of Y along the two curves. There it gains the vector area between
// curve and chord, the integral of the cap map's normal over the same part of
// the source region for both caps, once with each sign. So the two integrals
// differ along n by at most sliver·sup|(lo.normal − hi.normal)·n|. The corners
// are off the curves' ends by at most round, which moves a diagonal by twice
// that; the same charge holds the strip where two segments meet.
//
// On a part the integral of Xs × Xt − N no longer depends on the cell's border
// alone. There the two area densities are compared at each (s,t). Along n they
// differ by at most |Xs × Xt − N| plus what N differs from its triangle's own
// value, and N runs between its four corner values. The cell has unit area in
// (s,t), so the greatest difference bounds every part.
func (c *wallCell) areaGap(lo, hi *capCell) (whole, part float64, ok bool) {
	if proofbound.IsNonFinite(c.turn) {
		return 0, 0, false
	}
	e, f := subIv(vecIv(c.vHi), vecIv(c.vLo)), subIv(vecIv(c.wLo), vecIv(c.vLo))
	eTop, fEnd := subIv(vecIv(c.wHi), vecIv(c.wLo)), subIv(vecIv(c.wHi), vecIv(c.vHi))
	corner := [4]iv3{intervaljet.Cross3V(e, fEnd), intervaljet.Cross3V(eTop, f), intervaljet.Cross3V(e, f), intervaljet.Cross3V(eTop, fEnd)}
	mean := addIv(corner[0], corner[1]) // twice N(½,½)
	length, ok := intervaljet.Dot3V(mean, mean).Sqrt()
	if !ok || !(length.Lo > 0) {
		return 0, 0, false
	}
	along := math.Inf(1)
	var side [4]float64
	var height iv // N·n over the corners
	for k, n := range corner {
		a, ok := intervaljet.Dot3V(n, mean).Div(length)
		if !ok {
			return 0, 0, false
		}
		if k == 0 {
			height = a
		}
		height = iv{Lo: min(height.Lo, a.Lo), Hi: max(height.Hi, a.Hi)}
		along = min(along, a.Lo)
		side[k] = intervaljet.Up(normIv(intervaljet.Cross3V(n, mean)) / length.Lo)
	}
	edge, rule := max(normIv(e), normIv(eTop)), max(normIv(f), normIv(fEnd))
	// The velocity of each image curve is its map's derivative times the source's.
	turned := 0.0
	wide := iv{Lo: -c.turn, Hi: c.turn}
	du, dv := c.step[0].Add(wide), c.step[1].Add(wide)
	leave := 0.0
	for k, m := range [2]*capCell{lo, hi} {
		held := [2]iv3{e, eTop}[k]
		var off iv3
		for i := range off {
			off[i] = m.du[i].Mul(du).Add(m.dv[i].Mul(dv)).Sub(held[i])
		}
		by := normIv(off)
		turned = max(turned, by)
		// The curve meets the chord's ends within round, so half the cell's width of that is the most it leaves it.
		leave = proofbound.AbsSumUpper(leave, 0.5*by, c.round)
	}
	rest := proofbound.AbsSumUpper(proofbound.ProductUpper(turned, proofbound.AbsSumUpper(rule, leave)), proofbound.ProductUpper(edge, leave))
	if along = intervaljet.Down(along - rest); !(along > 0) {
		return 0, 0, false
	}
	excess := func(side float64) float64 {
		return intervaljet.Up(proofbound.ProductUpper(side, side) / intervaljet.Down(2*along))
	}
	gap := max(excess(max(side[0], side[1])), excess(proofbound.AbsSumUpper(max(side[0], side[1], side[2], side[3]), rest)))
	shift, ok := intervaljet.Dot3V(subIv(lo.normal, hi.normal), mean).Div(length)
	if !ok {
		return 0, 0, false
	}
	corners := proofbound.ProductUpper(8*c.round, proofbound.AbsSumUpper(edge, rule, c.round))
	whole = proofbound.AbsSumUpper(gap, proofbound.ProductUpper(c.sliver, shift.Abs()), corners)
	return whole, proofbound.AbsSumUpper(gap, intervaljet.Up(height.Hi-height.Lo), rest, corners), true
}

// cellGaps is every wall cell's gap, band by band, with what parts the two end caps and what has no place.
type cellGaps struct {
	cells []cellGap // n to a band
	caps  float64   // how far the area of the two true end caps is from that of their held triangles
	rest  float64   // region volume that lies at no one cell
}

// cellEnds is the two stations of wall cell j of a band, the one the cell's
// diagonal leaves on the lower ring first. The facets of a cell are split from
// that station, and a source walked the other way starts from j+1.
func cellEnds(tris [][3]int, band, j, n int) (int, int) {
	jn := (j + 1) % n
	if tris[2*(band*n+j)][0] == band*n+jn {
		return jn, j
	}
	return j, jn
}

// readCellGaps reads the gaps of every cell. ok is false for a source that
// states no cell figures and for a map with no finite reading.
func readCellGaps(sections []BoundsSection, tris [][3]int, source *facetedrecord.PointSectionRecord, maps []loftface.Map,
	proofs []facetedrecord.LoftFaceCapBounds, jacobianSum float64) (cellGaps, bool) {
	n, g := len(source.SourceStation), source.Gaps
	if len(g.Sliver) != n || len(g.Sag) != n || len(g.Turn) != n {
		return cellGaps{}, false
	}
	caps := make([]capCell, n*len(sections))
	for i, m := range maps {
		im := newIvMap(m)
		for j := range n {
			u, v := cellBox(source.SourceStation[j], source.SourceStation[(j+1)%n], g.Sag[j])
			if caps[i*n+j] = im.over(u, v); !caps[i*n+j].ok {
				return cellGaps{}, false
			}
		}
	}
	out := cellGaps{cells: make([]cellGap, n*(len(sections)-1)), rest: proofbound.ProductUpper(g.Tube, jacobianSum)}
	for i := range len(sections) - 1 {
		for j := range n {
			from, to := cellEnds(tris, i, j, n)
			lo, hi := &caps[i*n+j], &caps[(i+1)*n+j]
			a, b := source.SourceStation[from], source.SourceStation[to]
			c := wallCell{vLo: sections[i].Ring[from], vHi: sections[i].Ring[to], wLo: sections[i+1].Ring[from], wHi: sections[i+1].Ring[to],
				step: [2]iv{intervaljet.Point(b.U).Sub(intervaljet.Point(a.U)), intervaljet.Point(b.V).Sub(intervaljet.Point(a.V))},
				turn: g.Turn[j], sliver: g.Sliver[j],
				round: proofbound.AbsSumUpper(max(proofs[i].StationRound, proofs[i+1].StationRound), proofbound.ProductUpper(max(lo.lip, hi.lip), g.Round))}
			cell := cellGap{region: regionVolume(lo, hi, c.sliver), wall: math.Inf(1), part: math.Inf(1),
				leave: max(capLeave(&proofs[i], lo, j, g.Sag[j]), capLeave(&proofs[i+1], hi, j, g.Sag[j]))}
			if wall, part, ok := c.areaGap(lo, hi); ok {
				cell.wall, cell.part = wall, part
			}
			out.cells[i*n+j] = cell
		}
	}
	for _, i := range [2]int{0, len(sections) - 1} {
		for j := range n {
			out.caps = proofbound.AbsSumUpper(out.caps, proofbound.ProductUpper(g.Sliver[j], normIv(caps[i*n+j].normal)))
		}
		out.caps = proofbound.AbsSumUpper(out.caps, proofbound.ProductUpper(g.Tube, proofbound.ProductUpper(maps[i].Stretch, maps[i].Stretch)))
	}
	return out, true
}

// capLeave bounds how far the image of the cell's curve lies from the held ring
// chord: the curve is within sag of its own chord, whose image is the ring chord
// walked at another speed.
func capLeave(p *facetedrecord.LoftFaceCapBounds, c *capCell, j int, sag float64) float64 {
	return proofbound.AbsSumUpper(min(p.SourceDeparture[j], proofbound.ProductUpper(c.lip, sag)), p.ProjectiveDeparture[j], p.StationRound)
}
