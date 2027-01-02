// Package heldmass reads the volume and centroid of a Boolean, a placement or a
// uniform scale from the readings its source bodies already state, where that is
// tighter than reading the result's own held mesh
// (agent-docs/evaluator-design.md §9 "Mass from the operands"), and the area of
// a Boolean, a placement or a uniform scale the same way ("Area from the operands").
package heldmass

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ErrDisagree reports two readings of one quantity whose intervals do not meet.
// One of them is wrong.
var ErrDisagree = errors.New("two readings of one body disagree")

// Reading is a volume and a centroid of one body.
type Reading struct {
	Volume   measurement.Measurement
	Centroid measurement.VecMeasurement
}

// Held is one closed oriented mesh.
type Held struct {
	Verts []r3.Vec
	Tris  [][3]int
	// Same, on a result, holds per facet the facet of the first Source with
	// equal corners in the same order, or -1. It is nil when unknown.
	Same []int32
}

// Source is an operand whose true volume the result keeps apart from what the
// operands share: the target of a Cut, or either operand of a Union.
type Source struct {
	Reading Reading
	Held    Held
}

// Boolean reads the true result C of a Cut or a Union from its held mesh.
//
// The volume of C is the volume of its Sources less the volume the operands
// share, and the held result's is the same sum over the held solids. The two
// shared volumes differ by at most near, the operands' error inside each other.
// So V(C) is the held result's volume plus, over the Sources, the true volume
// less the held one, within near, the Sources' own bounds and round, the volume
// the held result's rounding swept. First moments about any point obey the same
// sum, with every error volume at most reach from that point.
//
// box holds the true and held operands and result. ok is false when no
// finite reading follows.
func Boolean(ctx context.Context, sources []Source, result Held, near, round float64, box topo.Box) (Reading, bool, error) {
	if len(sources) == 0 {
		return whole(ctx, result, near, round, box)
	}
	budget := proofbound.NewWorkBudget(ctx)
	// The first Source's centroid is near the result's.
	about, ok := ratVec(sources[0].Reading.Centroid.Value)
	if !ok {
		return Reading{}, false, nil
	}
	volume, moment, err := change(budget, sources, result)
	if err != nil {
		return Reading{}, false, err
	}
	shift(moment, volume, about)
	slack := new(big.Rat).Add(proof.FloatRat(near), proof.FloatRat(round))
	momentSlack := new(big.Rat).Mul(slack, farthest(about, box.Lo, box.Hi))
	for _, s := range sources {
		v, dv := proof.FloatRat(s.Reading.Volume.Value.Base()), proof.FloatRat(s.Reading.Volume.Bound.Base())
		dc := proof.FloatRat(s.Reading.Centroid.Bound.Base())
		c, ok := ratVec(s.Reading.Centroid.Value)
		if v == nil || dv == nil || dc == nil || !ok {
			return Reading{}, false, nil
		}
		volume.Add(volume, v)
		slack.Add(slack, dv)
		var arm [3]*big.Rat
		for i := range arm {
			arm[i] = new(big.Rat).Sub(c[i], about[i])
			moment[i].Add(moment[i], new(big.Rat).Mul(v, arm[i]))
		}
		// The true moment is within dv·|arm| + (v + dv)·dc of v·arm.
		momentSlack.Add(momentSlack, new(big.Rat).Mul(dv, normUpper(arm)))
		momentSlack.Add(momentSlack, new(big.Rat).Mul(new(big.Rat).Add(v, dv), dc))
	}
	return read(volume, slack, moment, momentSlack, about)
}

// whole is Boolean for a result that keeps no Source: an Intersect.
func whole(ctx context.Context, result Held, near, round float64, box topo.Box) (Reading, bool, error) {
	return Changed(ctx, result, new(big.Rat), [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)},
		new(big.Rat).Add(proof.FloatRat(near), proof.FloatRat(round)), box)
}

// Changed reads the solid whose volume and first moment about the origin are
// exactly those of held plus dv and dm, within a further error volume of slack.
// box holds the error. ok is false when no finite reading follows.
func Changed(ctx context.Context, held Held, dv *big.Rat, dm [3]*big.Rat, slack *big.Rat, box topo.Box) (Reading, bool, error) {
	volume, moment, err := integrate(proofbound.NewWorkBudget(ctx), held)
	if err != nil {
		return Reading{}, false, err
	}
	volume.Add(volume, dv)
	for i := range moment {
		moment[i].Add(moment[i], dm[i])
	}
	if volume.Sign() <= 0 {
		return Reading{}, false, nil
	}
	var about [3]*big.Rat
	for i := range about {
		f, _ := new(big.Rat).Quo(moment[i], volume).Float64()
		if about[i] = proof.FloatRat(f); about[i] == nil {
			return Reading{}, false, nil
		}
	}
	shift(moment, volume, about)
	return read(volume, slack, moment, new(big.Rat).Mul(slack, farthest(about, box.Lo, box.Hi)), about)
}

// facet is a triangle by its corners, the least of them first.
type facet [3]r3.Vec

// facetKey is a facet's corners by their bits, for a map: two facets with a
// key have the same one exactly when their corners are equal.
type facetKey [9]uint64

// key is f's facetKey, and false for a facet with a NaN coordinate, which
// equals no facet. A negative zero takes the key of zero, which it equals.
func (f facet) key() (facetKey, bool) {
	var k facetKey
	for i, v := range f {
		for j, x := range [3]float64{v.X, v.Y, v.Z} {
			if x != x {
				return facetKey{}, false
			}
			k[3*i+j] = math.Float64bits(x + 0)
		}
	}
	return k, true
}

func facetOf(m Held, t [3]int) facet {
	f := facet{m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]]}
	less := func(a, b r3.Vec) bool {
		return a.X < b.X || a.X == b.X && (a.Y < b.Y || a.Y == b.Y && a.Z < b.Z)
	}
	switch {
	case less(f[1], f[0]) && !less(f[2], f[1]):
		return facet{f[1], f[2], f[0]}
	case less(f[2], f[0]):
		return facet{f[2], f[0], f[1]}
	}
	return f
}

// change is result's exact volume and first moment about the origin less those
// of every Source's mesh. Both are sums over oriented facets, so a facet that
// result keeps from a Source cancels, and only the others are integrated. Each
// facet read or integrated charges budget one step.
func change(budget *proofbound.WorkBudget, sources []Source, result Held) (*big.Rat, [3]*big.Rat, error) {
	// A result facet that Same pairs with a facet of the first Source cancels
	// against that facet; the pairing is one to one once each Source facet
	// is taken once.
	var taken []bool
	same := func(i int) bool { return false }
	if len(sources) > 0 && len(result.Same) == len(result.Tris) {
		taken = make([]bool, len(sources[0].Held.Tris))
		paired := make([]bool, len(result.Tris))
		for i, o := range result.Same {
			if o >= 0 && int(o) < len(taken) && !taken[o] {
				taken[o], paired[i] = true, true
			}
		}
		same = func(i int) bool { return paired[i] }
	}
	count := make(map[facetKey]int, len(result.Tris))
	for i, t := range result.Tris {
		if err := budget.Step(); err != nil {
			return nil, [3]*big.Rat{}, err
		}
		if same(i) {
			continue
		}
		if key, ok := facetOf(result, t).key(); ok {
			count[key]++
		}
	}
	// The facets that do not cancel are marked first, so each mesh of them is allocated once at its size.
	var gone, added Held
	put := func(m *Held, f facet) {
		n := len(m.Verts)
		m.Verts, m.Tris = append(m.Verts, f[:]...), append(m.Tris, [3]int{n, n + 1, n + 2})
	}
	room := func(m *Held, marks []bool) {
		n := 0
		for _, marked := range marks {
			if marked {
				n++
			}
		}
		m.Verts, m.Tris = make([]r3.Vec, 0, 3*n), make([][3]int, 0, n)
	}
	total := 0
	for _, s := range sources {
		total += len(s.Held.Tris)
	}
	left := make([]bool, total)
	at := 0
	for si, s := range sources {
		for ti, t := range s.Held.Tris {
			if err := budget.Step(); err != nil {
				return nil, [3]*big.Rat{}, err
			}
			if si != 0 || taken == nil || !taken[ti] {
				if key, ok := facetOf(s.Held, t).key(); ok && count[key] > 0 {
					count[key]--
				} else {
					left[at] = true
				}
			}
			at++
		}
	}
	room(&gone, left)
	at = 0
	for _, s := range sources {
		for _, t := range s.Held.Tris {
			if left[at] {
				put(&gone, facetOf(s.Held, t))
			}
			at++
		}
	}
	fresh := make([]bool, len(result.Tris))
	for i, t := range result.Tris {
		if err := budget.Step(); err != nil {
			return nil, [3]*big.Rat{}, err
		}
		if same(i) {
			continue
		}
		if key, ok := facetOf(result, t).key(); ok && count[key] > 0 {
			count[key]--
			fresh[i] = true
		}
	}
	room(&added, fresh)
	for i, t := range result.Tris {
		if fresh[i] {
			put(&added, facetOf(result, t))
		}
	}
	volume, moment, err := integrate(budget, added)
	if err != nil {
		return nil, [3]*big.Rat{}, err
	}
	v, m, err := integrate(budget, gone)
	if err != nil {
		return nil, [3]*big.Rat{}, err
	}
	for i := range moment {
		moment[i].Sub(moment[i], m[i])
	}
	return volume.Sub(volume, v), moment, nil
}

// read rounds a volume and a first moment about a point, each with its slack,
// to a Reading.
func read(volume, slack *big.Rat, moment [3]*big.Rat, momentSlack *big.Rat, about [3]*big.Rat) (Reading, bool, error) {
	floor := new(big.Rat).Sub(volume, slack)
	if floor.Sign() <= 0 {
		return Reading{}, false, nil
	}
	var arm, at [3]*big.Rat
	for i := range arm {
		arm[i] = new(big.Rat).Quo(moment[i], volume)
		at[i] = new(big.Rat).Add(about[i], arm[i])
	}
	// |M/V − m/v| is at most (dM + |m/v|·dV) over the least V.
	miss := new(big.Rat).Mul(normUpper(arm), slack)
	miss.Add(miss, momentSlack).Quo(miss, floor)
	v, _ := volume.Float64()
	dv := proofbound.AbsSumUpper(proofbound.RatFloatUp(slack), proofbound.RatAbsDiff(volume, v))
	c, dc, ok := roundPoint(at, proofbound.RatFloatUp(miss))
	if !ok || proofbound.IsNonFinite(v) || proofbound.IsNonFinite(dv) {
		return Reading{}, false, nil
	}
	return newReading(v, dv, c, dc), true, nil
}

// gain is the most of its present size a bound may keep when a reading replaces
// another. Two readings of one body state values up to both bounds apart, so
// moving to one that is no tighter in effect would make the change between a body
// and the next one built from it look larger than it is.
const gain = 63.0 / 64

// Tighter replaces the volume and the centroid of body, each on its own, by r's
// where r's bound is smaller by the factor gain. Two intervals of one quantity that do not meet are
// ErrDisagree, and body is left unchanged.
func Tighter(body *topo.Body, r Reading) error {
	v, held := r.Volume, body.Volume
	gap := new(big.Rat).Sub(proof.FloatRat(v.Value.Base()), proof.FloatRat(held.Value.Base()))
	if gap.Abs(gap).Cmp(sum(v.Bound.Base(), held.Bound.Base())) > 0 {
		return fmt.Errorf("%w: %w: the volume", decaderr.ErrUnsupported, ErrDisagree)
	}
	c, own := r.Centroid, body.Centroid
	apart := sum(c.Bound.Base(), own.Bound.Base())
	if d := proof.DvDot(proofbound.HeldDelta(c.Value, own.Value), proofbound.HeldDelta(c.Value, own.Value)); d.Rat().Cmp(apart.Mul(apart, apart)) > 0 {
		return fmt.Errorf("%w: %w: the centroid", decaderr.ErrUnsupported, ErrDisagree)
	}
	if v.Bound.Base() < gain*held.Bound.Base() {
		body.Volume = v
	}
	if c.Bound.Base() < gain*own.Bound.Base() {
		body.Centroid = c
	}
	return nil
}

// Inside is Tighter for a reading r that corrects the value body states. It takes the volume only where r's interval
// lies within wide of the stated value, and the centroid only where r's ball lies inside the stated one.
func Inside(body *topo.Body, r Reading, wide float64) {
	v, held := r.Volume, body.Volume
	move := new(big.Rat).Sub(proof.FloatRat(v.Value.Base()), proof.FloatRat(held.Value.Base()))
	move.Abs(move).Add(move, proof.FloatRat(v.Bound.Base()))
	if v.Bound.Base() < gain*held.Bound.Base() && move.Cmp(proof.FloatRat(wide)) <= 0 {
		body.Volume = v
	}
	c, own := r.Centroid, body.Centroid
	away := proofbound.AbsSumUpper(proofbound.DvLenUpper(proofbound.HeldDelta(c.Value, own.Value)), c.Bound.Base())
	if c.Bound.Base() < gain*own.Bound.Base() && away <= own.Bound.Base() {
		body.Centroid = c
	}
}

// TighterArea replaces the surface area of body by area where area's bound is smaller by the factor gain. Two intervals
// that do not meet are ErrDisagree, and body is left unchanged.
func TighterArea(body *topo.Body, area measurement.Measurement) error {
	gap := new(big.Rat).Sub(proof.FloatRat(area.Value.Base()), proof.FloatRat(body.Area.Value.Base()))
	if gap.Abs(gap).Cmp(sum(area.Bound.Base(), body.Area.Bound.Base())) > 0 {
		return fmt.Errorf("%w: %w: the surface area", decaderr.ErrUnsupported, ErrDisagree)
	}
	if area.Bound.Base() < gain*body.Area.Bound.Base() {
		body.Area = area
	}
	return nil
}

// PublishArea makes area the one body publishes in place of its own (topo.Body.ReadArea), where area's bound is smaller
// by the factor gain, in proportion to its value too, and the two intervals meet. body's own area stays what every later
// operation and every other verdict reads.
func PublishArea(body *topo.Body, area measurement.Measurement) {
	v, b := area.Value.Base(), area.Bound.Base()
	own, ownBound := body.Area.Value.Base(), body.Area.Bound.Base()
	gap := new(big.Rat).Sub(proof.FloatRat(v), proof.FloatRat(own))
	if gap.Abs(gap).Cmp(sum(b, ownBound)) > 0 || !(b < gain*ownBound) || !(b/v < gain*(ownBound/own)) {
		return
	}
	body.ReadArea = &area
}

// MappedArea gives body, the image of source under a map that scales an area by a factor within stretch of 1, the
// surface area source states, where that is tighter than body's own.
func MappedArea(body, source *topo.Body, stretch float64) error {
	at := proofbound.BoundedStretch(proofbound.BoundedScalar{Value: source.Area.Value.Base(), Bound: source.Area.Bound.Base()}, stretch)
	if proofbound.IsNonFinite(at.Value) || proofbound.IsNonFinite(at.Bound) {
		return nil
	}
	return TighterArea(body, measurement.Measurement{Value: units.SquareMillimeters(at.Value),
		Exactness: measurement.ExactnessOf(at.Bound), Bound: units.SquareMillimeters(at.Bound)})
}

func sum(a, b float64) *big.Rat {
	return new(big.Rat).Add(proof.FloatRat(a), proof.FloatRat(b))
}

// integrate is the exact volume and first moment about the origin of the signed
// tetrahedra from the origin to each facet of m. For a closed mesh they are the
// solid's. Each vertex charges budget one step and each facet two.
//
// A float corner is a dyadic number, so the sums run in dyadic arithmetic
// (proof.FloatDeterminant, proof.DyAcc) and turn rational once. A corner that
// is not finite panics once it has charged its step (proof.XptOf).
func integrate(budget *proofbound.WorkBudget, m Held) (*big.Rat, [3]*big.Rat, error) {
	for _, v := range m.Verts {
		if err := budget.Step(); err != nil {
			return nil, [3]*big.Rat{}, err
		}
		if !(math.Abs(v.X) <= math.MaxFloat64 && math.Abs(v.Y) <= math.MaxFloat64 && math.Abs(v.Z) <= math.MaxFloat64) {
			// A corner that is not finite has no exact value: the lift panics.
			_ = proof.XptOf(v)
		}
	}
	var volume proof.DyAcc
	var moments [3]proof.DyAcc
	for _, t := range m.Tris {
		// One step for the facet's volume and one for its moment.
		if _, err := budget.StepN(2); err != nil {
			return nil, [3]*big.Rat{}, err
		}
		a, b, c := m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]]
		det := proof.FloatDeterminant(a, b, c)
		if det.IsZero() {
			continue
		}
		volume.Add(det)
		da, db, dc := proof.DyVec(a), proof.DyVec(b), proof.DyVec(c)
		for axis := range 3 {
			moments[axis].AddProduct(det, proof.DyAdd(proof.DyAdd(da[axis], db[axis]), dc[axis]))
		}
	}
	var moment [3]*big.Rat
	for i := range moment {
		moment[i] = moments[i].Rat()
		moment[i].Mul(moment[i], big.NewRat(1, 24))
	}
	v := volume.Rat()
	return v.Mul(v, big.NewRat(1, 6)), moment, nil
}

// shift moves a first moment of volume from the origin to about.
func shift(moment [3]*big.Rat, volume *big.Rat, about [3]*big.Rat) {
	for i := range moment {
		moment[i].Sub(moment[i], new(big.Rat).Mul(volume, about[i]))
	}
}

// farthest bounds the distance from p to any point of the box from lo to hi.
func farthest(p [3]*big.Rat, lo, hi r3.Vec) *big.Rat {
	a, _ := ratVec(lo)
	b, _ := ratVec(hi)
	var arm [3]*big.Rat
	for i := range arm {
		down, up := new(big.Rat).Sub(p[i], a[i]), new(big.Rat).Sub(b[i], p[i])
		if arm[i] = down.Abs(down); up.Abs(up).Cmp(down) > 0 {
			arm[i] = up
		}
	}
	return normUpper(arm)
}

// normUpper bounds the length of v from above.
func normUpper(v [3]*big.Rat) *big.Rat {
	var up [3]float64
	for i, q := range v {
		up[i] = proofbound.RatFloatUp(new(big.Rat).Abs(q))
	}
	return proof.FloatRat(proofbound.DvLenUpper(proof.DyVec(r3.NewVec(up[0], up[1], up[2]))))
}

func ratVec(v r3.Vec) ([3]*big.Rat, bool) {
	out := [3]*big.Rat{proof.FloatRat(v.X), proof.FloatRat(v.Y), proof.FloatRat(v.Z)}
	return out, out[0] != nil && out[1] != nil && out[2] != nil
}

// roundPoint rounds p to floats and adds the gap to bound.
func roundPoint(p [3]*big.Rat, bound float64) (r3.Vec, float64, bool) {
	var f [3]float64
	gap := 0.0
	for i, q := range p {
		f[i], _ = q.Float64()
		gap = max(gap, proofbound.RatAbsDiff(q, f[i]))
	}
	v := r3.NewVec(f[0], f[1], f[2])
	bound = proofbound.AbsSumUpper(bound, proofbound.Radius3D(gap))
	return v, bound, proofbound.FiniteVec(v) && !proofbound.IsNonFinite(bound)
}

// Mapped reads the image of a body under p -> linear*p + move from the body's own
// reading. The image denotes that exact map of the body's true set, so its volume is
// |det linear| times the source's and its centroid the image of the source's.
// stretch bounds the factor linear scales a length by. ok is false when no
// finite reading follows.
func Mapped(source Reading, linear [3][3]*big.Rat, move [3]*big.Rat, stretch float64) (Reading, bool, error) {
	v, dv := proof.FloatRat(source.Volume.Value.Base()), proof.FloatRat(source.Volume.Bound.Base())
	c, ok := ratVec(source.Centroid.Value)
	if v == nil || dv == nil || !ok {
		return Reading{}, false, nil
	}
	det := massmoment.Determinant(linear)
	det.Abs(det)
	volume, slack := v.Mul(v, det), dv.Mul(dv, det)
	var at [3]*big.Rat
	for i := range at {
		at[i] = new(big.Rat).Set(move[i])
		for j := range c {
			at[i].Add(at[i], new(big.Rat).Mul(linear[i][j], c[j]))
		}
	}
	f, _ := volume.Float64()
	df := proofbound.AbsSumUpper(proofbound.RatFloatUp(slack), proofbound.RatAbsDiff(volume, f))
	p, dp, ok := roundPoint(at, proofbound.ProductUpper(source.Centroid.Bound.Base(), stretch))
	if !ok || proofbound.IsNonFinite(f) || proofbound.IsNonFinite(df) {
		return Reading{}, false, nil
	}
	return newReading(f, df, p, dp), true, nil
}

func newReading(v, dv float64, c r3.Vec, dc float64) Reading {
	return Reading{
		Volume: measurement.Measurement{Value: units.CubicMillimeters(v), Exactness: measurement.ExactnessOf(dv),
			Bound: units.CubicMillimeters(dv)},
		Centroid: measurement.VecMeasurement{Value: c, Exactness: measurement.ExactnessOf(dc), Bound: units.Millimeters(dc)},
	}
}

// Of is the reading body states.
func Of(body *topo.Body) Reading { return Reading{Volume: body.Volume, Centroid: body.Centroid} }

// ScaledFrom gives body, the image of source scaled by s about anchor, the volume,
// centroid and surface area source states, carried through the exact map, where
// they are tighter than the image's own mesh gives. An area grows by s².
func ScaledFrom(body, source *topo.Body, anchor r3.Vec, s float64) error {
	factor := proof.FloatRat(s)
	move, ok := ratVec(anchor)
	if factor == nil || !ok {
		return nil
	}
	var linear [3][3]*big.Rat
	for i := range linear {
		for j := range linear[i] {
			linear[i][j] = new(big.Rat)
		}
		linear[i][i].Set(factor)
		move[i].Sub(move[i], new(big.Rat).Mul(factor, move[i]))
	}
	square := new(big.Rat).Mul(factor, factor)
	area := new(big.Rat).Mul(proof.FloatRat(source.Area.Value.Base()), square)
	at, _ := area.Float64()
	bound := proofbound.AbsSumUpper(proofbound.RatAbsDiff(area, at),
		proofbound.RatFloatUp(square.Mul(square, proof.FloatRat(source.Area.Bound.Base()))))
	if !proofbound.IsNonFinite(at) && !proofbound.IsNonFinite(bound) {
		if err := TighterArea(body, measurement.Measurement{Value: units.SquareMillimeters(at),
			Exactness: measurement.ExactnessOf(bound), Bound: units.SquareMillimeters(bound)}); err != nil {
			return err
		}
	}
	r, ok, err := Mapped(Of(source), linear, move, s)
	if err != nil || !ok {
		return err
	}
	return Tighter(body, r)
}
