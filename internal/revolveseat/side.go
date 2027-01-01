package revolveseat

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// A turned part in a side wall of a prism is proven in a box of its own inside the prism, whose sweep is the part's axis
// (agent-docs/coplanar-contact-design.md §29.6 "Parts in a side wall").

// footprint is the box of a part in a side wall, seen in the prism's section. The axis runs along the section's U for turn 1
// and along its V for turn 2.
type footprint struct {
	turn int
	// along is the box's extent beside the axis, and deep that along the axis. An end of deep that open names lies on a wall
	// that the part opens. The other end lies past the tool.
	along, deep [2]float64
	open        [2]bool
	// whole and reach are the extents of the whole tool beside the axis and along it.
	whole, reach [2]*big.Rat
}

// across returns p's coordinates beside the axis and along it.
func (f footprint) across(p point) (beside, axial *big.Rat) {
	if f.turn == 1 {
		return p.v, p.u
	}
	return p.u, p.v
}

// at is the inverse of across.
func (f footprint) at(beside, axial *big.Rat) point {
	if f.turn == 1 {
		return point{u: axial, v: beside}
	}
	return point{u: beside, v: axial}
}

// covers proves that the tool meets the prism of section profile in its box alone, and names the walls that the box's open ends
// lie on. The closed box lies in the section and touches no other wall. Beyond an open end the whole tool's extent holds no
// point of any wall, so it holds none of the prism.
func (f footprint) covers(profile momentinput.Profile) ([2]string, bool) {
	var names [2]string
	in := [2][2]*big.Rat{{ratOf(f.along[0]), ratOf(f.along[1])}, {ratOf(f.deep[0]), ratOf(f.deep[1])}}
	for l, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		for s, seg := range loop.Segments {
			k, ok := readCarrier(seg)
			if !ok {
				return names, false
			}
			end, opens := f.wall(k, in)
			if opens {
				if names[end] != "" {
					return names, false
				}
				names[end] = fmt.Sprintf("side(%d,%d)", l, s)
			} else if !f.misses(k, in, [2]bool{}) {
				return names, false
			}
			for end, open := range f.open {
				out := [2][2]*big.Rat{f.whole, {f.reach[0], in[1][0]}}
				if end == 1 {
					out[1] = [2]*big.Rat{in[1][1], f.reach[1]}
				}
				if open && out[1][0].Cmp(out[1][1]) < 0 && !f.misses(k, out, [2]bool{end == 1, end == 0}) {
					return names, false
				}
			}
		}
	}
	for end, open := range f.open {
		if open != (names[end] != "") {
			return names, false
		}
	}
	// No wall enters the box, so one disc inside it tells for the whole box.
	middle := func(e [2]*big.Rat) (mid, quarter *big.Rat) {
		size := new(big.Rat).Sub(e[1], e[0])
		return new(big.Rat).Add(e[0], new(big.Rat).Quo(size, big.NewRat(2, 1))), new(big.Rat).Quo(size, big.NewRat(4, 1))
	}
	beside, reach := middle(in[0])
	axial, short := middle(in[1])
	if short.Cmp(reach) < 0 {
		reach = short
	}
	return names, holds(profile, f.at(beside, axial), reach)
}

// wall reports the open end of the box in that lies on the straight wall k, strictly between k's own ends.
func (f footprint) wall(k carrier, in [2][2]*big.Rat) (int, bool) {
	if k.arc {
		return 0, false
	}
	from, level := f.across(k.a)
	to, other := f.across(k.b)
	from, to = order(from, to)
	if level.Cmp(other) != 0 || from.Cmp(in[0][0]) >= 0 || to.Cmp(in[0][1]) <= 0 {
		return 0, false
	}
	for end, open := range f.open {
		if open && level.Cmp(in[1][end]) == 0 {
			return end, true
		}
	}
	return 0, false
}

// misses proves that no point of k lies in the rectangle in, whose first extent is beside the axis and whose second is along
// it. An end of the second that free names does not belong to the rectangle.
func (f footprint) misses(k carrier, in [2][2]*big.Rat, free [2]bool) bool {
	low, high := k.box()
	b0, a0 := f.across(low)
	b1, a1 := f.across(high)
	under, over := a1.Cmp(in[1][0]), a0.Cmp(in[1][1])
	if b1.Cmp(in[0][0]) < 0 || b0.Cmp(in[0][1]) > 0 || under < 0 || over > 0 || free[0] && under == 0 || free[1] && over == 0 {
		return true
	}
	if k.arc {
		return false
	}
	// A slanted line misses the rectangle where all four corners lie on one side of it.
	side, way := 0, k.b.sub(k.a)
	for _, beside := range in[0] {
		for _, axial := range in[1] {
			turn := way.cross(f.at(beside, axial).sub(k.a)).Sign()
			if turn == 0 || side != 0 && turn != side {
				return false
			}
			side = turn
		}
	}
	return true
}

// box returns the low and the high corner of a box that holds every point of k. An arc that turns less than a half turn
// counts by its ends and by the points furthest along an axis that it passes, any other one by its whole circle.
func (k carrier) box() (low, high point) {
	if !k.arc {
		return corner(k.a, k.b, -1), corner(k.a, k.b, 1)
	}
	r := rootUp(k.rMax2)
	low = point{u: new(big.Rat).Sub(k.c.u, r), v: new(big.Rat).Sub(k.c.v, r)}
	high = point{u: new(big.Rat).Add(k.c.u, r), v: new(big.Rat).Add(k.c.v, r)}
	if k.circle {
		return low, high
	}
	a, b := k.a.sub(k.c), k.b.sub(k.c) // k runs from a to b against the clock
	if a.cross(b).Sign() <= 0 {
		return low, high
	}
	// The two recorded ends lie on the circle to rounding, and so does every point between them.
	slack := new(big.Rat).Sub(r, rootDown(k.rMin2))
	passes := func(u, v int64) bool {
		e := point{u: big.NewRat(u, 1), v: big.NewRat(v, 1)}
		return a.cross(e).Sign() >= 0 && e.cross(b).Sign() >= 0
	}
	near, far := corner(k.a, k.b, -1), corner(k.a, k.b, 1)
	if !passes(-1, 0) {
		low.u = near.u.Sub(near.u, slack)
	}
	if !passes(0, -1) {
		low.v = near.v.Sub(near.v, slack)
	}
	if !passes(1, 0) {
		high.u = far.u.Add(far.u, slack)
	}
	if !passes(0, 1) {
		high.v = far.v.Add(far.v, slack)
	}
	return low, high
}

// corner is the low corner, for sign -1, or the high corner, for sign 1, of the box with the corners a and b.
func corner(a, b point, sign int) point {
	u0, u1 := order(a.u, b.u)
	v0, v1 := order(a.v, b.v)
	if sign < 0 {
		return point{u: new(big.Rat).Set(u0), v: new(big.Rat).Set(v0)}
	}
	return point{u: new(big.Rat).Set(u1), v: new(big.Rat).Set(v1)}
}

// rootUp and rootDown bound the square root of x >= 0.
func rootUp(x *big.Rat) *big.Rat {
	if x.Sign() == 0 {
		return new(big.Rat)
	}
	return ratOf(math.Nextafter(math.Sqrt(proofbound.RatFloatUp(x)), math.Inf(1)))
}

func rootDown(x *big.Rat) *big.Rat {
	return ratOf(math.Max(0, math.Nextafter(math.Sqrt(math.Max(0, proofbound.RatFloatDown(x))), 0)))
}

// extent bounds the axis coordinates of every point of the meridian. An arc counts by its whole circle.
func (m meridian) extent() (low, high *big.Rat) {
	take := func(z, by *big.Rat) {
		if at := new(big.Rat).Sub(z, by); low == nil || at.Cmp(low) < 0 {
			low = at
		}
		if at := new(big.Rat).Add(z, by); high == nil || at.Cmp(high) > 0 {
			high = at
		}
	}
	for _, s := range m.segs {
		if s.arc {
			take(s.cz, rootUp(s.rMax2))
			continue
		}
		take(s.start.z, m.charge)
		take(s.end.z, m.charge)
	}
	return low, high
}

// sideReading is a Revolve read along one of the two section axes of a prism.
type sideReading struct {
	turn         int
	frame        r3.Frame
	chart        meridian
	beside, up   *big.Rat    // where the axis lies beside itself in the section, and along the sweep
	reach        [2]*big.Rat // the extent along the axis
	whole        *big.Rat
	coordinateOf func(axial *big.Rat) *big.Rat // of a point along the axis, in the chart
}

// readSide reads tool, whose axis must run along the section's U for turn 1, or its V for turn 2. Its extents hold l's room.
func (in Inset) readSide(tool *topo.Body, turn int, l *lean) (sideReading, bool) {
	prism := in.Prism
	rp, _, ok := operandsHoled(tool, &topo.Body{Kind: topo.BodySolid, Solid: true, Payload: prism}, true)
	if !ok || rp.ArcShift != 0 {
		return sideReading{}, false
	}
	axes := [3]r3.Vec{prism.Frame.U(), prism.Frame.V(), prism.Frame.N()}
	frame, err := r3.NewFrame(prism.Frame.Origin(), axes[turn], axes[(turn+1)%3])
	if err != nil {
		return sideReading{}, false
	}
	unit := prismrecord.Payload{Profile: prismplacement.BoxProfile(prismplacement.Box{Hi: [3]float64{1, 1, 1}}), Frame: frame, Xform: prism.Xform, Z1: 1}
	m, span, ok := axialSpan(rp, unit)
	if !ok {
		ball, isBall := ballAlong(rp, frame.N(), frame.U())
		if !isBall || l != nil {
			return sideReading{}, false
		}
		if m, span, ok = axialSpan(ball, unit); !ok {
			return sideReading{}, false
		}
	}
	out := sideReading{turn: turn, frame: frame, chart: m, beside: span.Centre[turn-1], up: span.Centre[2-turn]}
	if out.whole, _, ok = m.reach(nil, nil); !ok || out.whole.Sign() <= 0 {
		return sideReading{}, false
	}
	out.whole = new(big.Rat).Add(out.whole, l.room())
	out.reach = widened(levels(m, span.Low, span.High, span.Reversed, new(big.Rat)), l.room())
	out.coordinateOf = func(axial *big.Rat) *big.Rat {
		if span.Reversed {
			return new(big.Rat).Sub(span.High, axial)
		}
		return new(big.Rat).Add(span.Low, axial)
	}
	return out, true
}

// levels is the extent of m along the normal of a prism whose lower level z0 lies at the axis coordinate low, or at high
// where the normal runs against the axis.
func levels(m meridian, low, high *big.Rat, reversed bool, z0 *big.Rat) [2]*big.Rat {
	from, to := m.extent()
	if reversed {
		return [2]*big.Rat{new(big.Rat).Add(z0, new(big.Rat).Sub(high, to)), new(big.Rat).Add(z0, new(big.Rat).Sub(high, from))}
	}
	return [2]*big.Rat{new(big.Rat).Add(z0, new(big.Rat).Sub(from, low)), new(big.Rat).Add(z0, new(big.Rat).Sub(to, low))}
}

// widened is the interval in, grown at both ends by the amount by.
func widened(in [2]*big.Rat, by *big.Rat) [2]*big.Rat {
	return [2]*big.Rat{new(big.Rat).Sub(in[0], by), new(big.Rat).Add(in[1], by)}
}

// margin is how far past the tool a host's four sides lie, as a share of the tool's radius.
const margin = 0x1p-30

// deepMargins are the distances past the tool at which a host's end within the prism is tried, as shares of the tool's
// radius. The section's reduction needs room there, and a second wall may leave little of it.
var deepMargins = [...]float64{0x1p-1, 0x1p-10}

// host is a box in the prism that may hold all that tool and the prism share.
type host struct {
	prism  prismrecord.Payload
	foot   footprint
	covers [2]string
}

// hosts are the boxes proven to hold all that tool and the prism share.
func (in Inset) hosts(tool *topo.Body, l *lean) []host {
	var out []host
	// A turned host's ring has no walls of its own.
	if in.Host != nil || !ExactPrism(in.Prism) {
		return nil
	}
	for turn := 1; turn <= 2; turn++ {
		read, ok := in.readSide(tool, turn, l)
		if !ok {
			continue
		}
		f := footprint{turn: turn, reach: read.reach,
			whole: [2]*big.Rat{new(big.Rat).Sub(read.beside, read.whole), new(big.Rat).Add(read.beside, read.whole)}}
		type ends struct {
			deep [2]float64
			open [2]bool
		}
		var tries []ends
		switch walls := in.wallsAcross(f, read.beside); len(walls) {
		case 1:
			for _, share := range deepMargins {
				past := new(big.Rat).Mul(read.whole, ratOf(share))
				under := proofbound.RatFloatDown(new(big.Rat).Sub(read.reach[0], past))
				over := proofbound.RatFloatUp(new(big.Rat).Add(read.reach[1], past))
				tries = append(tries, ends{[2]float64{walls[0], over}, [2]bool{true, false}}, ends{[2]float64{under, walls[0]}, [2]bool{false, true}})
			}
		case 2:
			tries = []ends{{[2]float64(walls), [2]bool{true, true}}}
		}
		for _, try := range tries {
			f.deep, f.open = try.deep, try.open
			if h, ok := in.host(read, f, l); ok {
				out = append(out, h)
			}
		}
	}
	return out
}

// wallsAcross are the levels of the straight walls square to the axis that the tool's extent meets and the axis crosses, lowest
// first.
func (in Inset) wallsAcross(f footprint, beside *big.Rat) []float64 {
	var out []float64
	for _, loop := range append([]sectionrecord.LoopRecord{in.Prism.Profile.Outer}, in.Prism.Profile.Holes...) {
		for _, seg := range loop.Segments {
			k, ok := readCarrier(seg)
			if !ok || k.arc {
				continue
			}
			from, level := f.across(k.a)
			to, other := f.across(k.b)
			from, to = order(from, to)
			if level.Cmp(other) != 0 || from.Cmp(beside) >= 0 || to.Cmp(beside) <= 0 || level.Cmp(f.reach[0]) < 0 || level.Cmp(f.reach[1]) > 0 {
				continue
			}
			at, _ := level.Float64() // a recorded coordinate
			out = append(out, at)
		}
	}
	slices.Sort(out)
	return out
}

// host builds the box of f, as wide as the tool between the box's ends, and proves it.
func (in Inset) host(read sideReading, f footprint, l *lean) (host, bool) {
	if !(f.deep[0] < f.deep[1]) || proofbound.IsNonFinite(f.deep[0]) || proofbound.IsNonFinite(f.deep[1]) {
		return host{}, false
	}
	low, high := order(read.coordinateOf(ratOf(f.deep[0])), read.coordinateOf(ratOf(f.deep[1])))
	band, _, ok := read.chart.reach(new(big.Rat).Sub(low, l.room()), new(big.Rat).Add(high, l.room()))
	if !ok || band.Sign() <= 0 {
		return host{}, false
	}
	band = new(big.Rat).Mul(new(big.Rat).Add(band, l.room()), ratOf(1+margin))
	around := func(at *big.Rat) [2]float64 {
		return [2]float64{proofbound.RatFloatDown(new(big.Rat).Sub(at, band)), proofbound.RatFloatUp(new(big.Rat).Add(at, band))}
	}
	f.along = around(read.beside)
	up := around(read.up)
	if !(in.Prism.Z0 < up[0]) || !(up[1] < in.Prism.Z1) || proofbound.IsNonFinite(f.along[0]) || proofbound.IsNonFinite(f.along[1]) {
		return host{}, false
	}
	names, ok := f.covers(in.Prism.Profile)
	if !ok {
		return host{}, false
	}
	size := prismplacement.Box{Lo: [3]float64{f.deep[0], f.along[0], up[0]}, Hi: [3]float64{f.deep[1], f.along[1], up[1]}}
	if f.turn == 2 {
		size.Lo[0], size.Lo[1], size.Hi[0], size.Hi[1] = size.Lo[1], size.Lo[0], size.Hi[1], size.Hi[0]
	}
	box := prismrecord.Payload{Profile: prismplacement.BoxProfile(size), Frame: in.Prism.Frame, Xform: in.Prism.Xform, Z0: up[0], Z1: up[1]}
	if size, ok = box.ExactBoxInFrame(read.frame); !ok {
		return host{}, false
	}
	return host{foot: f, covers: names, prism: prismrecord.Payload{Profile: prismplacement.BoxProfile(size), Frame: read.frame,
		Xform: in.Prism.Xform, Z0: size.Lo[2], Z1: size.Hi[2]}}, true
}

// named gives a host's caps the names of the walls they lie on.
func (h host) named(origins func(role string) []provenance.Ref) func(role string) []provenance.Ref {
	return func(role string) []provenance.Ref {
		for end, name := range [2]string{provenance.RoleCapStart, provenance.RoleCapEnd} {
			if role == name && h.covers[end] != "" {
				return origins(h.covers[end])
			}
		}
		return nil
	}
}

// sidePart is part for a tool through side walls.
func (in Inset) sidePart(ctx context.Context, op meshbool.OperationKind, tool *topo.Body, origins func(role string) []provenance.Ref,
	l *lean) (Part, bool, error) {
	for _, h := range in.hosts(tool, l) {
		v, ok, err := (Inset{Prism: h.prism}).part(ctx, op, tool, h.named(origins), l)
		if err != nil {
			return Part{}, false, err
		}
		if !ok || v.Discs[0] >= 0 && h.covers[0] == "" || v.Discs[1] >= 0 && h.covers[1] == "" {
			continue
		}
		v.Host, v.Covers, v.foot = &h.prism, h.covers, h.foot
		// The host's axes are the prism's from h.foot.turn on.
		var box [3][2]*big.Rat
		for k := range box {
			box[(h.foot.turn+k)%3] = v.box[k]
		}
		v.box = box
		return v, true, nil
	}
	return Part{}, false, ctx.Err()
}

// SideSection is SectionNamed for the prism and a Revolve through its side walls.
func (in Inset) SideSection(ctx context.Context, op meshbool.OperationKind, tool *topo.Body, toolFirst bool,
	origins func(role string) []provenance.Ref) (part revolveplan.Payload, ok, empty bool, err error) {
	for _, h := range in.hosts(tool, nil) {
		a, b := &topo.Body{Kind: topo.BodySolid, Solid: true, Payload: h.prism}, tool
		if toolFirst {
			a, b = b, a
		}
		part, ok, empty, err := SectionNamed(ctx, op, a, b, h.named(origins))
		if err != nil || ok {
			return part, ok, empty, err
		}
	}
	return revolveplan.Payload{}, false, false, ctx.Err()
}
