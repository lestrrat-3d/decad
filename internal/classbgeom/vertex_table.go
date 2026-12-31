package classbgeom

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// CrossingVertex is one canonical point and the carriers it lies on.
type CrossingVertex[C comparable] struct {
	Point       [3]float64
	CarrierList []C
	Delta       float64
}

func (v *CrossingVertex[C]) Carriers() []C { return v.CarrierList }

// CarrierGeometry describes a plane or cylinder in the reference axes.
type CarrierGeometry struct {
	Cylinder bool
	Axis     int
	Level    float64
	Center   [3]float64
	Segment  sectionrecord.CurveSegment
}

type crossingKey[C comparable] struct {
	cylinder   C
	planeAxis  int
	planeLevel float64
	side       int
}

type crossingEntry struct {
	value [3]float64
	delta float64
	// corner marks a corner of an operand's own record (SeedRecordedCorners) that lies on both its segments' carriers exactly,
	// where both end naturally. flat is the carrier of its line.
	corner bool
	flat   any
}

// VertexTable gives every scene the same float for a cylinder-plane crossing.
type VertexTable[C comparable] struct {
	geometry func(C) CarrierGeometry
	miss     error
	table    map[crossingKey[C]]crossingEntry
	Vertices map[[3]float64]*CrossingVertex[C]
	keys     map[[3]float64][]crossingKey[C] // the keys each point was returned for
	// carriers are the walls and caps of both prisms, and reach their scenes' brepgeom.MergeReach. It is 0 until they are known.
	carriers []CarrierGeometry
	ends     []wallEnd
	reach    float64
	// Tangent admits a recorded corner where a line runs tangent into an arc
	// (tangentCorner).
	Tangent bool
}

// wallEnd is an end of a section's segment in the reference axes, on an edge that runs along axis.
type wallEnd struct {
	axis int
	at   [3]float64
}

// NewVertexTable allocates the table for one crossing-reach attempt.
func NewVertexTable[C comparable](geometry func(C) CarrierGeometry, miss error) *VertexTable[C] {
	return &VertexTable[C]{
		geometry: geometry, miss: miss,
		table:    map[crossingKey[C]]crossingEntry{},
		Vertices: map[[3]float64]*CrossingVertex[C]{},
		keys:     map[[3]float64][]crossingKey[C]{},
	}
}

// SeedRecordedCorners records every existing circle-line corner before any scene computes a new crossing of those carriers.
// A corner owes how far the two segments' denoted ends lie from it: nothing where both end naturally at it and it lies on
// both carriers exactly.
func (t *VertexTable[C]) SeedRecordedCorners(prisms [2]CrossingPrism,
	frames [2]CrossingFrame, carrier func(int, int) C) error {
	t.noteCarriers(prisms, frames, carrier)
	for op, prism := range prisms {
		segs := prism.Segments
		for i := range segs {
			j := (i + 1) % len(segs)
			ci, cj := carrier(op, i), carrier(op, j)
			gi, gj := t.geometry(ci), t.geometry(cj)
			if gi.Cylinder == gj.Cylinder {
				continue
			}
			w, err := boundarywalk.WalkOf(segs[i], nil)
			if err != nil {
				return err
			}
			next, err := boundarywalk.WalkOf(segs[j], nil)
			if err != nil {
				return err
			}
			cylinder, flat, plane := ci, cj, gj
			if gj.Cylinder {
				cylinder, flat, plane = cj, ci, gi
			}
			frame := frames[op]
			x := ToX([3]float64{w.EndU, w.EndV, 0}, frame.Axis, frame.Sign)
			key, ok := t.key2(cylinder, plane, x)
			tangent := !ok && t.Tangent
			if tangent {
				key, ok = t.tangentKey(cylinder, plane, x)
			}
			if !ok {
				return t.miss
			}
			g := t.geometry(cylinder)
			free := 3 - g.Axis - plane.Axis
			natural := SharedNaturalEnd(segs[i], w, segs[j], next)
			x[plane.Axis] = plane.Level
			delta := JunctionCharge(segs[i], w, segs[j], next)
			if proofbound.IsNonFinite(delta) {
				return t.miss
			}
			on := CrossingOffsetUpper(g.Segment, x[free], g.Center[free], plane.Level, g.Center[plane.Axis]) == 0
			corner := natural && on && delta == 0
			// A tangent corner has no side to tell a second crossing from, so only the exact one is held.
			if tangent && !corner {
				return t.miss
			}
			t.table[key] = crossingEntry{value: x, delta: delta, corner: corner, flat: flat}
		}
	}
	return nil
}

// noteCarriers keeps the walls, their ends and the caps standsApart reads. A prism that seeds no corners states no walls here
// either, and a trimmed segment does not state its end, so such a table keeps every crossing's charge.
func (t *VertexTable[C]) noteCarriers(prisms [2]CrossingPrism, frames [2]CrossingFrame, carrier func(int, int) C) {
	lo, hi := math.Inf(1), math.Inf(-1)
	for op, prism := range prisms {
		if len(prism.Segments) == 0 || !allWhole(prism.Segments) {
			t.carriers, t.ends = nil, nil
			return
		}
		for _, seg := range prism.Segments {
			for _, p := range brepgeom.SegmentEnds(seg) {
				t.ends = append(t.ends, wallEnd{axis: frames[op].Axis[2], at: ToX([3]float64{p.U, p.V, 0}, frames[op].Axis, frames[op].Sign)})
			}
		}
		for i := -2; i < len(prism.Segments); i++ { // -1 and -2 are the caps
			g := t.geometry(carrier(op, i))
			t.carriers = append(t.carriers, g)
			if !g.Cylinder {
				lo, hi = min(lo, g.Level), max(hi, g.Level)
				continue
			}
			r := radiusOf(g)
			for axis, c := range g.Center {
				if axis != g.Axis {
					lo, hi = min(lo, c-r), max(hi, c+r)
				}
			}
		}
	}
	t.reach = brepgeom.MergeReach(hi - lo)
}

func allWhole(segments []sectionrecord.CurveSegment) bool {
	for _, seg := range segments {
		if !brepgeom.WholeSegment(seg) {
			return false
		}
	}
	return true
}

// radiusOf is a cylinder's radius to a few roundings, NaN where its segment states none.
func radiusOf(g CarrierGeometry) float64 {
	r2, ok := radiusSquared(g.Segment)
	if !ok {
		return math.NaN()
	}
	f, _ := r2.Float64()
	return math.Sqrt(f)
}

// standsApart reports whether the crossing of cylinder g with the plane along, at in the coordinate free, stands apart from
// everything a scene can have merged with it: the walked point x is within reach, and g's other crossing and every
// other wall and every end of one are not. A wall across g's axis counts wherever it reaches that line, since a crossing
// serves every height, and so does an edge across it. An edge exactly at the crossing is no other point.
func (t *VertexTable[C]) standsApart(cylinder C, g, along CarrierGeometry, free int, x, at float64) bool {
	if len(t.carriers) == 0 || !(math.Abs(x-at) <= t.reach) || !(math.Abs(at-g.Center[free]) > t.reach) {
		return false
	}
	point := [3]float64{}
	point[free], point[along.Axis] = at, along.Level
	for _, end := range t.ends {
		away := 0.0
		for axis := range point {
			if axis != g.Axis && axis != end.axis {
				away = math.Hypot(away, end.at[axis]-point[axis])
			}
		}
		if away != 0 && !(away > t.reach) {
			return false
		}
	}
	own := t.geometry(cylinder)
	for _, c := range t.carriers {
		switch {
		case !c.Cylinder:
			if c.Axis != g.Axis && (c.Axis != along.Axis || c.Level != along.Level) && !(math.Abs(c.Level-point[c.Axis]) > t.reach) {
				return false
			}
		case c.Segment == own.Segment && c.Axis == own.Axis:
		case c.Axis == g.Axis:
			away := math.Hypot(point[free]-c.Center[free], point[along.Axis]-c.Center[along.Axis])
			if !(math.Abs(away-radiusOf(c)) > t.reach) {
				return false
			}
		default:
			across := 3 - g.Axis - c.Axis
			if !(math.Abs(point[across]-c.Center[across]) > radiusOf(c)+t.reach) {
				return false
			}
		}
	}
	return true
}

func (t *VertexTable[C]) key2(cylinder C, plane CarrierGeometry, x [3]float64) (crossingKey[C], bool) {
	g := t.geometry(cylinder)
	free := 3 - g.Axis - plane.Axis
	if free < 0 || free > 2 || plane.Axis == g.Axis {
		return crossingKey[C]{}, false
	}
	diff := x[free] - g.Center[free]
	if diff == 0 {
		return crossingKey[C]{}, false
	}
	side := 1
	if diff < 0 {
		side = -1
	}
	return crossingKey[C]{cylinder: cylinder, planeAxis: plane.Axis, planeLevel: plane.Level, side: side}, true
}

// tangentKey is the key of a corner where plane touches cylinder, which has no side: x stands on the cylinder's axis
// coordinate.
func (t *VertexTable[C]) tangentKey(cylinder C, plane CarrierGeometry, x [3]float64) (crossingKey[C], bool) {
	g := t.geometry(cylinder)
	free := 3 - g.Axis - plane.Axis
	if free < 0 || free > 2 || plane.Axis == g.Axis || x[free] != g.Center[free] {
		return crossingKey[C]{}, false
	}
	return crossingKey[C]{cylinder: cylinder, planeAxis: plane.Axis, planeLevel: plane.Level}, true
}

// tangentCorner returns the recorded tangent corner of cylinder and plane that x stands on in both in-plane
// coordinates. The corner lies exactly on both carriers, so it owes nothing.
func (t *VertexTable[C]) tangentCorner(cylinder C, plane CarrierGeometry, free int, x [3]float64) ([3]float64, bool) {
	key, ok := t.tangentKey(cylinder, plane, x)
	if !ok {
		return [3]float64{}, false
	}
	held, ok := t.table[key]
	if !ok || held.value[free] != x[free] || held.value[plane.Axis] != plane.Level || x[plane.Axis] != plane.Level {
		return [3]float64{}, false
	}
	return held.value, true
}

// CanonicalPoint pins a scene junction to three exact plane levels or to the
// first float recorded for its cylinder-plane crossing key.
//
// natural says that the two segments that meet at x both end naturally there (SharedNaturalEnd). Only such a use of a
// recorded corner, by the recorded cylinder and flat, owes nothing without a proof of the crossing.
func (t *VertexTable[C]) CanonicalPoint(f, c1, c2 C, x [3]float64, delta float64, natural bool) (CrossingVertex[C], error) {
	carriers := []C{f, c1, c2}
	var planes []CarrierGeometry
	var flats []C
	var cylinder *C
	for i, c := range carriers {
		g := t.geometry(c)
		if g.Cylinder {
			if cylinder != nil && *cylinder != c {
				return CrossingVertex[C]{}, t.miss
			}
			cylinder = &carriers[i]
			continue
		}
		planes, flats = append(planes, g), append(flats, c)
	}
	var out [3]float64
	switch {
	case cylinder == nil:
		seen := [3]bool{}
		for _, plane := range planes {
			if seen[plane.Axis] {
				return CrossingVertex[C]{}, t.miss
			}
			seen[plane.Axis] = true
			out[plane.Axis] = plane.Level
		}
		return CrossingVertex[C]{Point: out, CarrierList: carriers}, nil
	case len(planes) == 2:
		g := t.geometry(*cylinder)
		axial, along, flat := planes[0], planes[1], flats[1]
		if along.Axis == g.Axis {
			axial, along, flat = along, axial, flats[0]
		}
		if axial.Axis != g.Axis || along.Axis == g.Axis {
			return CrossingVertex[C]{}, t.miss
		}
		free := 3 - g.Axis - along.Axis
		if held, ok := t.tangentCorner(*cylinder, along, free, x); ok {
			out = held
			out[g.Axis] = axial.Level
			return CrossingVertex[C]{Point: out, CarrierList: carriers}, nil
		}
		offset := CrossingOffsetUpper(g.Segment, x[free], g.Center[free], along.Level, g.Center[along.Axis])
		if proofbound.IsNonFinite(offset) {
			return CrossingVertex[C]{}, t.miss
		}
		if math.Abs(x[free]-g.Center[free]) <= 2*max(delta, offset) {
			return CrossingVertex[C]{}, t.miss
		}
		key, ok := t.key2(*cylinder, along, x)
		if !ok {
			return CrossingVertex[C]{}, t.miss
		}
		p := x
		p[along.Axis] = along.Level
		// The test above proves the side, so a float that is the crossing there states it without displacement.
		at, proven := exactCrossingAt(g.Segment, key.side, g.Center[free], along.Level, g.Center[along.Axis])
		if proven = proven && t.standsApart(*cylinder, g, along, free, x[free], at); proven {
			p[free] = at
		}
		entry, ok := t.hold(key, p, func(held crossingEntry) float64 {
			switch {
			case proven && held.value[free] == at:
				return 0
			case natural && held.corner && held.flat == any(flat) && held.value[free] == x[free] && held.value[along.Axis] == x[along.Axis]:
				return 0 // the recorded corner itself, which lies on both carriers exactly
			}
			own := delta
			if held.value[free] != x[free] || held.value[along.Axis] != x[along.Axis] {
				own = proofbound.AbsSumUpper(delta, math.Abs(held.value[free]-x[free]), math.Abs(held.value[along.Axis]-x[along.Axis]))
			}
			return max(own, CrossingOffsetUpper(g.Segment, held.value[free], g.Center[free], along.Level, g.Center[along.Axis]))
		})
		if !ok {
			return CrossingVertex[C]{}, t.miss
		}
		out = entry.value
		out[g.Axis] = axial.Level
		if !slices.Contains(t.keys[out], key) {
			t.keys[out] = append(t.keys[out], key)
		}
		return CrossingVertex[C]{Point: out, CarrierList: carriers, Delta: entry.delta}, nil
	default:
		return CrossingVertex[C]{}, t.miss
	}
}

// hold is the one place that charges an entry. The first face to reach key holds it at p, unless a recorded corner does.
// Every face that reaches it states its own charge for the held point, and the vertex owes the largest. ok is false, and
// the table is unchanged, where a charge is not finite.
func (t *VertexTable[C]) hold(key crossingKey[C], p [3]float64, charge func(held crossingEntry) float64) (crossingEntry, bool) {
	entry, some := t.table[key]
	if !some {
		entry.value = p
	}
	own := charge(entry)
	if proofbound.IsNonFinite(own) {
		return crossingEntry{}, false
	}
	entry.delta = max(entry.delta, own)
	t.table[key] = entry
	return entry, true
}

// Charge is what the vertex at a point that CanonicalPoint returned owes now, after every use so far: the largest charge of
// the crossings held there. It is 0 where only planes meet, at their exact levels.
func (t *VertexTable[C]) Charge(point [3]float64) float64 {
	var charge float64
	for _, key := range t.keys[point] {
		charge = max(charge, t.table[key].delta)
	}
	return charge
}

// Record registers a canonical vertex with every carrier it was found on.
func (t *VertexTable[C]) Record(v CrossingVertex[C]) {
	existing, ok := t.Vertices[v.Point]
	if !ok {
		c := v
		c.CarrierList = slices.Clone(v.CarrierList)
		t.Vertices[v.Point] = &c
		return
	}
	existing.Delta = max(existing.Delta, v.Delta)
	for _, c := range v.CarrierList {
		if !slices.Contains(existing.CarrierList, c) {
			existing.CarrierList = append(existing.CarrierList, c)
		}
	}
}
