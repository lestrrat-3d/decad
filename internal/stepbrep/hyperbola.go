package stepbrep

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/conesection"
	"github.com/lestrrat-3d/decad/internal/conesection/arclen"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file reads an edge on a HYPERBOLA, the curve where a plane along a cone's axis meets the cone
// (agent-docs/format-io-design.md I20, D9). STEP's hyperbola is its placement's origin + a·cosh t·x + b·sinh t·y, one branch.

const entityHyperbola = "HYPERBOLA"

// hyperbolaNumbers is a HYPERBOLA's two semi-axes in file units.
func hyperbolaNumbers(e stepread.Entity) (semi, minor float64, err error) {
	if len(e.Params) < 4 {
		return 0, 0, fmt.Errorf("%w: #%d is not a HYPERBOLA", ErrMalformed, e.ID)
	}
	a, okA := e.Params[2].(stepread.Number)
	b, okB := e.Params[3].(stepread.Number)
	if !okA || !okB || !(a > 0) || !(b > 0) {
		return 0, 0, fmt.Errorf("%w: a hyperbola has no positive semi-axes", ErrMalformed)
	}
	return float64(a), float64(b), nil
}

// hyperbolaGeometry reads a HYPERBOLA in millimetres.
func (r *reader) hyperbolaGeometry(e stepread.Entity) (conesection.Hyperbola, error) {
	semi, minor, err := hyperbolaNumbers(e)
	if err != nil {
		return conesection.Hyperbola{}, err
	}
	f, err := r.placement(e.Params[1])
	if err != nil {
		return conesection.Hyperbola{}, err
	}
	return conesection.Hyperbola{Center: f.o, Along: f.x, Across: f.y, Semi: semi * r.scale, Imag: minor * r.scale}, nil
}

// hyperbolaEdge is the hyperbola of an EDGE_CURVE from start to end. The edge must run with its curve's sense, since a branch
// does not close on itself.
func (r *reader) hyperbolaEdge(edge, curve stepread.Entity, start, end r3.Vec) (*conesection.Hyperbola, error) {
	h, err := r.hyperbolaGeometry(curve)
	if err != nil {
		return nil, err
	}
	sense, _ := edge.Params[4].(stepread.Enum)
	if run := h.Param(end) - h.Param(start); run == 0 || (run > 0) != (sense != "F") {
		return nil, fmt.Errorf("%w: edge #%d runs against its hyperbola", ErrMalformed, edge.ID)
	}
	return &h, nil
}

// hyperbolaSamples cuts the branch from start to end into chords that stay within the reader's chord. In the parameter t a chord
// over a step d lies within d²/8 of the curve's second derivative (a·cosh t, b·sinh t), which is longest at an end.
func (r *reader) hyperbolaSamples(h conesection.Hyperbola, start, end r3.Vec) ([]r3.Vec, error) {
	from, to := math.Asinh(h.Param(start)/h.Imag), math.Asinh(h.Param(end)/h.Imag)
	far := max(math.Abs(from), math.Abs(to))
	bend := math.Hypot(h.Semi*math.Cosh(far), h.Imag*math.Sinh(far))
	steps := math.Ceil(math.Abs(to-from) * math.Sqrt(bend/(8*r.chord)))
	if math.IsNaN(steps) || steps > float64(r.limit) || steps >= float64(int(^uint(0)>>1)) {
		return nil, fmt.Errorf("%w: hyperbola edge exceeds sample limit", ErrTooLarge)
	}
	n := max(int(steps), 2)
	if n > r.room()-r.facePoints {
		return nil, fmt.Errorf("%w: a hyperbola edge places more points than %d triangles can hold", ErrTooLarge, r.limit)
	}
	samples := make([]r3.Vec, n+1)
	samples[0], samples[n] = start, end
	for k := 1; k < n; k++ {
		samples[k] = h.At(h.Imag * math.Sinh(from+(to-from)*float64(k)/float64(n)))
	}
	return samples, nil
}

// hyperbola refuses a hyperbola that is not shown to lie on s between its points a and b: s is a cone, and the hyperbola is the
// one where the plane of h meets it.
func (s statedSurface) hyperbola(h conesection.Hyperbola, a, b r3.Vec) error {
	refuse := fmt.Errorf("%w: a hyperbola does not lie on %s #%d", decaderr.ErrUnsupported, s.name, s.id)
	if s.name != entityConicalSurface {
		return refuse
	}
	frame, err := r3.NewFrame(h.Center, h.Along, h.Across)
	if err != nil {
		return refuse
	}
	cone := surfacegeom.Cone{Origin: s.origin, Axis: s.axis, Radius: units.Millimeters(s.base), HalfAngle: units.Radians(math.Atan2(s.sin, s.cos))}
	on, ok := conesection.Of(surfacegeom.Plane{Frame: frame}, cone)
	if !ok {
		return refuse
	}
	// Across of the two may run opposite ways, and the branch is the same read either way.
	turn := min(h.Across.Sub(on.Across).Len(), h.Across.Add(on.Across).Len())
	reach := h.Reach(a, b)
	x := max(math.Abs(h.Param(a)), math.Abs(h.Param(b)))
	// At one x the heights semi·√(1 + (x/imag)²) differ by at most the semi-axes' difference times the root, and semi·x/imag times the
	// relative difference of the other axes.
	height := math.Abs(h.Semi-on.Semi)*math.Hypot(1, x/h.Imag) + on.Semi*x/min(h.Imag, on.Imag)*math.Abs(h.Imag-on.Imag)/max(h.Imag, on.Imag)
	off := h.Center.Sub(on.Center).Len() + (h.Along.Sub(on.Along).Len()+turn)*reach + height
	slip := rounding(reach+s.base+a.Sub(s.origin).Len()+h.Center.Sub(s.origin).Len()) * 4 * h.Stretch()
	if !near(off, slip, a) {
		return s.refuse(off + slip)
	}
	return nil
}

// spindle cuts a wall with one bound, such as an arc and hyperbolas from its one end to its other, into triangles between two
// sides that share their end points, all turned the same way. No triangle has its three corners on one edge while two edges remain to
// choose from: it would lie in the flat face beside that edge. ok is false unless the angle about the axis rises all along one side
// and falls all along the other.
func spindle(ring []r3.Vec, angles []float64) (out [][3]r3.Vec, ok bool) {
	n, low, high := len(ring), 0, 0
	for i, a := range angles {
		if a < angles[low] {
			low = i
		}
		if a > angles[high] {
			high = i
		}
	}
	walk := func(step int) ([]rowPoint, bool) {
		var row []rowPoint
		for i := low; ; i = (i + step + n) % n {
			if len(row) > 0 && !(angles[i] > row[len(row)-1].u) {
				return nil, false
			}
			row = append(row, rowPoint{p: ring[i], u: angles[i]})
			if i == high {
				return row, true
			}
		}
	}
	lower, okLower := walk(1)
	upper, okUpper := walk(-1)
	if !okLower || !okUpper || n < 3 {
		return nil, false
	}
	// between joins two rows that start at from, unless it is nil, and end at to. Neither row holds those points.
	between := func(from *r3.Vec, lower, upper []rowPoint, to r3.Vec) {
		if from != nil {
			out = append(out, [3]r3.Vec{*from, lower[0].p, upper[0].p})
		}
		out = append(out, ladder(lower, upper)...)
		out = append(out, [3]r3.Vec{lower[len(lower)-1].p, to, upper[len(upper)-1].p})
	}
	first, last := ring[low], ring[high]
	if len(lower) > 2 && len(upper) > 2 {
		between(&first, lower[1:len(lower)-1], upper[1:len(upper)-1], last)
		return out, true
	}
	// One side is a single chord. The other is folded at its point farthest from that chord, where two of its edges meet.
	long, turned := upper, false
	if len(lower) > 2 {
		long, turned = lower, true
	}
	fold, far := 1, -1.0
	for i, at := range long[1 : len(long)-1] {
		if d := at.p.Sub(first).Cross(last.Sub(first)).Len(); d > far {
			fold, far = i+1, d
		}
	}
	halves := [2][]rowPoint{}
	for i := range fold {
		halves[0] = append(halves[0], rowPoint{p: long[i].p, u: float64(i) / float64(fold)})
	}
	rest := len(long) - 1 - fold
	for i := range rest {
		halves[1] = append(halves[1], rowPoint{p: long[len(long)-1-i].p, u: float64(i) / float64(rest)})
	}
	if turned {
		halves[0], halves[1] = halves[1], halves[0]
	}
	between(nil, halves[1], halves[0], long[fold].p)
	return out, true
}

// addSpindle adds the triangles of spindle about f's axis. They are turned together, to face along the radius on the whole, or
// against it where outward is -1.
func (r *reader) addSpindle(f frame, triangles [][3]r3.Vec, outward float64, flipped bool) error {
	if len(triangles) > r.limit-len(r.tris) {
		return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
	}
	facing := 0.0
	for _, t := range triangles {
		radial := t[0].Add(t[1]).Add(t[2]).Scale(1.0 / 3).Sub(f.o)
		radial = radial.Sub(f.z.Scale(radial.Dot(f.z)))
		facing += t[1].Sub(t[0]).Cross(t[2].Sub(t[0])).Dot(radial)
	}
	for _, t := range triangles {
		a, b, c := r.weld(t[0]), r.weld(t[1]), r.weld(t[2])
		if (facing*outward < 0) != flipped {
			b, c = c, b
		}
		r.tris = append(r.tris, [3]int{a, b, c})
	}
	return nil
}

// cut classifies a cone face that hyperbolas bound: a ring between two bounds that each go once round the axis, or a piece of
// one bound. ok is false for a face with no such edge.
func (c *classifier) cut(f, surface stepread.Entity, class FaceClass, walked [][]classifyEdge, axis ratVec3) (FaceClass, bool, error) {
	hyperbolas := 0
	for _, edges := range walked {
		for _, e := range edges {
			if e.walked.hyperbola != nil {
				hyperbolas++
			}
		}
	}
	if hyperbolas == 0 {
		return FaceClass{}, false, nil
	}
	refuse := fmt.Errorf("%w: face #%d is not a ring or a piece of its %s", decaderr.ErrUnsupported, f.ID, surface.Name)
	if class.Kind != SurfaceCone || len(walked) != 1 && len(walked) != 2 {
		return FaceClass{}, false, refuse
	}
	placement, err := c.r.entity(surface.Params[1], "placement")
	if err != nil {
		return FaceClass{}, false, err
	}
	origin, err := c.exactPoint(placement.Params[1])
	if err != nil {
		return FaceClass{}, false, err
	}
	for _, edges := range walked {
		if len(edges) == 0 {
			return FaceClass{}, false, refuse
		}
		for _, e := range edges {
			if e.walked.circle == nil && e.walked.hyperbola == nil {
				return FaceClass{}, false, refuse
			}
		}
		turn, err := c.turnsAbout(edges, origin, axis)
		if err != nil {
			return FaceClass{}, false, err
		}
		if (turn == 0) != (len(walked) == 1) {
			return FaceClass{}, false, refuse
		}
	}
	// The area is read from the edges, so they must lie on the cone the face states.
	if err := c.r.boundsOnSurface(f, surface); err != nil {
		return FaceClass{}, false, err
	}
	class.Shape = ShapeConeCut
	return class, true, nil
}

// hyperbolaSweep encloses how far an edge on a hyperbola turns about axis in walk direction: the smaller angle between its ends,
// since a plane that misses the axis is seen from it under less than half a turn.
func (c *classifier) hyperbolaSweep(e classifyEdge, origin, axis ratVec3) (proofbound.RatInterval, error) {
	from, err := c.exactVertex(e.entity, e.Reversed)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	to, err := c.exactVertex(e.entity, !e.Reversed)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	u, v := project(subRat(from, origin), axis), project(subRat(to, origin), axis)
	if dotRat(crossRat(u, v), axis).Sign() < 0 {
		sweep, err := relativeSweep(v, u, axis)
		return proofbound.IntervalNeg(sweep), err
	}
	return relativeSweep(u, v, axis)
}

// coneCutArea encloses the area of a ShapeConeCut in square file units (D9): what its bounds enclose seen along the axis, over the
// sine of the cone's half angle. A hyperbola is seen as the segment between its ends, and a/b is the half angle's cotangent.
func (g *measureGeometry) coneCutArea(f stepread.Entity, class FaceClass) (proofbound.RatInterval, error) {
	surface, err := g.c.r.entity(f.Params[2], "surface")
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	axis, err := g.c.exactPlacementAxis(surface.Params[1])
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	unit, err := unitAxis(axis)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	unit = shortenedVec(unit)
	g.along = &unit
	defer func() { g.along = nil }()
	var seen [2]proofbound.RatInterval
	seen[1] = proofbound.PointInterval(new(big.Rat))
	var slant proofbound.RatInterval
	found := false
	for i, loop := range class.Loops {
		if seen[i], err = g.loopArea(unit, loop); err != nil {
			return proofbound.RatInterval{}, err
		}
		for _, oe := range loop.Edges {
			if found {
				break
			}
			curve, err := edgeCurve(g.c.r.m, g.c.r.m.Entities[g.t.Edges[oe.Edge].Entity].Params[3])
			if err != nil {
				return proofbound.RatInterval{}, err
			}
			if curve.Name != entityHyperbola {
				continue
			}
			semi, minor, err := hyperbolaNumbers(curve)
			if err != nil {
				return proofbound.RatInterval{}, err
			}
			ratio := new(big.Rat).Quo(ratOfFloat(semi), ratOfFloat(minor))
			ratio.Mul(ratio, ratio)
			if slant, err = sqrtInterval(ratio.Add(ratio, big.NewRat(1, 1))); err != nil {
				return proofbound.RatInterval{}, err
			}
			found = true
		}
	}
	if !found {
		return proofbound.RatInterval{}, fmt.Errorf("%w: face #%d has no hyperbola", decaderr.ErrUnsupported, f.ID)
	}
	area := intervalAbs(proofbound.IntervalSub(seen[0], seen[1]))
	if area.Lo.Sign() <= 0 {
		return proofbound.RatInterval{}, fmt.Errorf("%w: the area of face #%d is not resolved from zero", decaderr.ErrUnsupported, f.ID)
	}
	return proofbound.IntervalMul(area, slant), nil
}

// hyperbolaExact is a HYPERBOLA EDGE_CURVE from its start vertex p to its end vertex q in file units (D9). start and end are the
// branch's points at the vertices' distances y along the placement's y axis.
type hyperbolaExact struct {
	o, p, q     ratVec3
	semi, minor *big.Rat
	z           proofbound.IvVec3
	y           [2]proofbound.RatInterval
	across      [2]proofbound.RatInterval // y over the semi-axis minor
	along       [2]proofbound.RatInterval // √(1 + across²)
	start, end  proofbound.IvVec3
}

// shortened is x rounded outward to the fixed-point grid, which keeps the numbers that follow from growing.
func shortened(x proofbound.RatInterval) proofbound.RatInterval {
	return proofbound.Interval(proofbound.FixedToRat(proofbound.FixedFloor(x.Lo)), proofbound.FixedToRat(proofbound.FixedCeil(x.Hi)))
}

func shortenedVec(v proofbound.IvVec3) proofbound.IvVec3 {
	for i := range v {
		v[i] = shortened(v[i])
	}
	return v
}

// isHyperbola reports whether an EDGE_CURVE runs along a HYPERBOLA.
func (g *measureGeometry) isHyperbola(edge int) bool {
	curve, err := edgeCurve(g.c.r.m, g.c.r.m.Entities[edge].Params[3])
	return err == nil && curve.Name == entityHyperbola
}

func (g *measureGeometry) hyperbola(edge int) (hyperbolaExact, error) {
	p, q, err := g.lineEnds(edge)
	if err != nil {
		return hyperbolaExact{}, err
	}
	curve, err := edgeCurve(g.c.r.m, g.c.r.m.Entities[edge].Params[3])
	if err != nil {
		return hyperbolaExact{}, err
	}
	semi, minor, err := hyperbolaNumbers(curve)
	if err != nil {
		return hyperbolaExact{}, err
	}
	placement, err := g.c.r.entity(curve.Params[1], "placement")
	if err != nil {
		return hyperbolaExact{}, err
	}
	axis, err := g.c.exactPlacementAxis(curve.Params[1])
	if err != nil {
		return hyperbolaExact{}, err
	}
	o, err := g.c.exactPoint(placement.Params[1])
	if err != nil {
		return hyperbolaExact{}, err
	}
	reference, err := g.c.r.entity(placement.Params[3], "reference direction")
	if err != nil {
		return hyperbolaExact{}, fmt.Errorf("%w: a hyperbola's placement states no reference direction", decaderr.ErrUnsupported)
	}
	if reference.Name != entityDirection || len(reference.Params) < 2 {
		return hyperbolaExact{}, fmt.Errorf("%w: #%d is not a DIRECTION", ErrMalformed, reference.ID)
	}
	seed, err := exactCoords(reference.Params[1], reference.ID)
	if err != nil {
		return hyperbolaExact{}, err
	}
	out := hyperbolaExact{o: o, p: p, q: q, semi: ratOfFloat(semi), minor: ratOfFloat(minor)}
	if out.z, err = unitAxis(axis); err != nil {
		return hyperbolaExact{}, err
	}
	out.z = shortenedVec(out.z)
	x, err := unitAxis(project(seed, axis))
	if err != nil {
		return hyperbolaExact{}, err
	}
	x = shortenedVec(x)
	y := shortenedVec(proofbound.IvVec3Cross(out.z, x))
	at := func(i int, v ratVec3) (proofbound.IvVec3, error) {
		out.y[i] = shortened(proofbound.IvVec3Dot(pointVec(subRat(v, o)), y))
		ratio := shortened(proofbound.IntervalScale(out.y[i], new(big.Rat).Inv(out.minor)))
		root, ok := proofbound.IntervalSqrt(proofbound.IntervalAdd(proofbound.PointInterval(big.NewRat(1, 1)), proofbound.IntervalMul(ratio, ratio)))
		if !ok {
			return proofbound.IvVec3{}, fmt.Errorf("%w: a hyperbola's point has no finite enclosure", decaderr.ErrUnsupported)
		}
		out.across[i], out.along[i] = ratio, shortened(root)
		return shortenedVec(proofbound.IvVec3Add(pointVec(o), proofbound.IvVec3Add(
			proofbound.IvVec3Mul(x, proofbound.IntervalScale(out.along[i], out.semi)), proofbound.IvVec3Mul(y, out.y[i])))), nil
	}
	if out.start, err = at(0, p); err != nil {
		return hyperbolaExact{}, err
	}
	out.end, err = at(1, q)
	return out, err
}

// vectorArea encloses w(e) of D3 for the edge: p×c(p) + o×(e − c(p)) + a·b·Δt·ẑ + e×q, since (a·cosh t, b·sinh t) sweeps a·b·dt.
// Δt is one asinh, by sinh(s − t) = sinh s·cosh t − cosh s·sinh t.
// Where the sum is only read along the unit axis of a cone, which is square to ẑ but for the file's rounding, the cheaper
// 0 ≤ asinh(v)/v ≤ 1 encloses that reading: the term then stands as its part along the axis.
func (h hyperbolaExact) vectorArea(along *proofbound.IvVec3) proofbound.IvVec3 {
	turn := shortened(proofbound.IntervalSub(proofbound.IntervalMul(h.across[1], h.along[0]), proofbound.IntervalMul(h.across[0], h.along[1])))
	sense := h.z
	if along != nil {
		turn = proofbound.IntervalMul(turn, proofbound.Interval(new(big.Rat), big.NewRat(1, 1)))
		sense = proofbound.IvVec3Mul(*along, proofbound.IvVec3Dot(h.z, *along))
	} else {
		turn = proofbound.AsinhInterval(turn)
	}
	w := proofbound.IvVec3Cross(pointVec(h.p), h.start)
	w = proofbound.IvVec3Add(w, proofbound.IvVec3Cross(pointVec(h.o), proofbound.IvVec3Sub(h.end, h.start)))
	w = proofbound.IvVec3Add(w, proofbound.IvVec3Mul(sense, proofbound.IntervalScale(turn, new(big.Rat).Mul(h.semi, h.minor))))
	return shortenedVec(proofbound.IvVec3Add(w, proofbound.IvVec3Cross(h.end, pointVec(h.q))))
}

// length encloses |p − c(p)| + the branch from c(p) to e + |e − q|.
func (h hyperbolaExact) length() (proofbound.RatInterval, error) {
	lead, err := distance(pointVec(h.p), h.start)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	tail, err := distance(h.end, pointVec(h.q))
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	narrow := func(x proofbound.RatInterval) intervaljet.Interval {
		return intervaljet.Interval{Lo: -proofbound.RatFloatUp(new(big.Rat).Neg(x.Lo)), Hi: proofbound.RatFloatUp(x.Hi)}
	}
	y := [2]intervaljet.Interval{narrow(h.y[0]), narrow(h.y[1])}
	if y[1].Hi < y[0].Hi {
		y[0], y[1] = y[1], y[0]
	}
	rise := new(big.Rat).Quo(h.semi, h.minor)
	along, ok := arclen.Hyperbola(narrow(proofbound.PointInterval(h.minor)), narrow(proofbound.PointInterval(rise)), y)
	if !ok {
		return proofbound.RatInterval{}, fmt.Errorf("%w: a hyperbola's length is not enclosed", decaderr.ErrUnsupported)
	}
	run := proofbound.Interval(ratOfFloat(along.Lo), ratOfFloat(along.Hi))
	return proofbound.IntervalAdd(proofbound.IntervalAdd(lead, run), tail), nil
}
