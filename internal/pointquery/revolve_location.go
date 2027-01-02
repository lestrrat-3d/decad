package pointquery

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
)

// revolveReading is a full Revolve's recorded
// meridian, resolved axis, frame and placement read exactly
// (agent-docs/point-containment-design.md §10).
type revolveReading struct {
	axis  revolveAxis
	rings profileRing
	into  partMap
	// anchor, along and across enclose A, d/|d|² and e/|d|², e = (−d_v, d_u).
	anchor, along, across nearPoint
	// points are points of the meridian that rings leaves out, which nearest measures as well.
	points []nearPoint
}

// readRevolve reads rp, or returns unread for a
// record the route does not read exactly.
func readRevolve(budget *proofbound.WorkBudget, rp revolveplan.Payload) (reading, error) {
	if !rp.Full {
		return readTurn(budget, rp)
	}
	out, ok, err := readFullRevolve(budget, rp, readClosedRings)
	if err != nil || !ok {
		return unread{}, err
	}
	if rp.BlendDelta != 0 {
		return blendRounded(out, movedPieces(offAxis(out.rings, out.axis), rp.BlendHeld), rp.BlendDelta), nil
	}
	return out, nil
}

// readChargedRevolve is readRevolve for a full Revolve whose meridian carries a charge, as an earlier cut's does. No
// denoted point of the meridian lies farther than that from the recorded one, both ways, so a point farther than it from
// every recorded piece off the axis has the recorded meridian's answer, and any other is left open. Its line segments may
// be fragments, each read exactly at its recorded parameters with its junctions closed as readRing closes them. The
// reading states no distance.
func readChargedRevolve(budget *proofbound.WorkBudget, rp revolveplan.Payload) (reading, error) {
	delta := rp.OutlineDelta()
	if delta == 0 || !rp.Full || rp.BlendDelta != 0 || rp.ArcShift != 0 {
		return readRevolve(budget, rp)
	}
	recorded := rp
	recorded.SectionDelta = 0
	r, ok, err := readFullRevolve(budget, recorded, readProfile)
	if err != nil || !ok {
		return unread{}, err
	}
	outline, ends := splitShortEdges(offAxis(r.rings, r.axis), delta)
	// Each end stands for a piece no longer than delta, so twice delta from the end is delta from the whole piece.
	return &blendedReading{inner: r, outline: outline, ends: ends, delta: proofbound.AbsSumUpper(delta, delta)}, nil
}

// splitShortEdges takes out of rings the edges no longer than delta, as a junction closed across a rounding gap leaves
// and the distance enclosure cannot measure, and returns the start of each. Every point of one lies within delta of it,
// however many such edges run on from one another.
func splitShortEdges(rings profileRing, delta float64) (profileRing, []nearPoint) {
	most := new(big.Rat).SetFloat64(delta)
	most.Mul(most, most)
	var ends []nearPoint
	drop := func(ring loopRing) loopRing {
		var edges []ringEdge
		for _, e := range ring.edges {
			if d := e.to.sub(e.from); d.dot(d).Cmp(most) > 0 {
				edges = append(edges, e)
				continue
			}
			ends = append(ends, *e.from.near)
		}
		ring.edges = edges
		return ring
	}
	out := profileRing{outer: drop(rings.outer)}
	for _, hole := range rings.holes {
		out.holes = append(out.holes, drop(hole))
	}
	return out, ends
}

// readFullRevolve reads a full Revolve with the rings that read makes of its meridian. ok is false for a record the
// route does not read exactly.
func readFullRevolve(budget *proofbound.WorkBudget, rp revolveplan.Payload, read ringReader) (*revolveReading, bool, error) {
	axis, ok := exactRevolveAxis(rp)
	if !ok {
		return nil, false, nil
	}
	rings, ok, err := readMeridianWith(budget, rp, axis, read)
	if err != nil || !ok {
		return nil, false, err
	}
	into, ok := revolveMap(rp, axis)
	if !ok {
		return nil, false, nil
	}
	du, dv := nearRat(new(big.Rat).Quo(axis.d.u, axis.d2)), nearRat(new(big.Rat).Quo(axis.d.v, axis.d2))
	return &revolveReading{
		axis: axis, rings: rings, into: into,
		anchor: nearPoint{u: nearRat(axis.a.u), v: nearRat(axis.a.v)},
		along:  nearPoint{u: du, v: dv}, across: nearPoint{u: dv.Neg(), v: du},
	}, true, nil
}

func (r *revolveReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	if at, decided, certain, err := r.rounded(budget, p); err != nil || certain {
		return at, decided, err
	}
	solved, axis := r.into.exact(p), r.axis
	z, x, y := solved[0], solved[1], solved[2]
	radial := new(big.Rat).Add(new(big.Rat).Mul(x, x), new(big.Rat).Mul(y, y))
	// The axis point at axial coordinate z, and the plane offset of unit
	// radial coordinate: Q± = A + (z·d ± √R·e)/|d|², e = (−d_v, d_u).
	scale := new(big.Rat).Quo(z, axis.d2)
	base := planePoint{
		u: new(big.Rat).Add(axis.a.u, new(big.Rat).Mul(scale, axis.d.u)),
		v: new(big.Rat).Add(axis.a.v, new(big.Rat).Mul(scale, axis.d.v)),
	}
	if radial.Sign() == 0 {
		class, err := r.rings.locate(budget, base)
		if err != nil {
			return Undecided, false, err
		}
		result := regionLocation(class)
		if result == OnBoundary {
			only, err := axisPiecesOnly(budget, r.rings, base, axis)
			if err != nil {
				return Undecided, false, err
			}
			if only {
				result = Inside
			}
		}
		return result, result != Undecided, nil
	}
	plus := surdPoint{
		u0: base.u, u1: new(big.Rat).Quo(new(big.Rat).Neg(axis.d.v), axis.d2),
		v0: base.v, v1: new(big.Rat).Quo(axis.d.u, axis.d2),
		r: radial,
	}
	return r.classify(budget, plus, plus.mirrored())
}

// rounded is locate in floats. certain is false for a point that needs the exact route, as every point on the axis does.
func (r *revolveReading) rounded(budget *proofbound.WorkBudget, p *queryPoint) (at Location, decided, certain bool, err error) {
	near := r.into.rounded(p)
	z, radial := near[0], near[1].Sq().Add(near[2].Sq())
	root, ok := radial.Sqrt()
	if !ok || !(radial.Lo > 0) {
		return Undecided, false, false, nil
	}
	u, v := r.anchor.u.Add(z.Mul(r.along.u)), r.anchor.v.Add(z.Mul(r.along.v))
	du, dv := root.Mul(r.across.u), root.Mul(r.across.v)
	plus, minus := &roundedPoint{u: u.Add(du), v: v.Add(dv)}, &roundedPoint{u: u.Sub(du), v: v.Sub(dv)}
	at, decided, err = r.classify(budget, plus, minus)
	return at, decided, !plus.uncertain && !minus.uncertain, err
}

// classify joins the answers at the two meridian points of a point off the axis.
func (r *revolveReading) classify(budget *proofbound.WorkBudget, plus, minus regionQuery) (Location, bool, error) {
	near, err := r.rings.locate(budget, plus)
	if err != nil {
		return Undecided, false, err
	}
	far, err := r.rings.locate(budget, minus)
	if err != nil {
		return Undecided, false, err
	}
	result := join(regionLocation(near), regionLocation(far))
	return result, result != Undecided, nil
}

// revolveAxis is the resolved axis read exactly: anchor a, direction d, its
// squared length d2 and the build's snap tolerance.
type revolveAxis struct {
	a, d     planePoint
	d2, snap *big.Rat
}

// rho is the exact radial coordinate d × (q − a) of a plane point.
func (ax revolveAxis) rho(q planePoint) *big.Rat {
	o := q.sub(ax.a)
	return new(big.Rat).Sub(new(big.Rat).Mul(ax.d.u, o.v), new(big.Rat).Mul(ax.d.v, o.u))
}

// exactRevolveAxis admits a full solid revolution whose record is its own
// set (§10.1): no section displacement, a sweep denoting exactly one turn,
// and a resolved axis with zero anchor and direction bounds, zero radial
// admission allowance and zero snap allowance.
func exactRevolveAxis(rp revolveplan.Payload) (revolveAxis, bool) {
	ax := rp.Ax
	if !rp.Full || rp.SurfaceResult || rp.OutlineDelta() != 0 || !rp.Den.OneTurn() ||
		ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 ||
		ax.RadialAdmitAllow != 0 || ax.Snap != (revolveaxis.SnapAllow{}) {
		return revolveAxis{}, false
	}
	au, av, du, dv, snap := proof.FloatRat(ax.AU), proof.FloatRat(ax.AV),
		proof.FloatRat(ax.DU), proof.FloatRat(ax.DV), proof.FloatRat(ax.SnapTol)
	if au == nil || av == nil || du == nil || dv == nil || snap == nil || snap.Sign() < 0 {
		return revolveAxis{}, false
	}
	// A zero direction makes W zero, so revolveMap's map is singular and
	// no quotient by d2 is reached.
	d := planePoint{u: du, v: dv}
	return revolveAxis{a: planePoint{u: au, v: av}, d: d, d2: d.dot(d), snap: snap}, true
}

// ringReader reads a profile into exact rings: readClosedRings or readProfile.
type ringReader func(*proofbound.WorkBudget, momentinput.Profile) (profileRing, bool, error)

// readMeridian reads the recorded meridian into exact rings with read (§10.1). With readClosedRings that is every
// segment whole and every junction closing at two equal ends. Every
// recorded point and centre on the material side of the axis, either on it
// or clear of the build's snap band. Any other meridian reports false. Each
// segment, ring piece and point it reads charges budget one step.
func readMeridian(budget *proofbound.WorkBudget, rp revolveplan.Payload, axis revolveAxis) (profileRing, bool, error) {
	return readMeridianWith(budget, rp, axis, readClosedRings)
}

// readMeridianWith is readMeridian with the rings that read makes.
func readMeridianWith(budget *proofbound.WorkBudget, rp revolveplan.Payload, axis revolveAxis, read ringReader) (profileRing, bool, error) {
	rings, ok, err := read(budget, rp.Profile)
	if err != nil || !ok {
		return profileRing{}, false, err
	}
	for _, ring := range append([]loopRing{rings.outer}, rings.holes...) {
		if err := budget.Step(); err != nil {
			return profileRing{}, false, err
		}
		var points []planePoint
		if ring.circle != nil {
			if ring.circle.radiusSquared == nil {
				return profileRing{}, false, nil
			}
			points = append(points, ring.circle.center)
		}
		for _, edge := range ring.edges {
			if err := budget.Step(); err != nil {
				return profileRing{}, false, err
			}
			points = append(points, edge.from, edge.to)
		}
		for _, arc := range ring.arcs {
			if err := budget.Step(); err != nil {
				return profileRing{}, false, err
			}
			points = append(points, arc.center)
		}
		for _, q := range points {
			if err := budget.Step(); err != nil {
				return profileRing{}, false, err
			}
			rho := axis.rho(q)
			if rho.Sign() < 0 || (rho.Sign() > 0 && rho.Cmp(axis.snap) <= 0) {
				return profileRing{}, false, nil
			}
		}
	}
	return rings, true, nil
}

// revolveMap solves the record's denoted map G(z, x, y) = T + B·(A3 +
// W·z + E0·x + E1·y) for (z, x, y) (§10.2): A3 = O + U·a_u + V·a_v,
// W = U·d_u + V·d_v, E0 = V·d_u − U·d_v and E1 = W × E0 over the frame's
// true origin (OriginRest included) and held axes, and B and T the placement's held basis and
// translation, every leaf read exactly. It reports false for a non-finite
// leaf or a singular map.
func revolveMap(rp revolveplan.Payload, axis revolveAxis) (partMap, bool) {
	b, err := massmoment.PlacementRotation(rp.Xform)
	if err != nil {
		return partMap{}, false
	}
	o, u, v := exactVec(rp.Frame.Origin()), exactVec(rp.Frame.U()), exactVec(rp.Frame.V())
	translation, rest := exactVec(rp.Xform.Translation()), exactVec(rp.OriginRest)
	if !finiteRatVec(rest) || !finiteRatVec(o) || !finiteRatVec(u) || !finiteRatVec(v) || !finiteRatVec(translation) {
		return partMap{}, false
	}
	combine := func(su, sv *big.Rat) ratVec {
		var out ratVec
		for i := range 3 {
			out[i] = new(big.Rat).Add(new(big.Rat).Mul(u[i], su), new(big.Rat).Mul(v[i], sv))
		}
		return out
	}
	a3 := combine(axis.a.u, axis.a.v)
	for i := range 3 {
		a3[i].Add(a3[i], o[i])
		a3[i].Add(a3[i], rest[i])
	}
	w := combine(axis.d.u, axis.d.v)
	e0 := combine(new(big.Rat).Neg(axis.d.v), axis.d.u)
	e1 := ratVec{
		new(big.Rat).Sub(new(big.Rat).Mul(w[1], e0[2]), new(big.Rat).Mul(w[2], e0[1])),
		new(big.Rat).Sub(new(big.Rat).Mul(w[2], e0[0]), new(big.Rat).Mul(w[0], e0[2])),
		new(big.Rat).Sub(new(big.Rat).Mul(w[0], e0[1]), new(big.Rat).Mul(w[1], e0[0])),
	}
	place := func(x ratVec) ratVec {
		var out ratVec
		for i := range 3 {
			out[i] = new(big.Rat)
			for k := range 3 {
				out[i].Add(out[i], new(big.Rat).Mul(b[i][k], x[k]))
			}
		}
		return out
	}
	var m [3][3]*big.Rat
	for k, column := range [...]ratVec{place(w), place(e0), place(e1)} {
		for i := range 3 {
			m[i][k] = column[i]
		}
	}
	anchor := place(a3)
	for i := range 3 {
		anchor[i].Add(anchor[i], translation[i])
	}
	return newPartMap(m, anchor)
}

// axisPiecesOnly reports whether every boundary piece of the meridian
// through the axis point q is a line with both ends exactly on the axis
// line (§10.3's axis rule). A circle or arc through q, or a line leaving the
// axis, reports false. Each loop and piece charges budget one step.
func axisPiecesOnly(budget *proofbound.WorkBudget, rings profileRing, q planePoint, axis revolveAxis) (bool, error) {
	for _, ring := range append([]loopRing{rings.outer}, rings.holes...) {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if ring.circle != nil && ring.circle.locate(q) == regionBoundary {
			return false, nil
		}
		for _, arc := range ring.arcs {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if arc.holds(q) == regionBoundary {
				return false, nil
			}
		}
		for _, edge := range ring.edges {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if edge.chord || !onSegment(edge.from, edge.to, q) {
				continue
			}
			if axis.rho(edge.from).Sign() != 0 || axis.rho(edge.to).Sign() != 0 {
				return false, nil
			}
		}
	}
	return true, nil
}
