package revolveseat

import (
	"context"
	"errors"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// errRounds reports a meridian that cannot be stated exactly in another plane.
var errRounds = fmt.Errorf("%w: a restated meridian is not exact", decaderr.ErrUnsupported)

// TurnedPair reduces a Boolean of two full Revolves about one line of space through the common-axis reduction, where
// their planes, placements, axis anchors or axis directions differ: one meridian is restated in the other's plane
// (agent-docs/coplanar-contact-design.md §29.5). The results are revolveplan.PrepareCommonAxis's.
func TurnedPair(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) (revolveplan.Payload, bool, bool, error) {
	pair, ok, err := restatePair(ctx, a, b)
	if err != nil || !ok {
		return revolveplan.Payload{}, false, false, err
	}
	// The restated meridian cuts a line at a point the other record states, so ReduceRing restates that loop exactly.
	return revolveplan.ReduceRing(ctx, op, pair.first, pair.second, pair.source)
}

// Pieces is revolveplan.ReducePieces over two full Revolves about one line of space, drawn in one frame or restated as
// TurnedPair restates them.
func Pieces(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) ([]revolveplan.Payload, bool, error) {
	ra, aok := a.Payload.(revolveplan.Payload)
	rb, bok := b.Payload.(revolveplan.Payload)
	if !aok || !bok || a.Kind != topo.BodySolid || b.Kind != topo.BodySolid || !a.Solid || !b.Solid {
		return nil, false, nil
	}
	pieces, ok, err := revolveplan.ReducePieces(ctx, op, ra, rb, func(origin prismcells.Origin) ([]provenance.Ref, bool, error) {
		if origin.IsB {
			return revolveplan.SourceFace(b, rb, origin)
		}
		return revolveplan.SourceFace(a, ra, origin)
	})
	if err != nil || ok {
		return pieces, ok, err
	}
	pair, ok, err := restatePair(ctx, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	return revolveplan.ReducePieces(ctx, op, pair.first, pair.second, pair.source)
}

// restatedPair is two Revolves' records in one plane, about one recorded axis, and the faces their segments come from.
type restatedPair struct {
	first, second revolveplan.Payload
	source        func(prismcells.Origin) ([]provenance.Ref, bool, error)
}

// restatePair restates one of two full Revolves about one line of space in the other's plane. ok is false for a miss.
func restatePair(ctx context.Context, a, b *topo.Body) (restatedPair, bool, error) {
	ra, aok := a.Payload.(revolveplan.Payload)
	rb, bok := b.Payload.(revolveplan.Payload)
	if !aok || !bok || a.Kind != topo.BodySolid || b.Kind != topo.BodySolid || !a.Solid || !b.Solid {
		return restatedPair{}, false, nil
	}
	first, reversedA := ra, false
	second, reversedB, ok, err := turnedInto(ctx, rb, ra)
	if err == nil && !ok {
		second = rb
		first, reversedA, ok, err = turnedInto(ctx, ra, rb)
	}
	if err != nil || !ok {
		return restatedPair{}, false, err
	}
	source := func(origin prismcells.Origin) ([]provenance.Ref, bool, error) {
		body, record, reversed := a, ra, reversedA
		if origin.IsB {
			body, record, reversed = b, rb, reversedB
		}
		if reversed {
			// The restated walk runs backwards; the faces keep the source's own order.
			origin.Segment = len(record.Profile.Outer.Segments) - 1 - origin.Segment
		}
		return revolveplan.SourceFace(body, record, origin)
	}
	return restatedPair{first: first, second: second, source: source}, true, nil
}

// turnedInto restates rp in other's plane, placement and axis. Both must be exactly orthonormal and the two axes
// exactly one line. A meridian point keeps its place along the line and its distance from it. Where the two axes point
// opposite ways that is a mirror image in the plane, so the loop is walked backwards to keep its winding: segment i
// becomes segment n-1-i, and the first bool is true. The second is false for a miss.
func turnedInto(ctx context.Context, rp, other revolveplan.Payload) (revolveplan.Payload, bool, bool, error) {
	miss := func() (revolveplan.Payload, bool, bool, error) { return revolveplan.Payload{}, false, false, ctx.Err() }
	if !plainRevolve(rp) || !plainRevolve(other) {
		return miss()
	}
	from, okF := readAxisLine(rp)
	to, okT := readAxisLine(other)
	if !okF || !okT {
		return miss()
	}
	offset := proofarith.DvSub(from.at, to.at)
	if !proofarith.DvIsZero(proofarith.DvCross(offset, to.along)) {
		return miss()
	}
	turn, reversed := big.NewRat(1, 1), false
	switch {
	case proofarith.DvEqual(from.along, to.along):
	case proofarith.DvEqual(from.along, proofarith.DvScale(to.along, proofarith.MustDyOf(-1))):
		turn, reversed = big.NewRat(-1, 1), true
	default:
		return miss()
	}
	start := proofarith.DvDot(offset, to.along).Rat()
	move := func(p sectionrecord.Point2) (sectionrecord.Point2, error) {
		q := pointOf(p)
		if !q.ok() {
			return sectionrecord.Point2{}, errRounds
		}
		z, r := from.chart.chart(q)
		z.Mul(z, turn).Add(z, start)
		moved, exact := to.chart.unchart(z, r)
		if !exact {
			return sectionrecord.Point2{}, errRounds
		}
		return moved, nil
	}
	loop, err := moveLoop(ctx, rp.Profile.Outer, move, reversed)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return miss()
	}
	if err != nil {
		return revolveplan.Payload{}, false, false, err
	}
	out := rp
	out.Profile.Outer = loop
	line := revolveaxis.Line2{AU: other.Ax.AU, AV: other.Ax.AV, DU: other.Ax.DU, DV: other.Ax.DV}
	ax, _, err := revolveplan.ResolveAxisSide(ctx, out.Profile, line, freeform.NewFreeformWork())
	if err != nil || !sameLine(ax, other.Ax) {
		// An unresolved axis side is an admission miss.
		return miss()
	}
	out.OriginRest = other.OriginRest
	out.Frame, out.Xform, out.Ax, out.RadialProof, out.AxisVec = other.Frame, other.Xform, ax, ax.RadialProof, other.AxisVec
	// A whole turn sweeps the same solid from any start in either direction.
	out.Phi0, out.Phi1, out.Den = other.Phi0, other.Phi1, other.Den
	return out, reversed, true, nil
}

// moveLoop restates a loop under move, walked backwards where reversed is set.
func moveLoop(ctx context.Context, loop sectionrecord.LoopRecord, move func(sectionrecord.Point2) (sectionrecord.Point2, error),
	reversed bool) (sectionrecord.LoopRecord, error) {
	if reversed {
		return prismcells.RewindExactLoop(proofbound.NewWorkBudget(ctx), loop, move)
	}
	out := loop
	out.Segments = make([]sectionrecord.CurveSegment, len(loop.Segments))
	for i, seg := range loop.Segments {
		var errs [3]error
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			s.Start, errs[0] = move(s.Start)
			s.End, errs[1] = move(s.End)
			out.Segments[i] = s
		case sectionrecord.ArcSeg:
			s.Center, errs[0] = move(s.Center)
			s.Start, errs[1] = move(s.Start)
			s.End, errs[2] = move(s.End)
			out.Segments[i] = s
		case sectionrecord.CircleSeg:
			s.Center, errs[0] = move(s.Center)
			out.Segments[i] = s
		default:
			return sectionrecord.LoopRecord{}, errRounds
		}
		if err := errors.Join(errs[:]...); err != nil {
			return sectionrecord.LoopRecord{}, err
		}
	}
	return out, nil
}

// axisLine is a Revolve's axis in space: the exact place of its anchor and its exact unit direction, with the chart
// of the meridian plane about it.
type axisLine struct {
	at, along proofarith.DyV3
	chart     meridian
}

// readAxisLine reads the axis of rp, whose plane and placement must be exactly orthonormal, so that the chart keeps
// every distance and the turn keeps every radius.
func readAxisLine(rp revolveplan.Payload) (axisLine, bool) {
	c := meridian{au: ratOf(rp.Ax.AU), av: ratOf(rp.Ax.AV), du: ratOf(rp.Ax.DU), dv: ratOf(rp.Ax.DV)}
	if c.au == nil || c.av == nil || c.du == nil || c.dv == nil ||
		(point{u: c.du, v: c.dv}).norm2().Cmp(big.NewRat(1, 1)) != 0 || !unitFrame(rp) || !unitPlacement(rp) {
		return axisLine{}, false
	}
	inPlane := func(u, v float64) proofarith.DyV3 {
		return proofarith.DvAdd(proofarith.DvScale(proofarith.DyVec(rp.Frame.U()), proofarith.MustDyOf(u)),
			proofarith.DvScale(proofarith.DyVec(rp.Frame.V()), proofarith.MustDyOf(v)))
	}
	at := proofarith.DvTransform(rp.Xform, proofarith.DvAdd(trueOrigin(rp), inPlane(rp.Ax.AU, rp.Ax.AV)))
	along := proofarith.DvSub(proofarith.DvTransform(rp.Xform, inPlane(rp.Ax.DU, rp.Ax.DV)), proofarith.DyVec(rp.Xform.Translation()))
	return axisLine{at: at, along: along, chart: c}, true
}

// trueOrigin is the origin of rp's plane before the placement, exactly.
func trueOrigin(rp revolveplan.Payload) proofarith.DyV3 {
	return proofarith.DvAdd(proofarith.DyVec(rp.Frame.Origin()), proofarith.DyVec(rp.OriginRest))
}

// unitPlacement reports that rp's placement keeps every length and angle exactly.
func unitPlacement(rp revolveplan.Payload) bool {
	one, basis := proofarith.MustDyOf(1), rp.Xform.Basis()
	axes := [3]proofarith.DyV3{proofarith.DyVec(basis.EX), proofarith.DyVec(basis.EY), proofarith.DyVec(basis.EZ)}
	for i, x := range axes {
		if proofarith.DyCmp(proofarith.DvDot(x, x), one) != 0 || !proofarith.DvDot(x, axes[(i+1)%3]).IsZero() {
			return false
		}
	}
	return true
}

// unchart is the plane point at axis coordinate z and distance r from the axis, and whether its floats hold it exactly.
func (m meridian) unchart(z, r *big.Rat) (sectionrecord.Point2, bool) {
	u := new(big.Rat).Sub(new(big.Rat).Mul(z, m.du), new(big.Rat).Mul(r, m.dv))
	v := new(big.Rat).Add(new(big.Rat).Mul(z, m.dv), new(big.Rat).Mul(r, m.du))
	u.Add(u, m.au)
	v.Add(v, m.av)
	uf, _ := u.Float64()
	vf, _ := v.Float64()
	return sectionrecord.Point2{U: uf, V: vf},
		proofarith.RationalFloatError(u, uf) == 0 && proofarith.RationalFloatError(v, vf) == 0
}
