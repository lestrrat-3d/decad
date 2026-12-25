package revolveseat

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// BallPair reduces a Boolean of two full Revolves, one of them a ball whose centre lies on the other's axis, through
// the common-axis reduction: the ball is the same solid about that axis, so it is restated in the other's plane
// (agent-docs/coplanar-contact-design.md §29.5). The results are revolveplan.PrepareCommonAxis's.
func BallPair(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) (revolveplan.Payload, bool, bool, error) {
	ra, aok := a.Payload.(revolveplan.Payload)
	rb, bok := b.Payload.(revolveplan.Payload)
	if !aok || !bok || a.Kind != topo.BodySolid || b.Kind != topo.BodySolid || !a.Solid || !b.Solid {
		return revolveplan.Payload{}, false, false, nil
	}
	first, second, ok, err := ballInto(ctx, ra, rb)
	if err == nil && !ok {
		second, first, ok, err = ballInto(ctx, rb, ra)
	}
	if err != nil || !ok {
		return revolveplan.Payload{}, false, false, err
	}
	return revolveplan.ReduceCommonAxis(ctx, op, first, second, func(origin prismcells.Origin) ([]provenance.Ref, bool, error) {
		if origin.IsB {
			return revolveplan.SourceFace(b, second, origin)
		}
		return revolveplan.SourceFace(a, first, origin)
	})
}

// ballInto restates the ball in other's plane and about other's axis, and returns it with other. Both planes must be
// exactly orthonormal, and the ball's centre must lie exactly on other's axis. Each point of the ball's meridian keeps
// its distance from the centre along the axis and across it, turned end for end where the two meridians lie on
// opposite sides of their axes, which a ball allows.
func ballInto(ctx context.Context, ball, other revolveplan.Payload) (revolveplan.Payload, revolveplan.Payload, bool, error) {
	miss := func() (revolveplan.Payload, revolveplan.Payload, bool, error) {
		return revolveplan.Payload{}, revolveplan.Payload{}, false, nil
	}
	if !plainRevolve(ball) || !plainRevolve(other) || ball.Xform != other.Xform || !unitFrame(other) {
		return miss()
	}
	m, okM := readMeridian(ball)
	o, okO := readMeridian(other)
	if !okM || !okO {
		return miss()
	}
	centre, ok := ballCentre(ball, m)
	if !ok {
		return miss()
	}
	_, ballSide, okB := m.reach(ball, m.runStart.z, m.runEnd.z)
	_, otherSide, okS := o.reach(other, o.runStart.z, o.runEnd.z)
	if !okB || !okS || ballSide == 0 || otherSide == 0 {
		return miss()
	}
	// The centre in other's plane coordinates, which must hold it exactly.
	from, to := ball.Frame, other.Frame
	cu, cv := proofarith.MustDyOf(centre.U), proofarith.MustDyOf(centre.V)
	at := proofarith.DvAdd(proofarith.DyVec(from.Origin()),
		proofarith.DvAdd(proofarith.DvScale(proofarith.DyVec(from.U()), cu), proofarith.DvScale(proofarith.DyVec(from.V()), cv)))
	d := proofarith.DvSub(at, proofarith.DyVec(to.Origin()))
	tu, tv := proofarith.DyVec(to.U()), proofarith.DyVec(to.V())
	pu, okU := proofarith.DvDot(d, tu).Float64()
	pv, okV := proofarith.DvDot(d, tv).Float64()
	if !okU || !okV || !proofarith.DvDot(d, proofarith.DvCross(tu, tv)).IsZero() {
		return miss()
	}
	zc, rc := o.chart(pointOf(sectionrecord.Point2{U: pu, V: pv}))
	if rc.Sign() != 0 {
		return miss()
	}
	z0, _ := m.chart(pointOf(centre))
	turn := big.NewRat(int64(ballSide*otherSide), 1)
	exact := true
	move := func(p sectionrecord.Point2) sectionrecord.Point2 {
		z, r := m.chart(pointOf(p))
		z.Sub(z, z0).Mul(z, turn).Add(z, zc)
		r.Mul(r, turn)
		u := new(big.Rat).Add(o.au, new(big.Rat).Sub(new(big.Rat).Mul(z, o.du), new(big.Rat).Mul(r, o.dv)))
		v := new(big.Rat).Add(o.av, new(big.Rat).Add(new(big.Rat).Mul(z, o.dv), new(big.Rat).Mul(r, o.du)))
		uf, _ := u.Float64()
		vf, _ := v.Float64()
		exact = exact && proofarith.RationalFloatError(u, uf) == 0 && proofarith.RationalFloatError(v, vf) == 0
		return sectionrecord.Point2{U: uf, V: vf}
	}
	out := ball
	out.Profile.Outer.Segments = make([]sectionrecord.CurveSegment, len(ball.Profile.Outer.Segments))
	for i, seg := range ball.Profile.Outer.Segments {
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			s.Start, s.End = move(s.Start), move(s.End)
			out.Profile.Outer.Segments[i] = s
		case sectionrecord.ArcSeg:
			s.Center, s.Start, s.End = move(s.Center), move(s.Start), move(s.End)
			out.Profile.Outer.Segments[i] = s
		default:
			return miss()
		}
	}
	if !exact {
		return miss()
	}
	line := revolveaxis.Line2{AU: other.Ax.AU, AV: other.Ax.AV, DU: other.Ax.DU, DV: other.Ax.DV}
	ax, _, err := revolveplan.ResolveAxisSide(ctx, out.Profile, line, freeform.NewFreeformWork())
	if err := ctx.Err(); err != nil {
		return revolveplan.Payload{}, revolveplan.Payload{}, false, err
	}
	if err != nil || ax != other.Ax && !sameLine(ax, other.Ax) {
		//nolint:nilerr // An unresolved axis side is an admission miss; cancellation returned above.
		return miss()
	}
	out.Frame, out.Ax, out.RadialProof, out.AxisVec = to, other.Ax, other.Ax.RadialProof, other.AxisVec
	// A whole turn sweeps the same solid from any start in either direction, and an axis that was turned to face its
	// profile records its turn from -2π to 0.
	out.Phi0, out.Phi1, out.Den = other.Phi0, other.Phi1, other.Den
	return out, other, true, nil
}

// unitFrame reports that rp's plane has exactly unit, exactly square axes.
func unitFrame(rp revolveplan.Payload) bool {
	one, u, v := proofarith.MustDyOf(1), proofarith.DyVec(rp.Frame.U()), proofarith.DyVec(rp.Frame.V())
	return proofarith.DyCmp(proofarith.DvDot(u, u), one) == 0 && proofarith.DyCmp(proofarith.DvDot(v, v), one) == 0 &&
		proofarith.DvDot(u, v).IsZero()
}
