package revolveseat

import (
	"context"
	"errors"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// ChamferedCut removes a full Revolve from a round prism with chamfered caps, by reading the prism as the Revolve of its
// meridian and handing the pair to the common-axis reduction (agent-docs/coplanar-contact-design.md §29.16). ok is false
// where the pair is not admitted or the result has no exact record; another route must then answer.
func ChamferedCut(ctx context.Context, target, tool *topo.Body) (revolveplan.Payload, bool, error) {
	rp, ok := tool.Payload.(revolveplan.Payload)
	if !ok || !tool.Solid || tool.Kind != topo.BodySolid || !plainRevolve(rp) || rp.SectionDelta != 0 {
		return revolveplan.Payload{}, false, nil
	}
	stand, ok, err := chamferedRevolve(ctx, target, rp)
	if err != nil || !ok {
		return revolveplan.Payload{}, false, err
	}
	// The stand-in has no faces of its own: its record holds the prism's names (revolveplan.SourceFace).
	host := &topo.Body{Solid: true, Kind: topo.BodySolid, Payload: stand}
	part, admitted, empty, err := revolveplan.PrepareCommonAxis(ctx, meshbool.OpCut, host, tool)
	if err == nil && !admitted {
		part, admitted, empty, err = TurnedPair(ctx, meshbool.OpCut, host, tool)
	}
	// A meridian that sketch cannot record exactly is a miss.
	if errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrUnrecordableProfile) {
		return revolveplan.Payload{}, false, ctx.Err()
	}
	if err != nil || !admitted || empty || part.SectionDelta != 0 || part.ArcShift != 0 {
		return revolveplan.Payload{}, false, err
	}
	return part, true, nil
}

// chamferedRevolve is the Revolve that a cap-chamfered round prism is: the meridian of its axis, caps, chamfers and
// wall, in a plane through its axis, swept as turn is. ok is false unless the prism is one whole circle with no hole,
// its levels carry no displacement, and every meridian corner is a float.
func chamferedRevolve(ctx context.Context, b *topo.Body, turn revolveplan.Payload) (revolveplan.Payload, bool, error) {
	miss := func() (revolveplan.Payload, bool, error) { return revolveplan.Payload{}, false, ctx.Err() }
	cbp, ok := b.Payload.(capblend.Payload)
	if !ok || !b.Solid || b.Kind != topo.BodySolid || !cbp.PlainChamfer() || len(cbp.Upstream) != 0 ||
		cbp.Z0Delta != 0 || cbp.Z1Delta != 0 || cbp.Z1Denoted != (prismplacement.LevelDenotation{}) ||
		len(cbp.Profile.Holes) != 0 || len(cbp.Profile.Outer.Segments) != 1 {
		return miss()
	}
	circle, ok := cbp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	f := cbp.Frame
	if !ok || circle.TStart != 0 || circle.TEnd != 1 || !box.CardinalBasis(f.U(), f.V(), f.N()) {
		return miss()
	}
	radius := ratOf(circle.Radius.Mag())
	low, high := ratOf(cbp.Z0), ratOf(cbp.Z1)
	if radius == nil || low == nil || high == nil {
		return miss()
	}

	// The meridian in (level, distance from the axis), counter-clockwise from the axis run, with the role of the prism
	// face each segment lies in.
	type corner struct{ z, r *big.Rat }
	at := []corner{{low, new(big.Rat)}, {high, new(big.Rat)}}
	roles := []string{""}
	// chamfer returns the radius of a cap's rim and the level where its wall starts.
	chamfer := func(s capblend.Setback, level *big.Rat, into int64) (*big.Rat, *big.Rat, bool) {
		dc, ds := ratOf(s.Dc), ratOf(s.Ds)
		if s.DcDelta != 0 || s.DsDelta != 0 || dc == nil || ds == nil || dc.Sign() <= 0 || ds.Sign() <= 0 || dc.Cmp(radius) >= 0 {
			return nil, nil, false
		}
		side := new(big.Rat).Add(level, ds.Mul(ds, big.NewRat(into, 1)))
		return new(big.Rat).Sub(radius, dc), side, true
	}
	wallLow, wallHigh := low, high
	if cbp.EndLoops[0] {
		rim, side, ok := chamfer(cbp.End, high, -1)
		if !ok {
			return miss()
		}
		wallHigh = side
		at = append(at, corner{high, rim})
		roles = append(roles, provenance.RoleCapEnd, fmt.Sprintf("chamferCap(%s,0,0)", capblend.CapNameEnd))
	} else {
		roles = append(roles, provenance.RoleCapEnd)
	}
	at = append(at, corner{wallHigh, radius})
	var rimLow *big.Rat
	if cbp.StartLoops[0] {
		rim, side, ok := chamfer(cbp.Start, low, 1)
		if !ok {
			return miss()
		}
		rimLow, wallLow = rim, side
	}
	at = append(at, corner{wallLow, radius})
	roles = append(roles, "side(0,0)")
	if rimLow != nil {
		at = append(at, corner{low, rimLow})
		roles = append(roles, fmt.Sprintf("chamferCap(%s,0,0)", capblend.CapNameStart))
	}
	roles = append(roles, provenance.RoleCapStart)
	if wallLow.Cmp(wallHigh) >= 0 || len(roles) != len(at) {
		return miss()
	}

	points := make([]sectionrecord.Point2, len(at))
	for i, c := range at {
		u, exactU := c.z.Float64()
		v, exactV := c.r.Float64()
		if !exactU || !exactV {
			return miss()
		}
		points[i] = sectionrecord.Point2{U: u, V: v}
	}

	// The meridian's plane holds the prism's axis as its first direction.
	centre := proofarith.DvAdd(proofarith.DvAdd(proofarith.DyVec(f.Origin()),
		proofarith.DvScale(proofarith.DyVec(f.U()), proofarith.MustDyOf(circle.Center.U))),
		proofarith.DvScale(proofarith.DyVec(f.V()), proofarith.MustDyOf(circle.Center.V)))
	origin, exact := exactVec(centre)
	if !exact {
		return miss()
	}
	frame, err := r3.NewFrame(origin, f.N(), f.U())
	if err != nil || frame.Origin() != origin || frame.U() != f.N() || frame.V() != f.U() {
		return miss()
	}

	profile := momentinput.Profile{}
	names := topobuild.FacesByRole(b)
	sources := make([][]provenance.Ref, len(points))
	for i, p := range points {
		profile.Outer.Segments = append(profile.Outer.Segments, seg(p, points[(i+1)%len(points)]))
		if i == 0 {
			continue // the axis run lies in no face
		}
		face := names[roles[i]]
		if face == nil || len(face.Upstream) != 0 {
			return miss()
		}
		sources[i] = face.Origins
	}
	ax, side, err := revolveplan.ResolveAxisSide(ctx, profile, revolveaxis.Line2{DU: 1}, freeform.NewFreeformWork())
	if err := ctx.Err(); err != nil {
		return revolveplan.Payload{}, false, err
	}
	if err != nil || side != 1 {
		//nolint:nilerr // An unresolved axis side is an admission miss; cancellation returned above.
		return revolveplan.Payload{}, false, nil
	}
	return revolveplan.Payload{
		Profile: profile, Frame: frame, Xform: cbp.Xform, Ax: ax, RadialProof: ax.RadialProof,
		Phi0: turn.Phi0, Phi1: turn.Phi1, Full: turn.Full, Den: turn.Den,
		SourceSideOrigins: [][][]provenance.Ref{sources},
	}, true, nil
}
