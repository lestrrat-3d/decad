package revolveseat

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// A tool that a turn of 30 degrees placed has rounded axes, and no exact Revolve in the prism's axes holds it. Its part is
// proven on the nearest Revolve that does, with room for the distance between the two. The part itself keeps the tool's own
// placement (agent-docs/coplanar-contact-design.md §29.6 "A tool that leans").

// lean is how far a tool lies from the nearest Revolve in the prism's axes. Nil stands for a tool that is one.
type lean struct {
	own revolveplan.Payload // the tool, under its own placement
	d   *big.Rat            // the distance of the two linear maps
	e   *big.Rat            // the distance of each point of the tool from its image
}

// room is l's distance of points, zero for nil. The caller must not write to it.
func (l *lean) room() *big.Rat {
	if l == nil {
		return new(big.Rat)
	}
	return l.e
}

// mostLean is the largest d that near takes. The proof holds for any d with d(1+s) < 1/2, so this limit only refuses.
var mostLean = big.NewRat(1, 1e12)

// near returns the nearest Revolve to rp whose axis is one of the prism's three, under the prism's placement, and how far rp
// lies from it. With L the exact map from the axis coordinates of rp into the prism's and G = LᵀL, L lies within |G - I| of a
// turn, which takes the axis to within |G - I| + |a - n| of the prism's axis n. Every point of a full sweep about an axis
// through the anchor is as far from the anchor as its meridian point, so rp lies within d·R + |rest| of the result.
func (in Inset) near(rp revolveplan.Payload) (revolveplan.Payload, *lean, bool) {
	miss := func() (revolveplan.Payload, *lean, bool) { return revolveplan.Payload{}, nil, false }
	basis, round := rp.Basis(), rp.Lift().BasisRound(rp.Basis())
	anchor, ok := rp.Lift().ExactAnchor()
	if !ok || !ExactPrism(in.Prism) || !plainRevolve(rp) || rp.ArcShift != 0 || [3]float64(round[1:]) != ([3]float64{}) {
		return miss()
	}
	at := in.Prism.PlacementOperand()
	axes := [3]r3.Vec{at.Frame.U(), at.Frame.V(), at.Frame.N()}
	var held, l [3][3]*big.Rat
	for k, v := range axes {
		held[k] = [3]*big.Rat{ratOf(v.X), ratOf(v.Y), ratOf(v.Z)}
	}
	if gramGap(held).Sign() != 0 {
		return miss()
	}
	for k, v := range []r3.Vec{basis.W, basis.E0, basis.E1} {
		d := proofarith.DvSub(proofarith.DvTransform(rp.Xform, proofarith.DyVec(v)), proofarith.DyVec(rp.Xform.Translation()))
		if l[k], ok = prismplacement.Coordinates(at, d); !ok {
			return miss()
		}
	}
	j := 0
	for k := range 3 {
		if new(big.Rat).Abs(l[0][k]).Cmp(new(big.Rat).Abs(l[0][j])) > 0 {
			j = k
		}
	}
	sign := l[0][j].Sign()
	off := [3]*big.Rat{l[0][0], l[0][1], l[0][2]}
	off[j] = new(big.Rat).Sub(off[j], big.NewRat(int64(sign), 1))
	d := new(big.Rat).Mul(big.NewRat(2, 1), rootUp(gramGap(l)))
	d.Add(d, rootUp(dot3(off, off)))
	if d.Cmp(mostLean) > 0 {
		return miss()
	}
	u, v, ok := planeAlong(rp, axes[j].Scale(float64(sign)), axes[(j+1)%3])
	if !ok {
		return miss()
	}
	a, ok := prismplacement.Coordinates(at, proofarith.DvSub(proofarith.DvTransform(rp.Xform, anchor),
		proofarith.DvTransform(at.Xform, proofarith.DyVec(at.Frame.Origin()))))
	if !ok {
		return miss()
	}
	// The plane's origin is the float nearest to the one that puts the anchor in its place.
	from, us, vs := vec3(at.Frame.Origin()), vec3(u), vec3(v)
	var o [3]float64
	var rest [3]*big.Rat
	for c := range 3 {
		want := new(big.Rat).Add(from[c], dot3(a, [3]*big.Rat{held[0][c], held[1][c], held[2][c]}))
		want.Sub(want, new(big.Rat).Mul(us[c], ratOf(rp.Ax.AU)))
		want.Sub(want, new(big.Rat).Mul(vs[c], ratOf(rp.Ax.AV)))
		o[c], _ = want.Float64()
		if proofbound.IsNonFinite(o[c]) {
			return miss()
		}
		rest[c] = want.Sub(want, ratOf(o[c]))
	}
	origin := r3.NewVec(o[0], o[1], o[2])
	frame, err := r3.NewFrame(origin, u, v)
	m, ok := readLoop(rp)
	if err != nil || !ok || frame.Origin() != origin || frame.U() != u || frame.V() != v {
		return miss()
	}
	far, ok := m.radius()
	if !ok {
		return miss() // a part of the meridian is not read, so nothing bounds how far the turn takes it
	}
	e := new(big.Rat).Mul(d, far)
	e.Add(e, rootUp(dot3(rest, rest)))
	if e.Sign() == 0 {
		return miss() // rp is such a Revolve itself
	}
	if e = ratOf(proofbound.RatFloatUp(e)); e == nil {
		return miss()
	}
	out := rp
	out.Frame, out.OriginRest, out.Xform, out.AxisVec = frame, r3.Vec{}, at.Xform, r3.Vec{}
	return out, &lean{own: rp, d: ratOf(proofbound.RatFloatUp(d)), e: e}, true
}

func vec3(v r3.Vec) [3]*big.Rat { return [3]*big.Rat{ratOf(v.X), ratOf(v.Y), ratOf(v.Z)} }

func dot3(a, b [3]*big.Rat) *big.Rat {
	out := new(big.Rat)
	for i := range a {
		out.Add(out, new(big.Rat).Mul(a[i], b[i]))
	}
	return out
}

// gramGap is the sum of the squares of the entries of G - I, with G the products of l's three vectors.
func gramGap(l [3][3]*big.Rat) *big.Rat {
	out := new(big.Rat)
	for i := range l {
		for j := range l {
			g := dot3(l[i], l[j])
			if i == j {
				g.Sub(g, big.NewRat(1, 1))
			}
			out.Add(out, g.Mul(g, g))
		}
	}
	return out
}

// radius bounds how far the meridian reaches from the axis's anchor. An arc counts by its whole circle. ok is false
// where a segment is unread (readSeg): a spline, or an arc or circle that was cut.
func (m meridian) radius() (*big.Rat, bool) {
	most := new(big.Rat)
	take := func(z, r, by *big.Rat) {
		if far := new(big.Rat).Add(by, rootUp(new(big.Rat).Add(new(big.Rat).Mul(z, z), new(big.Rat).Mul(r, r)))); far.Cmp(most) > 0 {
			most = far
		}
	}
	for _, s := range m.segs {
		if s.arc {
			take(s.cz, s.cr, rootUp(s.rMax2))
			continue
		}
		if !s.line {
			return nil, false
		}
		for _, e := range []end{s.start, s.end} {
			take(e.z, e.r, new(big.Rat).Mul(m.charge, big.NewRat(2, 1)))
		}
	}
	return most, true
}

// leaningPart is anyPart for a tool whose placement a rounded turn made. A ball is tried about each axis of its own plane.
func (in Inset) leaningPart(ctx context.Context, op meshbool.OperationKind, tool *topo.Body, rp revolveplan.Payload,
	origins func(role string) []provenance.Ref) (Part, bool, error) {
	readings := []revolveplan.Payload{rp}
	// A circle's parameter may start on the cap itself, where a cap that leans could cut on either side of it.
	if turned, ok := quarterTurned(rp, 1); ok {
		readings = append(readings, turned)
	}
	for u, v, n, k := rp.Frame.U(), rp.Frame.V(), rp.Frame.N(), 0; k < 3; u, v, n, k = v, n, u, k+1 {
		if ball, ok := ballAlong(rp, u, v); ok {
			readings = append(readings, ball)
		}
	}
	for _, own := range readings {
		proxy, l, ok := in.near(own)
		if !ok {
			continue
		}
		node := &topo.Body{Solid: tool.Solid, Origin: tool.Origin, Kind: tool.Kind, Doc: tool.Doc, Lumps: tool.Lumps, Payload: proxy}
		if v, ok, err := in.capOrSide(ctx, op, node, origins, l); err != nil || ok {
			return v, ok, err
		}
	}
	return Part{}, false, ctx.Err()
}

// keep puts v, which part has proven on the nearest Revolve, under the tool's own placement. quarters is quarterTurned's
// number for that Revolve, and tool the node that held it. move is the charge of v's cut ends, which must leave each opening
// its rims. The whole tool takes the names of tool's faces.
func (l *lean) keep(v *Part, tool *topo.Body, quarters int, segs []mseg, move float64) bool {
	own, ok := quarterTurned(l.own, quarters)
	d := ratOf(move)
	if !ok || d == nil || v.Turned.Frame != v.Tool.Frame || v.Turned.Ax.AU != own.Ax.AU || v.Turned.Ax.AV != own.Ax.AV ||
		v.Turned.Ax.DU != own.Ax.DU || v.Turned.Ax.DV != own.Ax.DV {
		return false
	}
	for _, i := range v.Discs {
		if i < 0 {
			continue
		}
		width := new(big.Rat).Sub(segs[i].start.r, segs[i].end.r)
		if width.Abs(width).Cmp(new(big.Rat).Mul(d, big.NewRat(2, 1))) <= 0 {
			return false
		}
		for _, r := range []*big.Rat{segs[i].start.r, segs[i].end.r} {
			if r.Sign() != 0 && new(big.Rat).Abs(r).Cmp(d) <= 0 {
				return false
			}
		}
	}
	names := make([][]provenance.Ref, len(own.Profile.Outer.Segments))
	for i := range names {
		var err error
		if names[i], ok, err = revolveplan.SourceFace(tool, v.Tool, prismcells.Origin{Segment: i, Hole: -1}); err != nil || !ok {
			return false
		}
	}
	v.Turned.Frame, v.Turned.OriginRest, v.Turned.Xform, v.Turned.AxisVec = own.Frame, own.OriginRest, own.Xform, r3.Vec{}
	own.SourceSideOrigins = [][][]provenance.Ref{names}
	v.Tool, v.Leans = own, true
	return true
}
