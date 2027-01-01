package decad

import (
	"cmp"
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/closedstep"
	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/facedeparture"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Root ownership is needed to authenticate the private body payload and face node.
func init() {
	closedstep.Reader = readClosedSurface
	closedstep.StandInReader = readWritten
}

// keepWritten gives result, the mesh of a Cut that left a cavity inside a, the recipe of the exact record of that Cut,
// which the STEP writer and the area readings read (agent-docs/step-export-design.md §9). It builds nothing now. No image of result
// takes the recipe: a move rounds the mesh one step at a time and the record by its composed transform.
func (result *Body) keepWritten(ctx context.Context, a, b *Body, ref producerID) {
	if _, faceted := ownNode(result).ReadPayload().(facetedPayload); !faceted || len(result.Shells()) < 2 {
		return
	}
	operandA, operandB := ownNode(a), ownNode(b)
	target, tool := operandA.ReadPayload(), operandB.ReadPayload()
	result.written = &cutShape{values: ctx, build: func(ctx context.Context) (*Body, error) {
		ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), a.n.Doc)
		defer release()
		record, ok, err := prismboolean.TryRoundCavityCut(ctx, target, tool)
		if err != nil || !ok {
			return nil, cmp.Or(err, ErrUnsupported)
		}
		body, err := stackedrecord.Build(ctx, envOf(a.n.Doc, ref), record, stackedrecord.OwnPlan{})
		if err != nil {
			return nil, err
		}
		// The record's faces take the operands' names, by which Face.Area finds the face it reads.
		if err := boolupstream.Attach(ctx, meshbool.OpCut, body, operandA, operandB); err != nil {
			return nil, err
		}
		return bodyHandle(body), nil
	}}
}

// readWritten is the exact body the STEP writer writes in place of body. A record whose shells or volume the body
// disproves is not written.
func readWritten(ctx context.Context, body any) (any, bool, error) {
	b, ok := body.(*Body)
	if !ok || b == nil || b.written == nil {
		return nil, false, nil
	}
	record, err := b.shapeOf(ctx, b.written)
	if err != nil || record == b {
		return nil, false, err
	}
	held, heldErr := b.Volume()
	exact, exactErr := record.Volume()
	if heldErr != nil || exactErr != nil || len(record.Lumps()) != len(b.Lumps()) || len(record.Shells()) != len(b.Shells()) ||
		!measurement.IntervalsMeet(held.Value.Base(), held.Bound.Base(), exact.Value.Base(), exact.Bound.Base()) {
		return nil, false, ctx.Err()
	}
	return record, true, nil
}

// writtenRecord is the exact record of b's cavity that the area readings take, or nil. It needs b's private recipe
// (Body.written), and reads it through readWritten, which drops a record that b's volume or shells disprove.
func (b *Body) writtenRecord() *Body {
	record, ok, err := readWritten(context.Background(), b)
	if !ok || err != nil {
		return nil
	}
	exact, _ := record.(*Body)
	return exact
}

// writtenArea is the area of the face of f's body's exact record that carries f's names. It needs the root handles of
// both bodies, and calls topobuild.SameOrigins to match the names. ok is false where f's names pick no single face of either.
func (f *Face) writtenArea() (Measurement, bool) {
	if f.n.Body == nil {
		return Measurement{}, false
	}
	b := bodyHandle(f.n.Body)
	if b == nil || b.written == nil || f.n.Body != bodyIdentityNode(b) {
		return Measurement{}, false
	}
	record := b.writtenRecord()
	if record == nil {
		return Measurement{}, false
	}
	named := 0
	for _, g := range b.Faces() {
		if topobuild.SameOrigins(g.n.Origins, f.n.Origins) {
			named++
		}
	}
	var match *Face
	for _, g := range record.Faces() {
		if topobuild.SameOrigins(g.n.Upstream, f.n.Origins) {
			if match != nil {
				return Measurement{}, false
			}
			match = g
		}
	}
	if named != 1 || match == nil {
		return Measurement{}, false
	}
	exact, err := match.Area()
	return exact, err == nil
}

func readClosedSurface(ctx context.Context, body, face any) (closedstep.Coverage, bool, error) {
	if err := ctx.Err(); err != nil {
		return closedstep.Coverage{}, false, err
	}
	b, ok := body.(*Body)
	if !ok || b == nil {
		return closedstep.Coverage{}, false, nil
	}
	f, ok := face.(*Face)
	if !ok || f == nil {
		return closedstep.Coverage{}, false, nil
	}
	faces := b.Faces()
	shells := b.Shells()
	if !b.IsSolid() || b.n.Kind != topo.BodySolid || len(b.Lumps()) != 1 || len(shells) != 1 || shells[0].IsVoid() || shells[0].IsOpen() || len(faces) != 1 || faces[0] != f || len(b.Edges()) != 0 || len(f.Loops()) != 0 {
		return closedstep.Coverage{}, false, nil
	}
	rp, ok := ownNode(b).ReadPayload().(revolveplan.Payload)
	if !ok || !rp.Full || rp.SurfaceResult || rp.OutlineDelta() != 0 || rp.SectionWhole ||
		!rp.Xform.IsValid() || !proofbound.FiniteVec(rp.Xform.Translation()) ||
		rp.Ax.AUBound != 0 || rp.Ax.AVBound != 0 || rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 ||
		rp.Ax.RadialAdmitAllow != 0 || rp.Ax.Snap != (revolveaxis.SnapAllow{}) {
		return closedstep.Coverage{}, false, nil
	}
	if proof.FloatRat(rp.Ax.AU) == nil || proof.FloatRat(rp.Ax.AV) == nil || proof.FloatRat(rp.Ax.DU) == nil || proof.FloatRat(rp.Ax.DV) == nil || proof.FloatRat(rp.Ax.SnapTol) == nil || rp.Ax.SnapTol < 0 {
		return closedstep.Coverage{}, false, nil
	}
	lo, hi := rp.Den.Phi0, rp.Den.Phi1
	if lo.Span != nil || hi.Span != nil || lo.Rad == nil || hi.Rad == nil || lo.Turn == nil || hi.Turn == nil || lo.Rad.Cmp(hi.Rad) != 0 || new(big.Rat).Sub(hi.Turn, lo.Turn).Cmp(big.NewRat(1, 1)) != 0 {
		return closedstep.Coverage{}, false, nil
	}
	gap, ok := facedeparture.TagGapOf(&f.n)
	if !ok {
		return closedstep.Coverage{}, false, nil
	}
	if gap != 0 || rp.Xform.Basis() != r3.Identity().Basis() {
		c, ok, err := placedClosedSurface(ctx, b, f, rp, gap)
		c.Gap = gap
		return c, ok, err
	}
	if tag, ok := f.Surface().(Torus); ok {
		rec, ok, err := rp.CompleteRing(ctx)
		if !ok || err != nil {
			return closedstep.Coverage{}, false, err
		}
		x, xok := rec.Center[0].Float64()
		y, yok := rec.Center[1].Float64()
		z, zok := rec.Center[2].Float64()
		major, mok := rec.Major.Float64()
		minor, nok := rec.Minor.Float64()
		if !xok || !yok || !zok || !mok || !nok || math.IsInf(x, 0) || math.IsInf(y, 0) || math.IsInf(z, 0) || math.IsInf(major, 0) || math.IsInf(minor, 0) {
			return closedstep.Coverage{}, false, nil
		}
		center := r3.NewVec(x, y, z)
		ma, maok := stitchflux.RatMillimetres(tag.Major)
		mi, miok := stitchflux.RatMillimetres(tag.Minor)
		if !maok || !miok || ma.Cmp(rec.Major.Rat()) != 0 || mi.Cmp(rec.Minor.Rat()) != 0 || center != tag.Center || tag.Axis != rec.Axis {
			return closedstep.Coverage{}, false, nil
		}
		ref := r3.NewVec(1, 0, 0)
		if rec.Axis.X != 0 {
			ref = r3.NewVec(0, 1, 0)
		}
		return closedstep.Coverage{Ring: true, Center: center, Axis: rec.Axis, Reference: ref, Major: major, Minor: minor}, true, nil
	}
	p, ok := contactround.SphereAtPose(ownNode(b), r3.Identity())
	if !ok || p.Face != &f.n {
		return closedstep.Coverage{}, false, nil
	}
	x, xok := p.Center[0].Float64()
	y, yok := p.Center[1].Float64()
	z, zok := p.Center[2].Float64()
	radius, rok := p.Radius.Float64()
	if !xok || !yok || !zok || !rok || math.IsInf(x, 0) || math.IsInf(y, 0) || math.IsInf(z, 0) || math.IsInf(radius, 0) || radius <= 0 {
		return closedstep.Coverage{}, false, nil
	}
	tag, ok := f.Surface().(Sphere)
	if !ok {
		return closedstep.Coverage{}, false, nil
	}
	r, rok := stitchflux.RatMillimetres(tag.Radius)
	center := r3.NewVec(x, y, z)
	if !rok || tag.Center != center || r.Cmp(p.Radius.Rat()) != 0 {
		return closedstep.Coverage{}, false, nil
	}
	if !rp.ProvesSimple(ctx) {
		return closedstep.Coverage{}, false, ctx.Err()
	}
	return closedstep.Coverage{Center: center, Radius: radius}, true, nil
}

// placedClosedSurface reads a complete ring or ball that a turn, a mirror or a rounded shift placed. The record proves
// the complete surface before the placement, and the placed tag states it, gap (facedeparture.TagGapOf) away from the
// placed record.
func placedClosedSurface(ctx context.Context, b *Body, f *Face, rp revolveplan.Payload, gap float64) (closedstep.Coverage, bool, error) {
	placement := rp.Xform
	switch tag := f.Surface().(type) {
	case Torus:
		rp.Xform = r3.Identity()
		rec, ok, err := rp.CompleteRing(ctx)
		if !ok || err != nil {
			return closedstep.Coverage{}, false, err
		}
		major, okMajor := stitchflux.RatMillimetres(tag.Major)
		minor, okMinor := stitchflux.RatMillimetres(tag.Minor)
		across := tag.Axis.Cross(r3.NewVec(1, 0, 0))
		if math.Abs(tag.Axis.X) > 0.5 {
			across = tag.Axis.Cross(r3.NewVec(0, 1, 0))
		}
		ref, okRef := across.Normalize()
		if !okMajor || !okMinor || !okRef {
			return closedstep.Coverage{}, false, nil
		}
		ma, _ := major.Float64()
		mi, _ := minor.Float64()
		if !tagFollows(placement, rec.Center, rec.Axis, tag.Center, tag.Axis, ma+mi, gap) {
			return closedstep.Coverage{}, false, nil
		}
		return closedstep.Coverage{Ring: true, Placed: true, Center: tag.Center, Axis: tag.Axis, Reference: ref, Major: ma, Minor: mi}, true, nil
	case Sphere:
		p, ok := contactround.SphereRecord(ownNode(b))
		radius, okRadius := stitchflux.RatMillimetres(tag.Radius)
		if !ok || !okRadius || p.Face != &f.n || !rp.ProvesSimple(ctx) {
			return closedstep.Coverage{}, false, ctx.Err()
		}
		r, _ := radius.Float64()
		if !tagFollows(placement, p.Center, r3.Vec{}, tag.Center, r3.Vec{}, r, gap) {
			return closedstep.Coverage{}, false, nil
		}
		return closedstep.Coverage{Placed: true, Center: tag.Center, Radius: r}, true, nil
	}
	return closedstep.Coverage{}, false, nil
}

// tagFollows reports false where a tag cannot be the image of the record's surface under the record's placement: its
// centre and, for a ring, its axis line lie farther off, over the surface's reach, than gap and the rounding of one
// placement. It only refuses a face of another body; gap is what proves the distance.
func tagFollows(placement r3.Transform, centre proof.DyV3, axis, tagCentre, tagAxis r3.Vec, reach, gap float64) bool {
	x, _ := centre[0].Float64()
	y, _ := centre[1].Float64()
	z, _ := centre[2].Float64()
	at := r3.NewVec(x, y, z)
	placed := placement.ApplyDir(axis)
	tilt := min(tagAxis.Sub(placed).Len(), tagAxis.Add(placed).Len())
	off := tagCentre.Sub(placement.Apply(at)).Len() + reach*tilt
	return off <= gap+0x1p-44*(at.Len()+placement.Translation().Len()+reach)
}
