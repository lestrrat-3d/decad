package decad

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/conedprism"
	"github.com/lestrrat-3d/decad/internal/crossbore"
	"github.com/lestrrat-3d/decad/internal/crossmesh"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/flatshaft"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessdispatch"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// directBars cuts a round bore through a round shaft's wall, joins round bars
// that cross one of them or keeps the common part of two without a mesh
// (agent-docs/bored-shaft-design.md). The result's own shape states its faces
// exactly. Its second shape is a mesh, under the producer the call reserved, and
// the first reader that needs one builds it: straight from the exact faces, or by
// the Boolean the same call would have run where internal/crossmesh declines. ok
// is false, with nothing changed, where the pair is outside the class or the
// document cannot put a build off; the Boolean then runs as it always has.
func directBars(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body) (*Body, bool, error) {
	out, ok, err := deferredBars(ctx, d, op, a, b, d.producerAt(ctx))
	if !ok || err != nil {
		return nil, false, err
	}
	kind := operationKindForBoolean(op)
	if err := d.commitOperationIn(ctx, nil, kind, operationInputsForBoolean(op, a, b), out, a, b); err != nil {
		return nil, false, err
	}
	return out, true, nil
}

// deferredBars is directBars for a caller that commits the result itself, under the producer ref it reserved: a Hole
// commits its cut as its own operation (tool_combine.go). It stays in root because the build it puts off is kept in
// Body.cut and Body.spare.
func deferredBars(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body, ref producerID) (*Body, bool, error) {
	if !d.n.DefersBuild(ctx) || onMeshes(ctx) {
		return nil, false, nil
	}
	out, ok, err := exactBars(ctx, d, op, a, b, ref)
	if !ok || err != nil {
		return nil, false, err
	}
	main, other := a, b
	if p, ok := ownNode(out).ReadPayload().(boredshaft.Bars); ok && !p.Thicker(ownNode(a)) {
		main, other = b, a
	}
	if op == meshbool.OpUnion && conedprism.Holds(ownNode(b)) {
		main, other = b, a
	}
	parts := []*topo.Body{ownNode(main), ownNode(other)}
	if main.cut != nil {
		parts = append(slices.Clone(main.cut.parts), ownNode(other))
	}
	out.cut = &cutShape{values: ctx, exact: true, parts: parts, drilled: ref,
		build: func(ctx context.Context) (*Body, error) {
			if mesh, err := exactMesh(ctx, d, out, a, b, ref); err == nil || ctx.Err() != nil {
				out.cut.direct.Store(err == nil)
				return mesh, err
			}
			a, b := a, b
			if err := readOperands(ctx, &a, &b); err != nil {
				return nil, err
			}
			cut, err := booleanBody(topo.WithProducer(ctx, ref), op, a, b, ref)
			if err == nil {
				topo.InheritHeldChecks(ctx, ownNode(cut), []*topo.Body{bodyNode(a), bodyNode(b)})
			}
			return cut, err
		},
		ready: func() (*Body, error) { return out.operandIn(context.WithoutCancel(ctx)) },
		floor: func(context.Context) (float64, error) { return 0, nil }}
	out.cut.check = topo.NewHeldCheck(func(ctx context.Context) error {
		_, err := out.operandIn(ctx)
		return err
	})
	out.n.HeldChecks = append(out.n.HeldChecks, out.cut.check)
	out.keepMesh(ctx, op, a, b, ref, booleanConfig{}) // for an operation that refuses the mesh of the exact faces, as Refine does
	return out, true, nil
}

// exactMesh builds the mesh of body, the result of an operation on a and b, straight from its faces.
func exactMesh(ctx context.Context, d *Document, body, a, b *Body, ref producerID) (*Body, error) {
	var mesh *crossmesh.Mesh
	var err error
	switch p := ownNode(body).ReadPayload().(type) {
	case boredshaft.Payload:
		return boredMesh(ctx, d, body, a, b, ref)
	case boredshaft.Drilled:
		mesh, err = tubeMesh(ctx, p, body.cut.parts)
	case boredshaft.Holes:
		mesh, err = holeMesh(ctx, envOf(documentNode(d), ref), p, body.cut.parts)
	case boredshaft.Slant:
		mesh, err = slantMesh(ctx, envOf(documentNode(d), ref), p, body.cut.parts)
	case flatshaft.Payload:
		mesh, err = flatMesh(ctx, p, body.cut.parts)
	case conedprism.Payload:
		mesh, err = conedMesh(ctx, p, body.cut.parts)
	case boredshaft.Bars:
		mesh, err = barsMesh(ctx, p, body.cut.parts)
	case boredshaft.Pipe:
		mesh, err = pipeMesh(ctx, p, body.cut.parts)
	default:
		return nil, ErrUnsupported
	}
	if err != nil {
		return nil, err
	}
	return crossMeshBody(ctx, envOf(documentNode(d), ref), body, mesh)
}

// crossMeshBody publishes the mesh with the record's face origins and operand checks.
func crossMeshBody(ctx context.Context, env topo.Env, body *Body, mesh *crossmesh.Mesh) (*Body, error) {
	out, err := bodyResult(mesh.Body(ctx, env, ownNode(body), nil))
	if err != nil {
		return nil, err
	}
	topo.InheritHeldChecks(ctx, ownNode(out), body.cut.parts)
	return out, nil
}

// holeMesh meshes a prism with a bore across one of its holes. parts are the prism and the bore's tool as they were cut,
// which give the chords. The host is read from the record, which holds where the body stands now.
func holeMesh(ctx context.Context, env topo.Env, p boredshaft.Holes, parts []*topo.Body) (*crossmesh.Mesh, error) {
	host, tool, err := booleaneval.CutChords(ctx, parts[0], parts[1])
	if err != nil {
		return nil, err
	}
	return holeMeshAt(ctx, env, p, tool, host)
}

// holeMeshAt uses the same face mesher with explicitly chosen tool and host chords.
func holeMeshAt(ctx context.Context, env topo.Env, p boredshaft.Holes, tool, host float64) (*crossmesh.Mesh, error) {
	drilling, err := p.Drilling()
	if err != nil {
		return nil, err
	}
	stock, err := crossmesh.HoleHost(ctx, env, p)
	if err != nil {
		return nil, err
	}
	return crossmesh.BuildHole(ctx, drilling, stock, tessdispatch.PrismWallRole, []float64{tool, host})
}

// slantMesh meshes a prism with a slanted hole through it. parts are the prism and the hole's tool as they were cut,
// which give the chords.
func slantMesh(ctx context.Context, env topo.Env, p boredshaft.Slant, parts []*topo.Body) (*crossmesh.Mesh, error) {
	host, tool, err := booleaneval.CutChords(ctx, parts[0], parts[1])
	if err != nil {
		return nil, err
	}
	stock, err := crossmesh.SlantHost(ctx, env, p)
	if err != nil {
		return nil, err
	}
	return crossmesh.BuildSlant(ctx, p, stock, tessdispatch.PrismWallRole, []float64{host, tool})
}

// tubeMesh meshes a bored pipe. parts are the pipe and then the tools of the bores.
func tubeMesh(ctx context.Context, p boredshaft.Drilled, parts []*topo.Body) (*crossmesh.Mesh, error) {
	outer, inner, err := p.Models()
	if err != nil {
		return nil, err
	}
	tol, err := partChords(ctx, parts)
	if err != nil {
		return nil, err
	}
	return crossmesh.BuildTube(ctx, outer, inner, p.Piece, p.Hollow(), tol)
}

// flatMesh meshes a turned shaft with flats. parts are the shaft and then the tools of the flats.
func flatMesh(ctx context.Context, p flatshaft.Payload, parts []*topo.Body) (*crossmesh.Mesh, error) {
	tol, err := partChords(ctx, parts)
	if err != nil {
		return nil, err
	}
	return crossmesh.BuildFlat(ctx, p.Layout(), parts[0], tol[0])
}

// conedMesh meshes a prism with coned ends. parts are the prism and then the tools of the cones and the joined solids. The
// Boolean's mesh of a cone states the chords of both operands together, and so does this one. A joined solid meets no cone, so its
// Boolean states one chord, and the least of them all holds for the body.
func conedMesh(ctx context.Context, p conedprism.Payload, parts []*topo.Body) (*crossmesh.Mesh, error) {
	tol, err := partChords(ctx, parts)
	if err != nil {
		return nil, err
	}
	chord := tol[0] + slices.Min(tol[1:])
	if len(p.Joins) > 0 {
		chord = slices.Min(tol)
	}
	return crossmesh.BuildConed(ctx, p.Layout(), chord)
}

// coarseRatio is how many times the chord of its Booleans a tolerance has to be for Tessellate to mesh a bored pipe anew.
const coarseRatio = 4

// coarseShape is a bored pipe meshed at the chord tolerance whose bits are tol, or nil where that mesh is refused.
type coarseShape struct {
	tol  uint64
	body *Body
}

// coarseMesh is the mesh of b, a bored pipe with exact faces, built at tol itself and not at the chord its Booleans ask
// for (agent-docs/bored-shaft-design.md §8). ok is false where b is not one, where tol is under coarseRatio times that
// chord, or where the mesh at tol is refused; the caller then reads the mesh of the cut.
// It changes nothing any other reader sees.
func (b *Body) coarseMesh(ctx context.Context, tol units.Value, verify Verification) (*Mesh, bool, error) {
	s := b.cut
	if s == nil || !s.exact || s.refused.Load() != nil {
		return nil, false, nil
	}
	p, ok := ownNode(b).ReadPayload().(boredshaft.Drilled)
	if !ok {
		return nil, false, nil
	}
	want, err := sectionrecord.MagnitudeIn(tol, units.Length, units.Millimeter, "the chord tolerance")
	if err != nil {
		return nil, false, nil //nolint:nilerr // the ordinary path reports it
	}
	call := s.call(ctx)
	chords, err := partChords(call, s.parts)
	if err != nil || want < coarseRatio*chords[0] {
		return nil, false, ctx.Err()
	}
	kept := s.coarse.Load()
	if kept == nil || kept.tol != math.Float64bits(want) {
		o, err := b.coarseBody(call, p, want)
		// Where a few lines leave a facet beside a mouth turned over, a third more of them usually do not.
		if err != nil && want*2/3 >= coarseRatio*chords[0] && ctx.Err() == nil {
			o, err = b.coarseBody(call, p, want*2/3)
		}
		// No verification reaches this body, so its check runs here, under the caller's own ctx and not under one that
		// assumes checks.
		if err == nil {
			err = topo.SettleHeldChecks(topo.WithVerifying(ctx), ownNode(o))
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, false, ctxErr
		}
		if err != nil {
			o = nil
		}
		kept = &coarseShape{tol: math.Float64bits(want), body: o}
		s.coarse.Store(kept)
	}
	if kept.body == nil {
		return nil, false, nil
	}
	mesh, err := b.cutMesh(ctx, kept.body, tol, verify)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	if err != nil {
		return nil, false, nil //nolint:nilerr // the mesh of the cut answers
	}
	return mesh, true, nil
}

// coarseBody meshes the bored pipe p, the record of b, with every wall and bore chorded at tol. The body is private to
// coarseMesh and takes no identity of the document.
func (b *Body) coarseBody(ctx context.Context, p boredshaft.Drilled, tol float64) (*Body, error) {
	outer, inner, err := p.Models()
	if err != nil {
		return nil, err
	}
	tols := slices.Repeat([]float64{tol}, len(b.cut.parts))
	mesh, err := crossmesh.BuildTube(ctx, outer, inner, p.Piece, p.Hollow(), tols)
	if err != nil {
		return nil, err
	}
	ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, b.cut.drilled), b.n.Doc)
	defer release()
	o, err := crossMeshBody(ctx, envOf(b.n.Doc, b.cut.drilled), b, mesh)
	if err != nil {
		return nil, err
	}
	o.n.Owner, o.cutOf = b, b
	o.n.SharpWall = o.n.SharpWall || b.n.SharpWall
	o.n.SharpOuter = o.n.SharpOuter || b.n.SharpOuter
	return o, nil
}

// barsMesh meshes joined bars, or the common part of two. parts are the bars, the thickest first.
func barsMesh(ctx context.Context, p boredshaft.Bars, parts []*topo.Body) (*crossmesh.Mesh, error) {
	model, err := p.Model()
	if err != nil {
		return nil, err
	}
	tol, err := partChords(ctx, parts)
	if err != nil {
		return nil, err
	}
	return crossmesh.BuildBars(ctx, model, p.Common, tol)
}

// pipeMesh meshes bored bars. parts are the bars and then the tools of the bores, each with its thickest first.
func pipeMesh(ctx context.Context, p boredshaft.Pipe, parts []*topo.Body) (*crossmesh.Mesh, error) {
	outer, err := p.Outer.Model()
	if err != nil {
		return nil, err
	}
	inner, err := p.Inner.Model()
	if err != nil {
		return nil, err
	}
	bars := 1 + len(p.Outer.Tools)
	if len(parts) != bars+1+len(p.Inner.Tools) {
		return nil, ErrUnsupported
	}
	outerTol, err := partChords(ctx, parts[:bars])
	if err != nil {
		return nil, err
	}
	innerTol, err := partChords(ctx, parts[bars:])
	if err != nil {
		return nil, err
	}
	bar, bore, err := booleaneval.CutChords(ctx, parts[0], parts[bars])
	if err != nil {
		return nil, err
	}
	outerTol[0], innerTol[0] = min(outerTol[0], bar), min(innerTol[0], bore)
	return crossmesh.BuildPipe(ctx, outer, inner, p.Rings, outerTol, innerTol)
}

// partChords are the chord tolerances that the Booleans of the first of parts with each other one ask for: the least of them
// for the first, and then for each other one the least of theirs. The rule reads boxes along the world's axes, so a turned
// tool alone would get a coarser chord than the same tool along an axis.
func partChords(ctx context.Context, parts []*topo.Body) ([]float64, error) {
	first, other := math.Inf(1), math.Inf(1)
	for _, tool := range parts[1:] {
		a, b, err := booleaneval.CutChords(ctx, parts[0], tool)
		if err != nil {
			return nil, err
		}
		first, other = min(first, a), min(other, b)
	}
	return append([]float64{first}, slices.Repeat([]float64{other}, len(parts)-1)...), nil
}

// boredMesh builds the mesh of body, the cut of a by b, straight from its faces, so that a shaft with many bores is
// meshed once. It declines what crossmesh does.
func boredMesh(ctx context.Context, d *Document, body, a, b *Body, ref producerID) (*Body, error) {
	p, ok := ownNode(body).ReadPayload().(boredshaft.Payload)
	if !ok {
		return nil, ErrUnsupported
	}
	model, err := p.Model()
	if err != nil {
		return nil, err
	}
	parts := body.cut.parts
	tol, err := partChords(ctx, parts)
	if err != nil {
		return nil, err
	}
	var mesh *crossmesh.Mesh
	if wall, ok := p.Wall(); ok {
		mesh, err = crossmesh.BuildTurned(ctx, model, parts[0], wall, tol)
	} else {
		mesh, err = crossmesh.Build(ctx, model, tol)
	}
	if err != nil {
		return nil, err
	}
	var record *facetedrecord.CrossCylinderBoreRecord
	if a != nil && a.cut == nil {
		record = crossbore.RecognizeBore(ownNode(a), ownNode(b))
	}
	out, err := bodyResult(mesh.Body(ctx, envOf(documentNode(d), ref), ownNode(body), record))
	if err != nil {
		return nil, err
	}
	topo.InheritHeldChecks(ctx, ownNode(out), parts)
	return out, nil
}

// steppedFlats lets the Boolean's own exact routes go first for level flats on a shaft of cylinders, which they state in part
// (agent-docs/flat-shaft-design.md §2). A command that runs those routes puts one in its context with withSteppedFlats. Without
// one exactBars leaves such a pair to them.
type steppedFlats struct {
	asked  bool // exactBars met such a pair, and left it
	missed bool // the other routes do not take it
}

type steppedFlatsKey struct{}

func withSteppedFlats(ctx context.Context) (context.Context, *steppedFlats) {
	s := new(steppedFlats)
	return context.WithValue(ctx, steppedFlatsKey{}, s), s
}

// leaves reports whether the pair is such a one that the other routes have yet to see, and records that it was left to them.
func (s *steppedFlats) leaves(a, b *topo.Body) bool {
	if s != nil && s.missed || !flatshaft.Stepped(a, b) {
		return false
	}
	if s != nil {
		s.asked = true
	}
	return true
}

// joinedCones reads the record of a union of a prism with coned ends and a round solid on its axis. A run that may only mesh takes
// none. It is in root because the operands are public bodies.
func joinedCones(ctx context.Context, op meshbool.OperationKind, a, b *Body) (conedprism.Payload, bool) {
	if op != meshbool.OpUnion || booleandispatch.MeshOnly(ctx) {
		return conedprism.Payload{}, false
	}
	return conedprism.Joined(ownNode(a), ownNode(b))
}

// exactBars builds the exact faces of op on a and b and commits nothing. ok is false where the pair is outside the
// class. It returns only a context error. [Document.IntersectionVolume] reads it too, so that it answers as Intersect does.
func exactBars(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body, ref producerID) (*Body, bool, error) {
	// A cut's tool has no second shape, but for one of several solids that are apart, whose record a cut of flats reads. Of a
	// union's two bodies either may be the one with exact faces.
	for _, x := range [2]*Body{a, b} {
		if x == b && op == meshbool.OpCut && x.cut != nil && x.cut.strict {
			continue
		}
		if x.cut != nil && (!x.cut.exact || x == b && op != meshbool.OpUnion) {
			return nil, false, nil
		}
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, false, nil //nolint:nilerr // the Boolean reports it
	}
	var out *topo.Body
	env := envOf(documentNode(d), ref)
	if op == meshbool.OpCut {
		if p, ok := boredshaft.Of(ownNode(a), ownNode(b)); ok {
			out, err = boredshaft.Build(ectx, env, p)
		} else if p, ok := boredshaft.PipeOf(ownNode(a), ownNode(b)); ok {
			out, err = boredshaft.BuildPipe(ectx, env, p)
		} else if p, ok := boredshaft.HoleOf(ownNode(a), ownNode(b)); ok {
			out, err = boredshaft.BuildHole(ectx, env, p)
		} else if p, ok := boredshaft.SlantOf(ownNode(a), ownNode(b)); ok && !booleandispatch.MeshOnly(ctx) {
			out, err = boredshaft.BuildSlant(ectx, env, p)
		} else if p, ok := conedprism.Of(ownNode(a), ownNode(b)); ok && !booleandispatch.MeshOnly(ctx) {
			out, err = conedprism.Build(ectx, env, p)
		} else if held, _ := ctx.Value(steppedFlatsKey{}).(*steppedFlats); held.leaves(ownNode(a), ownNode(b)) {
			return nil, false, nil
		} else if p, ok := flatshaft.Of(ownNode(a), ownNode(b)); ok && !booleandispatch.MeshOnly(ctx) {
			out, err = flatshaft.Build(ectx, env, p)
		} else {
			return nil, false, nil
		}
	} else {
		if p, ok := joinedCones(ctx, op, a, b); ok {
			out, err = conedprism.Build(ectx, env, p)
		} else if p, ok := boredshaft.BarsOf(ownNode(a), ownNode(b), op == meshbool.OpIntersect); ok {
			out, err = boredshaft.BuildBars(ectx, env, p)
		} else {
			return nil, false, nil
		}
	}
	if err != nil {
		return nil, false, ctx.Err()
	}
	body, err := bodyResult(out, nil)
	return body, err == nil, err
}
