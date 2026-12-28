package decad

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/crossbore"
	"github.com/lestrrat-3d/decad/internal/crossmesh"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/tessdispatch"
	"github.com/lestrrat-3d/decad/internal/topo"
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
	parts := []*topo.Body{ownNode(main), ownNode(other)}
	if main.cut != nil {
		parts = append(slices.Clone(main.cut.parts), ownNode(other))
	}
	out.cut = &cutShape{values: ctx, exact: true, parts: parts,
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

// exactBars builds the exact faces of op on a and b and commits nothing. ok is false where the pair is outside the
// class. It returns only a context error. [Document.IntersectionVolume] reads it too, so that it answers as Intersect does.
func exactBars(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body, ref producerID) (*Body, bool, error) {
	// A cut's tool has no second shape. Of a union's two bodies either may be the one with exact faces.
	for _, x := range [2]*Body{a, b} {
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
		} else {
			return nil, false, nil
		}
	} else {
		p, ok := boredshaft.BarsOf(ownNode(a), ownNode(b), op == meshbool.OpIntersect)
		if !ok {
			return nil, false, nil
		}
		out, err = boredshaft.BuildBars(ectx, env, p)
	}
	if err != nil {
		return nil, false, ctx.Err()
	}
	body, err := bodyResult(out, nil)
	return body, err == nil, err
}
