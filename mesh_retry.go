package decad

import (
	"context"
	"errors"
	"fmt"
	"slices"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/brepbandmesh"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/flatshaft"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file runs a command a second time on meshes (agent-docs/prism-boolean-design.md Part G §3 "Operations that cannot
// read the record"). A body that an exact route built keeps the recipe of the ordinary Boolean result in Body.spare. A
// command reads the record, and where that run is ErrUnsupported it runs once more with each such body read as its mesh.
// It is in root because it adapts the private shapes of a Body to every command.

// meshRunKey marks a context of the second run of a command, which reads the bodies as their meshes.
type meshRunKey struct{}

// facesRunKey carries the facesRun of a run on meshes.
type facesRunKey struct{}

// facesRun says which of its two meshes a run on meshes reads of a turned bore, and notes that it read such a body.
type facesRun struct {
	read bool
	met  atomic.Bool
	// today notes that the run read a body whose Booleans read its mesh. The command answered on that mesh before
	// the body was a record, so its refusal stands.
	today atomic.Bool
	// pocket notes that the run read the mesh of a blind pocket record or of an exact run chamfer, whose refusals are
	// then the ones to report.
	pocket atomic.Bool
	// picked holds, per operand with a faces mesh, the shape the run read for it: that mesh, or the body itself
	// where its build was refused. spareIn alone writes it.
	picked sync.Map
}

func onMeshes(ctx context.Context) bool {
	on, _ := ctx.Value(meshRunKey{}).(bool)
	return on
}

// errAsksMeshes ends a first run whose Boolean or placement reads the mesh of a body of exact faces with a recipe. The
// ordinary mesh keeps the flat faces of the other operand, which a Boolean on the mesh of the exact faces can split.
var errAsksMeshes = fmt.Errorf(`%w: the operation reads the ordinary mesh of a body of exact faces`, ErrUnsupported)

// askMeshes is errAsksMeshes where a Boolean or placement under ctx reads such a body. A body whose own faces are a record that a Boolean
// can read is not put on its mesh for that.
func askMeshes(ctx context.Context, bodies ...*Body) error {
	if onMeshes(ctx) || !topo.MayAskMeshRecipe(ctx) {
		return nil
	}
	asks := false
	for _, b := range bodies {
		if b == nil || b.spare == nil {
			continue
		}
		if b.cut == nil && !cutshape.Pocket(ownNode(b)) {
			return nil
		}
		if _, flats := ownNode(b).ReadPayload().(flatshaft.Payload); flats {
			continue // the mesh of its exact faces keeps every flat face whole too (agent-docs/flat-shaft-design.md §7)
		}
		asks = true
	}
	if asks {
		return errAsksMeshes
	}
	return nil
}

// askBooleans is errAsksMeshes where a command that joins copies of b, a body whose Booleans read its mesh, runs
// on its record.
func askBooleans(ctx context.Context, b *Body) error {
	if onMeshes(ctx) || !topo.MayAskMeshRecipe(ctx) || b == nil || b.spare == nil || !b.spare.booleans {
		return nil
	}
	return errAsksMeshes
}

// askCavityMesh is errAsksMeshes where a command that sizes its tool from b's own box or rims runs on a record that
// meshReadCavity names. The mesh's box is wider and a moved mesh has faceted rims, so on the record the tool is another
// one, and the result can state a wider bound.
func askCavityMesh(ctx context.Context, b *Body) error {
	if onMeshes(ctx) || !topo.MayAskMeshRecipe(ctx) || b.spare == nil || !meshReadCavity(b) {
		return nil
	}
	return errAsksMeshes
}

// withoutMeshRun is ctx for a build that a shape put off, which is no part of the command that needs it.
func withoutMeshRun(ctx context.Context) context.Context {
	if !onMeshes(ctx) {
		return ctx
	}
	return context.WithValue(ctx, meshRunKey{}, false)
}

// runOnShapes calls run under a modeling operation's context, and once more on meshes where the first call is
// ErrUnsupported, or meets a section too thin to chord, and read a body with a recipe. A second run that refuses a
// turned bore's mesh is followed by one that reads the mesh of its moved faces. A second refusal gives the first
// one back, or the answer of a run that may not ask where the first one asked for meshes. A refused run on meshes that
// read a body whose Booleans read its mesh gives its own refusal back, and every refusal of such a body's record is
// read again on meshes. An answer of the first call
// always stands, and such a call allocates nothing for the second one.
func runOnShapes[T any](ctx context.Context, run func(context.Context) (T, error)) (T, error) {
	first := topo.WithAssumedChecks(ctx)
	topo.LetAskMeshRecipe(first)
	out, err := run(first)
	if err == nil { // ahead of the reads of err, one of which allocates
		return out, nil
	}
	asked := errors.Is(err, errAsksMeshes)
	refused := errors.Is(err, ErrUnsupported) || tessellation.IsClearanceRefusal(err)
	// A body whose Booleans read its mesh answered every command on that mesh before it was a record, so any refusal
	// of its record is read again there.
	booleans := topo.ReadBooleanRecipe(first)
	if !booleans && (!refused || !asked && !topo.ReadMeshRecipe(first)) || ctx.Err() != nil {
		return out, err
	}
	// The refused run's checks are no part of the second one, which records its own.
	image := &facesRun{}
	again, againErr := run(meshRun(ctx, image))
	if againErr == nil {
		return again, nil
	}
	if ctxErr := ctx.Err(); ctxErr != nil {
		return again, ctxErr
	}
	if booleans || image.today.Load() {
		return again, againErr
	}
	if asked { // the run that may not ask comes ahead of the moved faces: it answered before there was such a mesh
		if out, err = run(topo.WithAssumedChecks(ctx)); err == nil || ctx.Err() != nil {
			return out, err
		}
	}
	if image.met.Load() && (errors.Is(againErr, ErrUnsupported) || tessellation.IsClearanceRefusal(againErr)) {
		if third, thirdErr := run(meshRun(ctx, &facesRun{read: true})); thirdErr == nil {
			return third, nil
		}
	}
	// The record of a blind pocket or of an exact run chamfer stands for a mesh result, and the mesh run alone says
	// why a command declines it: a blend's refusal names what each selected edge's class lacks, and a selection names
	// what it missed (agent-docs/coplanar-contact-design.md §29.15, modify-reach §8.3.5).
	if image.pocket.Load() {
		return again, againErr
	}
	return out, err
}

// meshRun is ctx for a run on meshes that reads the meshes r names.
func meshRun(ctx context.Context, r *facesRun) context.Context {
	return context.WithValue(context.WithValue(topo.WithAssumedChecks(ctx), meshRunKey{}, true), facesRunKey{}, r)
}

// orElse is runOnShapes of run, and then of each of others in turn while all before it refuse, where run refuses as
// ErrUnsupported. The whole of a form's answer, on records and on meshes, comes first, so a later form never takes the
// place of a result an earlier one has. Where every other fails too, run's refusal stands, and a context that ends
// meanwhile is returned as its own error. A nil entry of others is skipped.
func orElse[T any](ctx context.Context, run func(context.Context) (T, error),
	others ...func(context.Context) (T, error)) (T, error) {
	out, err := runOnShapes(ctx, run)
	if err == nil || !errors.Is(err, ErrUnsupported) {
		return out, err
	}
	var zero T
	for _, other := range others {
		if other == nil {
			continue
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return zero, ctxErr
		}
		again, againErr := runOnShapes(ctx, other)
		if againErr == nil {
			return again, nil
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return zero, ctxErr
		}
	}
	return out, err
}

// spareIn is the shape an operation under ctx reads of b, a body with a recipe: the private handle of the mesh in a run on
// meshes, and b itself otherwise or where the recipe is refused. Only the caller gets the mesh, so every other reader of b
// still sees the record. It returns only a context error. Every refusal of a torus cavity's record is read again on the
// mesh, as one of a body whose Booleans read its mesh is: only the mesh finds a body inside the void apart from it.
func (b *Body) spareIn(ctx context.Context) (*Body, error) {
	again := b.spare.booleans || torusCavity(b)
	if !onMeshes(ctx) {
		topo.MarkMeshRecipe(ctx)
		if again {
			topo.MarkBooleanRecipe(ctx)
		}
		return b, nil
	}
	r, ok := ctx.Value(facesRunKey{}).(*facesRun)
	if ok && again {
		r.today.Store(true)
	}
	if ok && (cutshape.Pocket(ownNode(b)) || b.exactRunChamfer()) {
		r.pocket.Store(true)
	}
	if ok && b.faces != nil {
		if r.read {
			o, err := b.shapeOf(ctx, b.faces)
			if err == nil {
				r.picked.Store(b, o)
			}
			return o, err
		}
		r.met.Store(true)
	}
	return b.shapeOf(ctx, b.spare)
}

// heldNotches names the side notches result holds, by their tools. A Cut takes its target's, a Union or an Intersect
// those of both, and each only while a face of result still descends from the tool's. admitted adds the notch that this
// Cut of a by b built.
func heldNotches(op meshbool.OperationKind, result *topo.Body, a, b *Body, admitted bool) []provenance.Producer {
	tools := a.notches()
	if op != meshbool.OpCut {
		tools = slices.Concat(tools, b.notches())
	}
	var held []provenance.Producer
	for _, tool := range tools {
		// Both operands of a join can hold one notch, as two copies of a body do: each is kept once.
		if !slices.Contains(held, tool) && hasFaceOf(result, tool) {
			held = append(held, tool)
		}
	}
	if admitted && !slices.Contains(held, bodyNode(b).Origin.Producer) {
		held = append(held, bodyNode(b).Origin.Producer)
	}
	return held
}

// hasFaceOf reports whether a face of body descends from producer's.
func hasFaceOf(body *topo.Body, producer provenance.Producer) bool {
	for _, lump := range body.ReadLumps() {
		for _, shell := range lump.Shells {
			if slices.ContainsFunc(shell.Faces, func(f *topo.Face) bool {
				return slices.ContainsFunc(f.AllOrigins(), func(r provenance.Ref) bool { return r.Producer == producer })
			}) {
				return true
			}
		}
	}
	return false
}

// notches names the side notches b holds (heldNotches). A cap-loop chamfer of such a body that would round an
// inside corner into a cone is taken on its mesh (askMitre).
func (b *Body) notches() []provenance.Producer {
	if b.spare == nil {
		return nil
	}
	return b.spare.notches
}

// askMitre ends a first chamfer run whose exact result on b, a body that holds a side notch, is a band outside
// brepbandmesh.ExactOccupiedVolumeAdmission: the exact band rounds an inside corner into a cone, and the mesh of b mitres it. A run
// that may not ask keeps the exact result, so a chamfer the mesh refuses still answers.
func askMitre(ctx context.Context, b *Body, result *topo.Body) error {
	if result == nil || len(b.notches()) == 0 || onMeshes(ctx) || !topo.MayAskMeshRecipe(ctx) {
		return nil
	}
	record, ok := result.ReadPayload().(breprecord.Payload)
	if !ok {
		return nil
	}
	refusal, err := brepbandmesh.ExactOccupiedVolumeAdmission(proofbound.NewWorkBudget(ctx), record)
	if err != nil {
		return err
	}
	if refusal == nil {
		return nil
	}
	// The mesh is built here, on its first read. Where it refuses, shapeOf gives b back and the exact band stands.
	mesh, err := b.shapeOf(ctx, b.spare)
	if err != nil || mesh == b {
		return err
	}
	return errAsksMeshes
}

// finerSpare reports that b has a recipe whose mesh the mesh route of a later Boolean reads ahead of the record.
func (b *Body) finerSpare() bool { return b.cut == nil && b.spare != nil && b.spare.finer }

// meetSpare reports that b has a recipe whose mesh only a later Intersect reads ahead of the record: it states a wider
// bound from the record's coarser mesh, and a Cut or a Union does not (booleandispatch.Hooks.MeetOnMesh).
func (b *Body) meetSpare() bool { return b.cut == nil && b.spare != nil && b.spare.meet }

// storedMesh reports that the mesh route of a later op reads a kept mesh of b ahead of its record. It reads that of a
// turned body because the record is meshed coarser, and the result would state a wider box.
func (b *Body) storedMesh(op meshbool.OperationKind) bool {
	return b.finerSpare() || b.turned() || op == meshbool.OpIntersect && b.meetSpare()
}

// storedMeshes gives the mesh route of op on a and b, which no exact route took, the mesh of each with storedMesh.
func storedMeshes(op meshbool.OperationKind, a, b *Body) func(context.Context, *topo.Body, *topo.Body) (*topo.Body, *topo.Body, bool, error) {
	return func(ctx context.Context, na, nb *topo.Body) (*topo.Body, *topo.Body, bool, error) {
		nodes, changed := [2]*topo.Body{na, nb}, false
		for i, o := range [2]*Body{a, b} {
			if !o.storedMesh(op) {
				continue
			}
			var mesh *Body
			var err error
			if o.turned() {
				if mesh, err = o.turnedMesh(ctx); err != nil && ctx.Err() == nil {
					continue // it has no mesh, and its record is meshed in its own placement
				}
			} else {
				mesh, err = o.shapeOf(ctx, o.spare)
			}
			if err != nil {
				return nil, nil, false, err
			}
			if mesh != o {
				nodes[i], changed = ownNode(mesh), true
			}
		}
		return nodes[0], nodes[1], changed, nil
	}
}

// builtMesh is the mesh of b where an operation has built it and it was not refused, and nil otherwise.
func (b *Body) builtMesh() *Body {
	if b == nil {
		return nil
	}
	return b.built(b.spare)
}

// built is the shape s of b where an operation has built it and it was not refused, and nil otherwise.
func (b *Body) built(s *cutShape) *Body {
	if s == nil {
		return nil
	}
	if o := s.cell.Load(); o != b {
		return o
	}
	return nil
}

// meshFor is the built mesh of b that the run which made out read, and nil where it read none.
func (b *Body) meshFor(out *Body) *Body {
	if b != nil && out.facesRun != nil {
		if o, ok := out.facesRun.picked.Load(b); ok {
			if mesh, _ := o.(*Body); mesh != b {
				return mesh
			}
			return nil
		}
	}
	return b.builtMesh()
}

// isBuiltMesh reports that o is a built mesh of b, from either recipe.
func (b *Body) isBuiltMesh(o *Body) bool {
	return o != nil && b != nil && (o == b.built(b.spare) || o == b.built(b.faces))
}

// meshOf is the built mesh of b that holds n, and nil where none does.
func (b *Body) meshOf(n *topo.Body) *Body {
	if b == nil {
		return nil
	}
	for _, o := range [2]*Body{b.built(b.spare), b.built(b.faces)} {
		if o != nil && shapeNode(o) == n {
			return o
		}
	}
	return nil
}

func (b *Body) isMesh(n *topo.Body) bool { return b.meshOf(n) != nil }

// public is the body that b, the private handle of its mesh, stands for, and b itself for any other handle. The handle of a
// thread's cut stays itself, because Verify hands it out (Recheck.Cut) and it is no body of the document. A mesh of such a
// cut stands for the body the cut is of (Body.turnedMesh).
func (b *Body) public() *Body {
	if b == nil {
		return nil
	}
	for of, mesh := b.cutOf, false; of != nil; of = b.cutOf {
		if !of.isBuiltMesh(b) && (!mesh || of.builtCut() != b) {
			break
		}
		b, mesh = of, true
	}
	return b
}

// publicOperands puts the public bodies in inputs and consumed in place of the handles of their meshes, and notes on each
// produced body that a run on meshes made it. Each commit calls it first.
func publicOperands(ctx context.Context, inputs []OperationInput, consumed []*Body, produced ...*Body) {
	if !onMeshes(ctx) {
		return
	}
	namePublic(inputs, consumed)
	r, _ := ctx.Value(facesRunKey{}).(*facesRun)
	for _, b := range produced {
		b.fromMeshes = true
		if r != nil && r.read {
			b.facesRun = r
		}
	}
}

// namePublic puts the public bodies in inputs and consumed in place of the handles of their meshes. Outside a run on meshes
// a commit calls it once the result has inherited the checks of the mesh an operation read (Body.turnedMesh).
func namePublic(inputs []OperationInput, consumed []*Body) {
	for i := range inputs {
		inputs[i].Body = inputs[i].Body.public()
	}
	for i, b := range consumed {
		consumed[i] = b.public()
	}
}

// operandHandle is the handle that holds n for a caller that reads the operands of an operation: the private one where n is
// the mesh of a body with a recipe, and the public body otherwise.
func operandHandle(n *topo.Body) *Body {
	b := bodyHandle(n)
	if o := b.meshOf(n); o != nil {
		return o
	}
	return b
}

// keepMesh gives b, the exact record of op on x and y, the recipe of the result the ordinary Boolean gives for the
// chain of steps that made x and y.
func (b *Body) keepMesh(ctx context.Context, op meshbool.OperationKind, x, y *Body, ref producerID, cfg booleanConfig) {
	cfg.ordinary = true
	b.spare = &cutShape{values: ctx, turned: x.turned() || y.turned(), build: func(ctx context.Context) (*Body, error) {
		ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), x.n.Doc)
		defer release()
		shapes := [2]*Body{x, y}
		if b.turned() {
			return b.buildUnturned(ctx, op, shapes)
		}
		for i, s := range shapes {
			if s.cut != nil && s.cut.strict { // the tool of several flats
				o, err := s.operandIn(ctx)
				if err != nil {
					return nil, err
				}
				shapes[i] = o
				continue
			}
			// A clip's mesh reads an operand's record unless a later Boolean reads its recipe, as the mesh route does.
			if s.spare == nil || clippedDraft(b) && !s.finerSpare() {
				continue
			}
			o, err := s.shapeOf(ctx, s.spare)
			if err != nil {
				return nil, err
			}
			shapes[i] = o
		}
		// A step on public bodies tries the grid of two boxy solids first (buildBoolean), and so does its replay.
		out, ok := orthogonalBooleanAt(ctx, documentHandle(x.n.Doc), op, shapes[0], shapes[1], ref)
		if !ok {
			var err error
			if out, err = booleanBodyWith(ctx, op, shapes[0], shapes[1], ref, cfg); err != nil {
				return nil, err
			}
		}
		// The public Cut reads a tool proven inside its target from the two of them (containedCutQuantities). A cavity
		// record is such a pair, so its recipe reads it too: without it every later operation states the mesh's volume.
		if _, cavity := ownNode(b).ReadPayload().(cavityrecord.Payload); cavity {
			if err := containedCutQuantities(ctx, out, shapes[0], shapes[1]); err != nil {
				return nil, err
			}
		}
		if !boolchain.WarningsMoveNoGeometry(ownNode(out)) && !standsForShift(b) {
			return nil, ErrUnsupported // a shift makes it another solid than the record, and no result would say so
		}
		topo.InheritHeldChecks(ctx, ownNode(out), []*topo.Body{bodyNode(shapes[0]), bodyNode(shapes[1])})
		return out, nil
	}}
}

// buildUnturned is the recipe of a turned body: what op gives on the meshes of its turned operands where no route reads a
// turned tool. It takes every step of a public Boolean, so the result states the bounds the pair has without the record.
func (b *Body) buildUnturned(ctx context.Context, op meshbool.OperationKind, shapes [2]*Body) (*Body, error) {
	var missed [2]*topo.Body
	if b.spare.missed {
		missed = [2]*topo.Body{bodyNode(shapes[0]), bodyNode(shapes[1])}
	}
	ctx = booleandispatch.WithTurnedHeld(ctx, missed)
	for i, s := range shapes {
		o, err := s.turnedMesh(ctx)
		if err != nil {
			return nil, err
		}
		shapes[i] = o
	}
	if err := readOperands(ctx, &shapes[0], &shapes[1]); err != nil {
		return nil, err
	}
	build, err := buildBoolean(ctx, documentHandle(b.n.Doc), op, shapes[0], shapes[1], booleanConfig{})
	if err != nil {
		return nil, err
	}
	topo.InheritHeldChecks(ctx, ownNode(build.body), []*topo.Body{bodyNode(shapes[0]), bodyNode(shapes[1])})
	return build.body, nil
}

// clippedDraft reports that b's record is a draft clipped by a half-space.
func clippedDraft(b *Body) bool {
	p, ok := ownNode(b).ReadPayload().(draftrecord.Payload)
	return ok && p.MeshChord > 0
}

// readClipped puts in place of each clipped draft the mesh its pair gave, which every later Boolean reads: their bounds
// and answers are then what they were before the clip had a record (agent-docs/modify-design.md Part D §10.3a). Where
// that mesh is refused the record stands. It returns only a context error.
func readClipped(ctx context.Context, bodies ...**Body) error {
	for _, b := range bodies {
		if (*b).cut != nil || (*b).spare == nil || !(*b).spare.booleans && !clippedDraft(*b) {
			continue
		}
		o, err := (*b).shapeOf(ctx, (*b).spare)
		if err != nil {
			return err
		}
		*b = o
	}
	return nil
}

// standsForShift reports that b's mesh may be a shifted result: the ordinary Boolean behind a post joined to a bored
// Revolve (agent-docs/coplanar-contact-design.md §29.11), or behind a half-space clip of a draft
// (agent-docs/modify-design.md Part D §10.3a), shifts one operand off a flush face and states the shift in its bounds
// and warnings. Its answers are what the pair gave before b had a record.
func standsForShift(b *Body) bool {
	switch p := ownNode(b).ReadPayload().(type) {
	case revolvebore.Payload:
		return p.Boss != nil
	case draftrecord.Payload:
		return p.MeshChord > 0
	}
	return false
}

// keepChainMesh gives b, the exact record of a Union of operands, the recipe of the mesh that joining them in turn gives.
func (b *Body) keepChainMesh(ctx context.Context, d *Document, ref producerID, operands []*Body) {
	b.spare = &cutShape{values: ctx, build: func(ctx context.Context) (*Body, error) {
		ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), documentNode(d))
		defer release()
		out, _, matched, err := tryPrismUnionChain(ctx, ref, operands, true, nil, nil, nil)
		if err != nil {
			return nil, err
		}
		if !matched || !boolchain.WarningsMoveNoGeometry(ownNode(out)) {
			return nil, ErrUnsupported // as keepMesh refuses a shifted result
		}
		topo.InheritHeldChecks(ctx, ownNode(out), bodyNodes(operands))
		return out, nil
	}}
}

// keepMeshImage gives out, the image of b that place built, the recipe of the image of b's mesh. A faceted image charges
// its own placement, so it is not turned (Body.turned).
func (b *Body) keepMeshImage(ctx context.Context, out *Body, ref producerID, place func(context.Context, *Body) (*Body, error)) {
	out.spare = &cutShape{values: ctx, finer: b.finerSpare(), meet: b.meetSpare(), booleans: b.spare.booleans, blendOnMesh: b.spare.blendOnMesh,
		blendFirst: b.spare.blendFirst, selects: b.spare.selects, turned: b.spare.turned && !isFaceted(out), notches: b.notches(), build: func(ctx context.Context) (*Body, error) {
			ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), b.n.Doc)
			defer release()
			o, err := b.shapeOf(ctx, b.spare)
			if err != nil {
				return nil, err
			}
			if o == b {
				return nil, ErrUnsupported // the recipe of b is refused
			}
			placed, err := place(ctx, o)
			if err == nil {
				topo.InheritHeldChecks(ctx, ownNode(placed), []*topo.Body{ownNode(o)})
			}
			return placed, err
		}}
}

// selectsSpare is the queries on b that its kept mesh answers (cutShape.selects), zero for none.
func (b *Body) selectsSpare() booleandispatch.Selects {
	if b.spare == nil {
		return 0
	}
	return b.spare.selects
}

// blendFirst reports that b's blends run on its kept mesh first (cutShape.blendFirst).
func (b *Body) blendFirst() bool { return b.spare != nil && b.spare.blendFirst }
