package decad

import (
	"context"
	"errors"
	"fmt"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/revolveshell"
	"github.com/lestrrat-3d/decad/internal/unionmany"
)

// performUnionMany validates every input before evaluation and commits the
// single result only after its complete proof and cancellation check. The
// certified pattern evaluators construct all tools in one operation.
func performUnionMany(ctx context.Context, operands []*Body) (*Body, error) {
	d, ctx, operands, err := prepareUnionMany(ctx, operands)
	if err != nil {
		return nil, err
	}
	body, span, err := unionManyBodies(ctx, d, d.producerAt(ctx), operands)
	if err != nil {
		return nil, err
	}
	if err := commitUnionMany(ctx, d, operands, body, span); err != nil {
		return nil, err
	}
	return body, nil
}

// prepareUnionMany gates the operands of a Union of three or more bodies and
// returns their document with the evaluation context and the shapes to read. It
// changes nothing.
func prepareUnionMany(ctx context.Context, operands []*Body) (*Document, context.Context, []*Body, error) {
	a := operands[0]
	if a == nil || a.n.Doc == nil {
		return nil, ctx, nil, fmt.Errorf("%w: the first operand belongs to no document", ErrDegenerate)
	}
	d := documentHandle(a.n.Doc)
	ctx, err := d.evalContext(ctx)
	if err != nil {
		return nil, ctx, nil, err
	}
	seen := make(map[*Body]struct{}, len(operands))
	for _, operand := range operands {
		if err := d.requireLive(operand); err != nil {
			return nil, ctx, nil, err
		}
		if _, duplicate := seen[operand]; duplicate {
			return nil, ctx, nil, fmt.Errorf("%w: Union needs distinct bodies", ErrDegenerate)
		}
		seen[operand] = struct{}{}
	}
	if err := d.requireSameContainer(operands); err != nil {
		return nil, ctx, nil, err
	}
	for _, operand := range operands {
		if err := refuseSheetOperand(operand, "Union"); err != nil {
			return nil, ctx, nil, err
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, ctx, nil, err
	}
	if err := askMeshes(ctx, operands...); err != nil {
		return nil, ctx, nil, err
	}
	if err := readOperandList(ctx, &operands); err != nil {
		return nil, ctx, nil, err
	}
	return d, ctx, operands, nil
}

// commitUnionMany records body as the one Union of operands, retiring them.
func commitUnionMany(ctx context.Context, d *Document, operands []*Body, body *Body, span producerID) error {
	inputs := make([]OperationInput, len(operands))
	for i, operand := range operands {
		inputs[i] = OperationInput{Body: operand, Role: operationRoleOperand, Use: InputConsumed}
	}
	return d.commitOperationSpanIn(ctx, nil, OperationUnion, inputs, body, span, operands...)
}

// unionManyBodies is the many-operand Union's route chain. It evaluates under
// producer identity ref and returns the result beside the span of producer
// identities it used. It commits nothing and checks no cancellation after the
// last route, so the caller does.
func unionManyBodies(ctx context.Context, d *Document, ref producerID, operands []*Body) (*Body, producerID, error) {
	// The routes pick by what the operands are, so a record of groups is read as its mesh before any route, as a
	// pair Boolean reads it (readClipped). The caller still commits the bodies it was given.
	operands = slices.Clone(operands)
	if err := readTurned(ctx, operands); err != nil { // the set routes keep no mesh beside a record (Body.turned)
		return nil, 0, err
	}
	for i := range operands {
		if operands[i].spare != nil && operands[i].spare.booleans {
			if err := readClipped(ctx, &operands[i]); err != nil {
				return nil, 0, err
			}
		}
	}
	body, span, err := unionManyRoutes(ctx, d, ref, operands)
	if err == nil || !errors.Is(err, ErrUnsupported) {
		return body, span, err
	}
	// Axis-square faceted solids join exactly on one grid (agent-docs/orthogonal-design.md).
	if joined, ok := orthogonalUnionMany(ctx, d, ref, operands); ok {
		return joined, 1, ctx.Err()
	}
	// Every certified set route refused. A refusal from the union of the prism
	// sections stays the answer. Otherwise try the generic pair chain and keep
	// the first refusal if it fails.
	var sectionRefusal *unionmany.SectionUnionError
	if errors.As(err, &sectionRefusal) || !isManyUnionRefusal(err) {
		return nil, 0, err
	}
	var partial, finer, blendFirst bool
	body, span, matched, chainErr := tryPrismUnionChain(ctx, ref, operands, false, &partial, &finer, &blendFirst)
	if chainErr != nil {
		return nil, 0, chainErr
	}
	if matched {
		if joined, ok := rectangularSourceUnion(ctx, d, ref+span-1, body, operands); ok {
			return joined, span, ctx.Err()
		}
		if partial {
			body.keepChainMesh(ctx, d, ref, operands)
			body.spare.finer = finer
			body.spare.meet = slices.ContainsFunc(operands, (*Body).meetSpare)
			body.spare.blendFirst = blendFirst || slices.ContainsFunc(operands, (*Body).blendFirst)
			// Later Booleans and copies of a record of groups read that mesh, so they answer as they did before the
			// groups joined exactly.
			body.spare.booleans = body.apartSolids()
		}
		return body, span, ctx.Err()
	}
	return nil, 0, err
}

// unionManyRoutes unwraps private Document.n and Body.n fields, supplies the
// handle allocator through envOf, and preserves the caller's producer identity
// for unionmany.Routes. The returned node becomes a root handle for its caller.
func unionManyRoutes(ctx context.Context, d *Document, ref producerID, operands []*Body) (*Body, producerID, error) {
	node, span, err := unionmany.Routes(ctx, envOf(documentNode(d), ref), ref, bodyNodes(operands), verifyAllMesher{})
	return bodyHandle(node), span, err
}

// tryPrismUnionChain unwraps private Body.n fields and supplies the handle
// allocator, typed-error hooks and root invariant predicate to unionmany.
// Its caller has already resolved the document's evaluator tolerances. ordinary,
// partial, finer and blendFirst are booleandispatch.Hooks.Ordinary, Partial, FinerMesh and BlendFirst.
func tryPrismUnionChain(ctx context.Context, ref producerID, operands []*Body, ordinary bool,
	partial, finer, blendFirst *bool) (*Body, producerID, bool, error) {
	hooks := booleanHooks(booleanConfig{ordinary: ordinary})
	hooks.Partial, hooks.FinerMesh, hooks.BlendFirst = partial, finer, blendFirst
	node, span, matched, err := unionmany.PrismChain(ctx, envOf(operands[0].n.Doc, ref), bodyNodes(operands),
		true, hooks, regroupSurfaces)
	return bodyHandle(node), span, matched, err
}

// isManyUnionRefusal reports whether err is the refusal of a Union of three or
// more bodies that no certified route takes as a set.
func isManyUnionRefusal(err error) bool {
	return err != nil && strings.Contains(err.Error(), "Union of three or more bodies needs a certified")
}

// unionFoldAtomic runs foldPairs on bodies in a private fold journal and
// publishes the staged Union records after the whole fold succeeds. A refused
// step leaves every body live and the document as it was, because the journal is
// dropped unpublished.
func unionFoldAtomic(ctx context.Context, bodies []*Body) (*Body, error) {
	d := documentHandle(bodies[0].n.Doc)
	stageCtx, journal, err := beginUnionFoldJournal(ctx, d, bodies)
	if err != nil {
		return nil, err
	}
	defer journal.ids.Close()
	result, err := foldPairs(revolveshell.WithoutChargedSides(stageCtx), bodies)
	if identityErr := journal.ids.Err(); identityErr != nil {
		return nil, identityErr
	}
	if err != nil {
		return nil, err
	}
	if err := journal.publish(ctx); err != nil {
		return nil, err
	}
	return result, nil
}

// foldStepError is the refusal of one step of foldPairs. body is the number,
// from 1, of the body the step could not join.
type foldStepError struct {
	body int
	err  error
}

func (e *foldStepError) Error() string { return e.err.Error() }

func (e *foldStepError) Unwrap() error { return e.err }

// withFoldStep adds the step a refused fold stopped at to err, the refusal of the set as a whole. The result has err's
// kind.
func withFoldStep(err, fold error) error {
	step, ok := errors.AsType[*foldStepError](fold)
	if !ok {
		return err
	}
	cause := step.err.Error()
	if _, after, found := strings.Cut(cause, strings.TrimPrefix(ErrUnsupported.Error(), "decad: ")+": "); found {
		cause = after
	}
	return fmt.Errorf("%w, and joining the bodies one after another was refused at body %d: %s", err, step.body, cause)
}

// foldPairs joins bodies two at a time, the first with the second, that result
// with the third, and so on, each step a [Union] of two bodies with that Union's
// routes and refusals. On a refusal it returns the body the chain had reached,
// beside the error.
func foldPairs(ctx context.Context, bodies []*Body) (*Body, error) {
	acc := bodies[0]
	for i, next := range bodies[1:] {
		joined, err := performBoolean(ctx, meshbool.OpUnion, acc, next, booleanConfig{})
		if err != nil {
			return acc, &foldStepError{body: i + 2, err: operationError(OperationUnion, err)}
		}
		acc = joined
	}
	return acc, nil
}

// readTurned puts the mesh of each turned body in bodies in its place.
func readTurned(ctx context.Context, bodies []*Body) error {
	for i, b := range bodies {
		mesh, err := b.turnedMesh(ctx)
		if err != nil {
			return err
		}
		bodies[i] = mesh
	}
	return nil
}
