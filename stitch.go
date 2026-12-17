package decad

import (
	"context"
	"fmt"
	"slices"
	"sort"

	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"

	"github.com/lestrrat-3d/r3"
)

// This file is Stitch of agent-docs/surface-design.md §6: the one operation that
// turns a boundary into a solid. Its evaluator is internal/stitchrecord's
// Build.

// Stitch returns the command that welds every free-edge pair it can prove coincident
// (agent-docs/surface-design.md §6.2's Table J) across bodies, assembles the
// result, and returns one new body, retiring every operand. One operand is
// meaningful: it re-audits that body's own boundary, which is how a closed
// sheet becomes a solid (§2.1, §4.1).
//
// Every operand must carry an evaluator payload and be a live [BodySheet] of
// this call's document: a nil or payload-less operand is [ErrDegenerate]
// (Table R row R12), an operand owned by a different document is
// [ErrForeignBody] (R13), a retired operand is [ErrRetiredBody] (R14), and a
// [BodySolid] operand is [ErrUnsupported] (R17) — it has no free edge, so
// stitching cannot change it, and a caller combining two solids means
// [Union]. Before Table C decides anything, every vertex's own link across
// the welded set must be a manifold — one connected fan (interior) or path
// (rim) — open or closed, all-planar or curved alike; a pinch there is
// [ErrDegenerate] (R7), the identical sentinel a non-orientable assembly
// gets, even when free edges also remain. Table C then decides the rest: a
// residual free edge is a [BodySheet] and never an error; a fully welded,
// all-planar, non-crossing boundary is a [BodySolid]; a fully welded
// boundary holding a curved face is [ErrUnsupported] (R8); a welded set
// with no consistent orientation is [ErrDegenerate] (R7); and a proven
// self-contact or an exhausted audit budget surfaces the crossing audit's
// own [ErrDegenerate]/[ErrUnsupported] (R9/R10) unchanged. That audit reads
// the triangles the result keeps. A boundary whose triangles enclose a
// negative volume whichever side is taken as the outer one is
// [ErrUnsupported] (R47), and so is one whose triangles do not walk every edge
// both ways, where a joined corner turned a thin face round (R48). A failed
// call leaves the document and every operand unchanged. The bodies are copied at
// the call, and a nil ctx given to Do is [ErrDegenerate].
//
// A wall or cap of a curved [Loft] and a wall of a twisted [Sweep] stand for a surface their flat polygon does not
// state. A cap [Chamfer] of a curved Loft denotes the offset of the held polygon and states the Loft's bow as an
// allowance; Stitch does not drop that allowance, so it holds the chamfer's walls and bands to the same rule, while its
// flat caps are free of it. A Stitch holding every face of one Loft, each an unmoved [Unstitch] piece or a [Copy] of
// one, returns that Loft built again, with its own readings, when no corner is merged, the weld gives the Loft's own
// edges and corners, and the Loft builds again with faces that agree. Any other set holding such a face that would
// close is [ErrUnsupported] (agent-docs/surface-design.md §6.6).
func Stitch(bodies ...*Body) *StitchCommand {
	return &StitchCommand{bodies: slices.Clone(bodies)}
}

// StitchCommand welds the free edges of sheet bodies. Build it with [Stitch].
type StitchCommand struct {
	state  opcommand.State // consumed flag and first recorded fault
	bodies []*Body         // copied at Stitch
}

// Do welds the operands and retires them, or returns the error of the first gate that refuses. A second call
// returns [ErrConsumed].
func (c *StitchCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationStitch, c.run)
}

func (c *StitchCommand) run(ctx context.Context) (*Body, error) {
	return stitch(ctx, c.bodies)
}

// stitch is Stitch's implementation. ctx is not nil, and the errors it returns carry no operation tag
// (agent-docs/command-api-design.md §11).
func stitch(ctx context.Context, bodies []*Body) (*Body, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if len(bodies) == 0 {
		return nil, fmt.Errorf(`%w: Stitch requires at least one body`, ErrDegenerate)
	}
	for _, b := range bodies {
		if b == nil || bodyNode(b).ReadPayload() == nil {
			return nil, fmt.Errorf(`%w: Stitch requires every operand to carry an evaluator payload`, ErrDegenerate)
		}
	}
	d := documentHandle(bodies[0].n.Doc)
	for _, b := range bodies {
		if err := d.requireLive(b); err != nil {
			return nil, err
		}
	}
	if err := d.requireSameContainer(bodies); err != nil {
		return nil, err
	}
	for _, b := range bodies {
		if b.Kind() == BodySolid {
			return nil, fmt.Errorf(`%w: Stitch does not accept a solid body operand (agent-docs/surface-design.md Table R row R17)`, ErrUnsupported)
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	var srcFaces []*topo.Face
	marked := false
	for _, b := range bodies {
		faces := topobuild.Faces(bodyNode(b))
		for _, f := range faces {
			faceHandle(f)
			marked = marked || f.DenotationMayDiffer
		}
		srcFaces = append(srcFaces, faces...)
	}
	assertStitchSourceOwners(srcFaces)
	ctx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	plan := stitchrecord.BuildTolerantPlan(srcFaces, gaptol.Reach(ctx))

	ref := d.producerAt(ctx)
	env := envOf(documentNode(d), ref)
	var full stitchrecord.FullSet
	isFull := false
	var budget *proofbound.WorkBudget
	if marked {
		budget = proofbound.NewWorkBudget(ctx)
		if full, isFull, err = stitchrecord.FindFullSet(budget, srcFaces, plan); err != nil {
			return nil, err
		}
	}
	var body *Body
	if isFull {
		body, err = bodyResult(full.Rebuild(ctx, budget, env, srcFaces))
	} else {
		body, err = bodyResult(stitchrecord.Build(ctx, env, srcFaces, plan, r3.Identity()))
	}
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	body.n.OperationWarnings = append(body.n.OperationWarnings, stitchMergeWarnings(plan, bodies, gaptol.Reach(ctx))...)
	inputs := make([]OperationInput, len(bodies))
	for i, operand := range bodies {
		inputs[i] = OperationInput{Body: operand, Role: operationRoleOperand, Use: InputConsumed}
	}
	if err := d.commitOperationIn(ctx, nil, OperationStitch, inputs, body, bodies...); err != nil {
		return nil, err
	}
	return body, nil
}

func stitchMergeWarnings(plan *stitchrecord.Plan, bodies []*Body, reach float64) []opdiagnostic.Record {
	mergedByBody := make(map[int]float64)
	for ordinal, body := range bodies {
		for _, face := range topobuild.Faces(bodyNode(body)) {
			for _, loop := range face.Loops {
				for _, coedge := range loop.CoEdges {
					for _, vertex := range []*topo.Vertex{topobuild.CoEdgeStart(coedge), topobuild.CoEdgeEnd(coedge)} {
						class, exists := plan.Table.Classes[vertex]
						if !exists {
							continue
						}
						mergedByBody[ordinal] = max(mergedByBody[ordinal], plan.Merged[class])
					}
				}
			}
		}
	}
	ordinals := make([]int, 0, len(mergedByBody))
	for ordinal, bound := range mergedByBody {
		if bound > 0 {
			ordinals = append(ordinals, ordinal)
		}
	}
	sort.Ints(ordinals)
	warnings := make([]opdiagnostic.Record, 0, len(ordinals))
	for _, ordinal := range ordinals {
		warnings = append(warnings, opdiagnostic.Record{Operation: -1,
			Code: opdiagnostic.CodeStitchMergeApplied, Operand: ordinal,
			Change:            opdiagnostic.ChangeStitchMerge,
			DisplacementBound: mergedByBody[ordinal], AllowedReach: reach})
	}
	return warnings
}

// assertStitchSourceOwners maps every operand vertex node, then every operand
// edge node, that Stitch's weld plan and topology rebuild read back to its
// root handle, so a node whose Owner is not its handle fails the mapping's
// assertion as it always has. It stops where the weld plan would dereference
// a nil edge or vertex, leaving that panic to stitchrecord.BuildPlan. The edge
// checks run here, ahead of the build's own context poll and placement and
// surface refusals.
func assertStitchSourceOwners(faces []*topo.Face) {
	for _, f := range faces {
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				start := topobuild.CoEdgeStart(ce)
				if start == nil {
					return
				}
				vertexHandle(start)
				end := topobuild.CoEdgeEnd(ce)
				if end == nil {
					return
				}
				vertexHandle(end)
			}
		}
	}
	for _, f := range faces {
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				edgeHandle(ce.Edge)
			}
		}
	}
}

// assertPlacedStitchOwners maps every operand edge and vertex node a stitch
// payload's placement rebuild reads back to its root handle, in that rebuild's
// order. It checks nothing when the rebuild refuses first (a placed operand
// with a nonzero normalBound) and stops where the rebuild would dereference a
// nil face, edge or vertex.
func assertPlacedStitchOwners(faces []*topo.Face, xform r3.Transform) {
	if xform != r3.Identity() {
		for _, f := range faces {
			if f == nil {
				return
			}
			if f.NormalBound != 0 {
				return
			}
		}
	}
	for _, f := range faces {
		if f == nil {
			return
		}
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				edgeHandle(ce.Edge)
				if ce.Edge == nil || ce.Edge.Start == nil {
					return
				}
				vertexHandle(ce.Edge.Start)
				if ce.Edge.End == nil {
					return
				}
				vertexHandle(ce.Edge.End)
			}
		}
	}
}
