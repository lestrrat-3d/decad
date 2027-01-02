package decad

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/motionengine"
	"github.com/lestrrat-3d/decad/internal/motionoption"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/report"
)

// This file is Document.VerifyMotion's gate (agent-docs/linkage-check-design.md Part M §3,
// §5-§8): it validates the moving set, the motion and the options and hands
// the nodes to internal/motionengine, the engine VerifyLinkage and
// VerifyJointBox share (agent-docs/linkage-check-design.md §6).

// resolveMovers validates the moving set (agent-docs/linkage-check-design.md Part M §3, §8).
func (d *Document) resolveMovers(ctx context.Context, moving []*Body) error {
	if len(moving) == 0 {
		return fmt.Errorf(`%w: an empty moving set moves nothing`, ErrDegenerate)
	}
	seen := make(map[*Body]struct{}, len(moving))
	for _, b := range moving {
		if err := d.requireMemberIn(ctx, b); err != nil {
			return err
		}
		if _, dup := seen[b]; dup {
			return fmt.Errorf(`%w: a body is listed twice in the moving set`, ErrDegenerate)
		}
		seen[b] = struct{}{}
		if ownNode(b).ReadPayload() == nil {
			return fmt.Errorf(`%w: this evaluator cannot move a body it did not build`, ErrUnsupported)
		}
	}
	return nil
}

// VerifyMotion checks whether the rigid set moving, carried along m, meets
// any other live body of d anywhere on the path (agent-docs/linkage-check-design.md Part M).
// It never changes the document: each pose re-evaluates a mover's payload
// under the composed motion as a transient body that is never committed, so
// Document.Bodies(), every body's live state and the next producer identity
// are what they were before the call.
//
// Each pose uses Verify's pair procedure or a bounded faceted-region gap.
// Between two adjacent poses the interval certificate (§5.2) proves the path clear only
// when every (mover, static) pair's two proven lower bounds together exceed
// the farthest any mover point can travel across the interval; an interval it
// cannot certify down to the resolution is IntervalUndecided and the report
// reads Suspect, never Sound. A pose publishes a Collision only for an overlap
// that survives the pose's own deviation from the ideal motion (§5.1).
//
// It runs the body checks that modeling operations leave to [Document.Verify].
//
// moving MUST be non-empty, hold live bodies of d, and list no body twice.
// A nil context returns ErrDegenerate before validation. Other validation
// errors precede cancellation; after validation a canceled context returns
// ctx.Err() and no report.
func (d *Document) VerifyMotion(ctx context.Context, moving []*Body, m Motion, opts ...MotionOption) (*MotionReport, error) {
	if ctx == nil {
		return nil, fmt.Errorf(`%w: a nil context cannot control motion verification`, ErrDegenerate)
	}
	if d == nil {
		return nil, fmt.Errorf(`%w: a nil document owns no model`, ErrDegenerate)
	}
	ctx, live, release := d.queryContextAndLive(ctx)
	if release != nil {
		defer release()
	}
	ctx = topo.WithVerifying(ctx)
	if err := d.resolveMovers(ctx, moving); err != nil {
		return nil, err
	}
	spec, err := resolveMotion(m)
	if err != nil {
		return nil, err
	}
	encodedOpts, err := decodeMotionOptions(opts)
	if err != nil {
		return nil, err
	}
	cfg, err := motionoption.Resolve(encodedOpts, spec.Domain)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	live, nodes, err := movingOperands(ctx, live, moving)
	if err != nil {
		return nil, err
	}
	run := motionengine.NewRun(ctx, motionHooks(), &d.n, live, cfg)
	run.Spec = spec
	run.Setup(nodes)
	poses, spans, err := run.Refine()
	if err != nil {
		return nil, err
	}
	return report.LiftMotionReport(&verifyLift, run.Publish(poses, spans), m), nil
}

// movingOperands is verifiedOperands of live and the movers among them: a mover that it reads as the mesh of a turned Cut
// moves as that mesh.
func movingOperands(ctx context.Context, live []*topo.Body, moving []*Body) (read, movers []*topo.Body, err error) {
	movers = bodyNodes(moving)
	if read, err = verifiedOperands(ctx, live); err != nil {
		return nil, nil, err
	}
	for i, n := range movers {
		if at := slices.Index(live, n); at >= 0 && turnedCut(n) {
			movers[i] = read[at]
		}
	}
	return read, movers, nil
}

// motionHooks are the services the motion engine takes from the document: the
// handle allocator, the public Booleans' operand mesher, payload placement in
// a transient document, and that document's constructor.
func motionHooks() motionengine.Hooks {
	return motionengine.Hooks{
		Alloc:   handleAlloc{},
		Operand: pairMeshes{},
		Mesher:  verifyAllMesher{},
		Place:   placePayloadNode,
		NewDocument: func(seeds topo.Seeds, live []*topo.Body) *topo.Document {
			return &bornDocument(&Document{n: topo.Document{
				NextLevel:    seeds.Level,
				NextCurve:    seeds.Curve,
				NextProducer: seeds.Producer,
				LiveSet:      live,
			}}).n
		},
	}
}
