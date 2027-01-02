package decad

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/spherelens"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// queriedDeferringKey carries the document whose IntersectionVolume query stands for an Intersect that may defer its
// build.
type queriedDeferringKey struct{}

// defersBoolean reports whether a Boolean under ctx takes the routes of one that may defer its build: it does, or ctx is
// an IntersectionVolume query that stands for one that would.
func (d *Document) defersBoolean(ctx context.Context) bool {
	queried, _ := ctx.Value(queriedDeferringKey{}).(*Document)
	return queried == d || d.n.DefersBuild(ctx)
}

// IntersectionVolume runs the evaluation Intersect runs on a and b, in that operand order, and returns the volume
// of the body Intersect would build. It commits nothing: Bodies, the operation history, producer numbering,
// containers, the level, curve and producer counters and every body are unchanged, and both operands stay live.
//
// Two whole balls (Revolves of exactly one turn of a semicircle about their diameter, placed by axis-aligned
// motions) whose spheres cross are answered in closed form: the Measurement encloses the lens volume with a bound
// near the rounding of float64, where Intersect would return the volume of a faceted body, and no Intersect refusal
// of that pair applies. See agent-docs/sphere-lens-design.md.
//
// For every other pair the answer is Intersect's, bit for bit: the Measurement equals the Volume of the body
// Intersect returns for the same operands in the same document state, and every error is the error Intersect
// returns, tagged OperationIntersect with the same diagnostics. An empty intersection is the *BooleanError with Code BooleanEmpty, carrying the gap
// shift Intersect reports, if one applied. Where Intersect refuses because its facets leave nothing and the bodies are
// not proven to share nothing, the answer is a volume of 0 whose bound is the most they can share. The other difference is the container rule: a and b may sit in different
// containers (agent-docs/container-design.md §3).
//
// A nil ctx, a nil body and a == b are ErrDegenerate; a body of another document is ErrForeignBody; a retired
// body is ErrRetiredBody. A ctx canceled during the evaluation returns ctx.Err() unchanged. It may run
// concurrently with Bodies, Verify, the body readers and other IntersectionVolume calls on the same document,
// never with an operation.
func (d *Document) IntersectionVolume(ctx context.Context, a, b *Body) (Measurement, error) {
	m, err := d.intersectionVolume(ctx, a, b)
	return m, operationError(OperationIntersect, err)
}

func (d *Document) intersectionVolume(ctx context.Context, a, b *Body) (Measurement, error) {
	if ctx == nil {
		return Measurement{}, fmt.Errorf(`%w: a nil context cannot control a boolean`, ErrDegenerate)
	}
	if a == nil {
		return Measurement{}, fmt.Errorf(`%w: the first operand belongs to no document`, ErrDegenerate)
	}
	defers := d.n.DefersBuild(ctx) // read before the query's own ids, as Intersect reads it
	ctx, release := d.queryContext(ctx)
	if release != nil {
		defer release()
	}
	ctx = topo.WithAssumedChecks(ctx) // Intersect builds under it, and this answer is Intersect's
	if defers {
		// Some routes answer only where a build may be deferred, and the query context says it may not.
		ctx = context.WithValue(ctx, queriedDeferringKey{}, d)
	}
	if err := d.requireMemberIn(ctx, a); err != nil {
		return Measurement{}, err
	}
	if err := d.requireMemberIn(ctx, b); err != nil {
		return Measurement{}, err
	}
	if a == b {
		return Measurement{}, fmt.Errorf(`%w: a boolean needs two distinct bodies`, ErrDegenerate)
	}
	if defers {
		if out, ok, err := exactBars(ctx, d, meshbool.OpIntersect, a, b, d.producerAt(ctx)); err != nil {
			return Measurement{}, err
		} else if ok {
			return out.Volume()
		}
	}
	if err := readOperands(ctx, &a, &b); err != nil {
		return Measurement{}, err
	}
	// A torus cavity is read as the mesh Boolean. On the record, a body inside the void is refused, not found apart.
	for _, side := range []**Body{&a, &b} {
		kept, err := (*side).chamferMesh(ctx)
		if err != nil {
			return Measurement{}, err
		}
		*side = kept
		if !torusCavity(*side) {
			continue
		}
		mesh, _, err := (*side).meshShape(ctx)
		if err != nil {
			return Measurement{}, err
		}
		*side = mesh
	}
	// Two crossing balls are answered in closed form, with no body built. A
	// canceled context or a bad document option takes the build, which reports it.
	if ctx.Err() == nil && d.gapErr == nil && d.chainErr == nil {
		if lens, ok := spherelens.Volume(bodyNode(a), bodyNode(b)); ok {
			return lens, nil
		}
	}
	build, err := buildBoolean(ctx, d, meshbool.OpIntersect, a, b, booleanConfig{})
	if be, ok := errors.AsType[*BooleanError](err); ok && be.most != nil && !math.IsInf(*be.most, 1) {
		// Intersect refuses, because it has no body to give. The volume has a place for the bound.
		return measurement.CubicMillimeters(0, *be.most), nil
	}
	if err != nil {
		return Measurement{}, err
	}
	// The reading below has no context of its own.
	if err := topo.ReadSurface(ctx, ownNode(build.body).SurfaceChecks()); err != nil {
		return Measurement{}, err
	}
	return build.body.Volume()
}
