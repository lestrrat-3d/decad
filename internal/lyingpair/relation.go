// Package lyingpair answers a Boolean whose result is one of its operands or nothing, from how the two solids lie to each
// other (agent-docs/prism-boolean-design.md Part L).
package lyingpair

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// relation is what is proven of how two solids lie to each other.
type relation int

const (
	// neither says that nothing is proven.
	neither relation = iota
	// apart says that the solids share no volume, and for a Union that they are further apart than the document's gap reach.
	apart
	// firstInside says that the first solid lies in the second, further from its boundary than the gap reach.
	firstInside
	// secondInside is firstInside with the solids exchanged.
	secondInside
	// equal says that both records state one solid.
	equal
)

// relate proves how a and b lie to each other for op, or answers neither. It allocates nothing for a pair whose boxes meet
// without nesting. For a Cut it does not ask whether the tool lies inside the target, which leaves a cavity.
func relate(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) (relation, error) {
	if !solid(a) || !solid(b) {
		return neither, nil
	}
	reach := gaptol.Reach(ctx)
	// Only a Union closes the gap between two solids. A Cut and an Intersect of solids that touch have the answer of solids
	// apart; one that takes the mesh path can still move an operand in its retry.
	separate := measurement.BoxesDisjoint
	if op == meshbool.OpUnion {
		separate = func(a, b measurement.Box) bool { return measurement.BoxesApart(a, b, reach) }
	}
	if separate(a.Bounds, b.Bounds) {
		boxA, okA := a.ProvenBounds(ctx)
		boxB, okB := b.ProvenBounds(ctx)
		if err := ctx.Err(); err != nil {
			return neither, err
		}
		if okA && okB && separate(boxA, boxB) && !a.AssumesCorner() && !b.AssumesCorner() {
			return apart, nil
		}
		return neither, nil
	}
	if a.Bounds == b.Bounds && sameSolid(a.Payload, b.Payload) {
		return equal, nil
	}
	inFirst := op != meshbool.OpCut && !measurement.ReachesPast(b.Bounds, a.Bounds)
	inSecond := !measurement.ReachesPast(a.Bounds, b.Bounds)
	if !inFirst && !inSecond || a.AssumesCorner() || b.AssumesCorner() {
		return neither, nil
	}
	proof, err := pairkernel.Pair(ctx, a, b, false, nil)
	if err != nil {
		return neither, err
	}
	switch c := proof.Containment; {
	case c == nil || c.BoundaryGapLower <= reach:
		return neither, nil
	case c.Inner == a:
		return firstInside, nil
	default:
		return secondInside, nil
	}
}

// solid reports a solid that states no wider bounds than its record's.
func solid(b *topo.Body) bool {
	return b.Kind == topo.BodySolid && b.Solid && b.Payload != nil && b.Wide == nil && b.LateWide == nil
}

// sameSolid reports whether two records state one solid: the same fields throughout, with no displacement between a record
// and what it denotes. Equal floats beside a displacement prove nothing.
func sameSolid(a, b topo.Payload) bool {
	switch p := a.(type) {
	case prismrecord.Payload:
		q, ok := b.(prismrecord.Payload)
		return ok && revolveseat.SamePrism(p, q)
	case revolveplan.Payload:
		q, ok := b.(revolveplan.Payload)
		return ok && revolveseat.SameRevolve(p, q)
	}
	return false
}
