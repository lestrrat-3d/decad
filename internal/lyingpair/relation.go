// Package lyingpair answers a Boolean whose result is one of its operands or nothing, from how the two solids lie to each
// other (agent-docs/prism-boolean-design.md Part L).
package lyingpair

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boundaryaudit"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// relation is what is proven of how two solids lie to each other.
type relation int

const (
	// neither says that nothing is proven.
	neither relation = iota
	// apart says that the solids share no volume, and for a Union that they are further apart than the document's gap reach.
	apart
	// firstInside says that the first solid lies in the second. relate proves it further from the boundary than the gap reach,
	// and touching proves it exactly, with no distance.
	firstInside
	// secondInside is firstInside with the solids exchanged.
	secondInside
	// equal says that both records state one solid.
	equal
)

// relate proves how a and b lie to each other for op, or answers neither. It allocates nothing for a pair whose boxes meet
// and that no proof is asked of. It asks the pair kernel where one box lies in the other, and for a Cut or an Intersect
// also where one lies in the other on two axes, as a pin's in the box of the part whose hole it sticks out of.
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
	through := op != meshbool.OpUnion && (withinTwoAxes(a.Bounds, b.Bounds) || withinTwoAxes(b.Bounds, a.Bounds))
	if !inFirst && !inSecond && !through || a.AssumesCorner() || b.AssumesCorner() {
		return neither, nil
	}
	proof, err := pairkernel.Separation(ctx, a, b)
	if err != nil {
		return neither, err
	}
	switch c := proof.Containment; {
	case c == nil && op != meshbool.OpUnion && proof.Verdict == boundaryaudit.PairDisjoint && proof.Lo > reach:
		return apart, nil
	case c == nil || c.BoundaryGapLower <= reach:
		return neither, nil
	case c.Inner == a:
		return firstInside, nil
	default:
		return secondInside, nil
	}
}

// touching proves, for a Union or a Cut that relate leaves open, that a full Revolve lies in a straight prism and may touch its
// boundary. The names are those of the Revolve's flat faces that lie in a face of the prism. An Intersect of such a pair needs
// the prism's names on the Revolve's faces, which the routes before this one give.
func touching(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) (relation, map[*topo.Face][]provenance.Ref, error) {
	how, tool, prism := firstInside, a, b
	if _, turned := b.Payload.(revolveplan.Payload); turned && op == meshbool.OpUnion {
		how, tool, prism = secondInside, b, a
	}
	_, turned := tool.Payload.(revolveplan.Payload)
	_, straight := prism.Payload.(prismrecord.Payload)
	if op == meshbool.OpIntersect || !turned || !straight || !solid(tool) || !solid(prism) ||
		measurement.ReachesPast(tool.Bounds, prism.Bounds) || tool.AssumesCorner() || prism.AssumesCorner() {
		return neither, nil, nil
	}
	flush, ok, err := revolveseat.Within(ctx, tool, prism)
	if err != nil || !ok {
		return neither, nil, err
	}
	walls, names := topobuild.FacesByRole(prism), make(map[*topo.Face][]provenance.Ref, len(flush))
	for role, refs := range flush {
		names[walls[role]] = append(names[walls[role]], refs...)
	}
	return how, names, nil
}

// withinTwoAxes reports that inner's box lies in outer's on at least two axes. It only picks the pairs worth a proof.
func withinTwoAxes(inner, outer measurement.Box) bool {
	n := 0
	for _, within := range [...]bool{
		inner.Min.X >= outer.Min.X && inner.Max.X <= outer.Max.X,
		inner.Min.Y >= outer.Min.Y && inner.Max.Y <= outer.Max.Y,
		inner.Min.Z >= outer.Min.Z && inner.Max.Z <= outer.Max.Z,
	} {
		if within {
			n++
		}
	}
	return n >= 2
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
