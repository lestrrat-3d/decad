package verifyrun

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/boundaryaudit"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// uncut is a body that holds n, and the tools that its Cuts took from that one to make n. It is n itself with no tools
// unless n is an exact record that the kernel has no model of and history states it as a Cut's result.
func uncut(budget *proofbound.WorkBudget, history boolchain.Source, n *topo.Body) (*topo.Body, []*topo.Body, error) {
	src, ok := history.(boolchain.RecordedSource)
	if !ok {
		return n, nil, nil
	}
	var tools []*topo.Body
	for {
		if _, inset := n.Payload.(revolveinset.Payload); !inset {
			return n, tools, nil
		}
		kind, inputs, ok, err := boolchain.RecordedOperands(budget, src, n)
		if err != nil {
			return nil, nil, err
		}
		if !ok || kind != meshbool.OpCut {
			return n, tools, nil
		}
		n, tools = inputs[0], append(tools, inputs[1])
	}
}

// cutPairGap reads the gap of a pair from the bodies its members were cut from, where the nearest points are certain.
// Each member lies in its uncut body, so the members are at least as far apart as those bodies. Where every tool that
// was cut from one is farther from the other uncut body than the upper end of that gap, the nearest points of the
// uncut bodies lie in no tool, so they are still on the members and the upper end holds for them too. ok is false where
// no member was cut or one of these is not proven.
func cutPairGap(ctx context.Context, history boolchain.Source, a, b *topo.Body, cache *pairkernel.Cache) (pairkernel.Result, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	x, fromA, err := uncut(budget, history, a)
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	y, fromB, err := uncut(budget, history, b)
	if err != nil || len(fromA)+len(fromB) == 0 {
		return pairkernel.Result{}, false, err
	}
	res, fast := pairkernel.AxisBoxes(x, y)
	if !fast {
		if res, err = pairkernel.Pair(ctx, x, y, false, cache); err != nil {
			return pairkernel.Result{}, false, err
		}
	}
	if res.Verdict != boundaryaudit.PairDisjoint || !clearOf(ctx, fromA, y, res.Hi) || !clearOf(ctx, fromB, x, res.Hi) {
		// A tool over the nearest points can still give a closed-form gap at its rim or in its spherical seat.
		var rim bool
		switch {
		case len(fromA) == 1 && len(fromB) == 0:
			res, rim = roundCutGap(x, fromA[0], y)
		case len(fromB) == 1 && len(fromA) == 0:
			res, rim = roundCutGap(y, fromB[0], x)
		}
		if !rim {
			return pairkernel.Result{}, false, nil
		}
	}
	// The uncut bodies may be larger than the members, and the gate reads a lower bound on the pair's diameter.
	return withProvenanceGapDiameter(ctx, res, a, b)
}

func withProvenanceGapDiameter(ctx context.Context, res pairkernel.Result, a, b *topo.Body) (pairkernel.Result, bool, error) {
	res.Diam = 0
	for _, n := range [2]*topo.Body{a, b} {
		d, ok, err := pairkernel.BodyGateDiameter(ctx, n)
		if err != nil || !ok {
			return pairkernel.Result{}, false, err
		}
		res.Diam = math.Max(res.Diam, d)
	}
	return res, true, nil
}

// clearOf reports whether the box of each of tools is proven farther than reach from the box of other.
func clearOf(ctx context.Context, tools []*topo.Body, other *topo.Body, reach float64) bool {
	if len(tools) == 0 {
		return true
	}
	lo, hi, ok := enclosure(ctx, other)
	if !ok {
		return false
	}
	for _, tool := range tools {
		toolLo, toolHi, ok := enclosure(ctx, tool)
		if !ok {
			return false
		}
		gap, ok := box.CertifiedDisjointGap(toolLo, toolHi, lo, hi)
		if !ok || !(gap.Lo > reach) {
			return false
		}
	}
	return true
}

// enclosure is a box that holds n: its proven bounds, widened by the bound they state and rounded outward. ok is false
// where nothing proves such a box.
func enclosure(ctx context.Context, n *topo.Body) (lo, hi r3.Vec, ok bool) {
	held, ok := n.ProvenBounds(ctx)
	by := held.Bound.Base()
	if !ok || !(by >= 0) {
		return r3.Vec{}, r3.Vec{}, false
	}
	lo, hi = held.Min, held.Max
	if by > 0 {
		lo = r3.NewVec(math.Nextafter(lo.X-by, math.Inf(-1)), math.Nextafter(lo.Y-by, math.Inf(-1)),
			math.Nextafter(lo.Z-by, math.Inf(-1)))
		hi = r3.NewVec(math.Nextafter(hi.X+by, math.Inf(1)), math.Nextafter(hi.Y+by, math.Inf(1)),
			math.Nextafter(hi.Z+by, math.Inf(1)))
	}
	for _, v := range [6]float64{lo.X, lo.Y, lo.Z, hi.X, hi.Y, hi.Z} {
		if proofbound.IsNonFinite(v) {
			return r3.Vec{}, r3.Vec{}, false
		}
	}
	return lo, hi, true
}
