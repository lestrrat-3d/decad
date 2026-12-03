package booleandispatch

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// RectangularUnion replaces an accepted shifted prism chain when its original
// operands denote exact cardinal boxes.
func RectangularUnion(shifted *topo.Body, operands []*topo.Body) (orthoshell.Part, float64, bool) {
	if len(operands) > orthoshell.MaxSourceBoxes || !slices.ContainsFunc(shifted.OperationWarnings, func(record opdiagnostic.Record) bool {
		return record.Code == opdiagnostic.CodeGapShiftApplied
	}) {
		return orthoshell.Part{}, 0, false
	}
	boxes := make([]box.AxisBox, len(operands))
	for i, operand := range operands {
		source, ok := rectangularSourceBox(operand)
		if !ok {
			return orthoshell.Part{}, 0, false
		}
		boxes[i] = source
	}
	return orthoshell.UnionSourceBoxes(boxes)
}

// RectangularCut rebuilds a refused Cut from an authenticated Boolean history
// that reduces to a rectangular stock less rectangular cutters.
func RectangularCut(target, tool *topo.Body, history boolchain.Source) (orthoshell.Part, float64, bool) {
	chain, ok := boolchain.Flatten(meshbool.OpCut, target, tool, history)
	if !ok || chain.Disjunction || chain.Literals[len(chain.Literals)-1].Body != tool {
		return orthoshell.Part{}, 0, false
	}
	boxes := make([]box.AxisBox, len(chain.Literals))
	for i, literal := range chain.Literals {
		if literal.Negated != (i > 0) {
			return orthoshell.Part{}, 0, false
		}
		source, ok := rectangularSourceBox(literal.Body)
		if !ok {
			return orthoshell.Part{}, 0, false
		}
		boxes[i] = source
	}
	return orthoshell.CutSourceBoxes(boxes[0], boxes[1:])
}

// rectangularSourceBox reads the source geometry of an undisplaced cardinal
// prism, whose exact world levels can lie between the floats used by the mesh.
func rectangularSourceBox(body *topo.Body) (box.AxisBox, bool) {
	pp, ok := body.Payload.(prismrecord.Payload)
	if !ok || !body.Solid || body.Kind != topo.BodySolid || pp.SurfaceResult ||
		pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		pp.BlendKind != "" || len(pp.BlendSegs) != 0 ||
		!box.CardinalBasis(pp.Frame.U(), pp.Frame.V(), pp.Frame.N()) || !box.SignedAxisTransform(pp.Xform) ||
		!proofbound.FiniteVec(pp.Frame.Origin()) || proofbound.IsNonFinite(pp.Z0) ||
		proofbound.IsNonFinite(pp.Z1) || pp.Z0 >= pp.Z1 {
		return box.AxisBox{}, false
	}
	r, ok := momentinput.AxisRectangle(pp.Profile)
	if !ok {
		return box.AxisBox{}, false
	}
	return box.SourceAxisBox(pp.Frame, pp.Xform, r3.Identity(),
		[2]float64{r.U0, r.U1}, [2]float64{r.V0, r.V1}, [2]float64{pp.Z0, pp.Z1})
}
