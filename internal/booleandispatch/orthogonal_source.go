package booleandispatch

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// RectangularUnion replaces an accepted shifted prism chain when its original
// operands denote exact cardinal boxes.
func RectangularUnion(shifted *topo.Body, operands []*topo.Body, reach float64) (orthoshell.SourceBoundary, [][]*topo.Face, bool) {
	if len(operands) > orthoshell.MaxSourceBoxes || !slices.ContainsFunc(shifted.OperationWarnings, func(record opdiagnostic.Record) bool {
		return record.Code == opdiagnostic.CodeGapShiftApplied
	}) {
		return orthoshell.SourceBoundary{}, nil, false
	}
	boxes := make([]box.AxisBox, len(operands))
	faces := make([][3][2]*topo.Face, len(operands))
	for i, operand := range operands {
		source, ok := rectangularSourceBox(operand)
		if !ok {
			return orthoshell.SourceBoundary{}, nil, false
		}
		faces[i], ok = rectangularSourceFaces(operand)
		if !ok {
			return orthoshell.SourceBoundary{}, nil, false
		}
		boxes[i] = source
	}
	source, ok := orthoshell.UnionSourceBoxes(boxes, reach)
	if !ok {
		return orthoshell.SourceBoundary{}, nil, false
	}
	facetFaces := make([][]*topo.Face, len(source.FacetFaces))
	for i, matches := range source.FacetFaces {
		if len(matches) == 0 {
			return orthoshell.SourceBoundary{}, nil, false
		}
		for _, match := range matches {
			facetFaces[i] = append(facetFaces[i], faces[match.Operand][match.Axis][match.Side])
		}
	}
	return source, facetFaces, true
}

// rectangularSourceFaces reads the six outward directions of a prism whose
// source record already proves it is a cardinal box.
func rectangularSourceFaces(body *topo.Body) ([3][2]*topo.Face, bool) {
	faces := topobuild.Faces(body)
	var sides [3][2]*topo.Face
	if len(faces) != 6 {
		return sides, false
	}
	for _, face := range faces {
		plane, ok := face.Surface.(surfacegeom.Plane)
		if !ok || len(face.Origins) == 0 {
			return sides, false
		}
		normal := plane.Frame.N()
		if face.Reversed {
			normal = normal.Scale(-1)
		}
		axis, side, ok := clearance.SignedAxis(normal)
		if !ok || sides[axis][side] != nil {
			return sides, false
		}
		sides[axis][side] = face
	}
	return sides, true
}

// RectangularCut rebuilds a refused Cut from an authenticated Boolean history
// that reduces to a rectangular stock less rectangular cutters.
func RectangularCut(target, tool *topo.Body, history boolchain.Source, reach float64) (orthoshell.SourceBoundary, bool) {
	chain, ok := boolchain.FlattenRecorded(meshbool.OpCut, target, tool, history)
	if !ok || chain.Disjunction || chain.Literals[len(chain.Literals)-1].Body != tool {
		return orthoshell.SourceBoundary{}, false
	}
	boxes := make([]box.AxisBox, len(chain.Literals))
	for i, literal := range chain.Literals {
		if literal.Negated != (i > 0) {
			return orthoshell.SourceBoundary{}, false
		}
		source, ok := rectangularSourceBox(literal.Body)
		if !ok {
			return orthoshell.SourceBoundary{}, false
		}
		boxes[i] = source
	}
	return orthoshell.CutSourceBoxes(boxes[0], boxes[1:], reach)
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
