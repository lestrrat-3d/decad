package facetedrecord

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Build assembles the Faceted body from the payload: exact
// component/void analysis, per-source-face topology, and measurements with
// the composed proven bounds.
func Build(ctx context.Context, env topo.Env, pp Payload) (*topo.Body, error) {
	return BuildWithProof(ctx, env, pp, nil, measurement.Measurement{}, nil)
}

// BuildWithProof reuses a proof only for the evaluator's unchanged
// result mesh. Placement calls Build and proves its moved mesh anew.
func BuildWithProof(ctx context.Context, env topo.Env, pp Payload,
	audit *facetproof.MeshAudit, volume measurement.Measurement, volRat *big.Rat) (*topo.Body, error) {
	return BuildWithSourcePlaneProof(ctx, env, pp, audit, volume, volRat, false)
}

// BuildWithSourcePlaneProof also transfers finite source-plane bounds when
// the caller has certified the output as unshifted Boolean fragments.
func BuildWithSourcePlaneProof(ctx context.Context, env topo.Env, pp Payload,
	audit *facetproof.MeshAudit, volume measurement.Measurement, volRat *big.Rat, transfer bool) (*topo.Body, error) {
	return buildWithCarriers(ctx, env, pp, audit, volume, volRat, transfer, transfer, nil, nil)
}

// BuildWithAreaGeom is Build, and also returns, for each face of the body, the
// geometric area term that face takes from the built mesh: the smaller of
// FaceAreaGeom and, where the built payload sets AreaByBorder, its entry of
// BorderAreaTerms. A caller that needs those terms reads them here instead of
// computing both over the whole mesh again.
func BuildWithAreaGeom(ctx context.Context, env topo.Env, pp Payload) (*topo.Body, map[*topo.Face]float64, error) {
	faceGeom := map[*topo.Face]float64{}
	body, err := buildWithCarriers(ctx, env, pp, nil, measurement.Measurement{}, nil, false, false, nil, faceGeom)
	if err != nil {
		return nil, nil, err
	}
	return body, faceGeom, nil
}

func buildWithCarriers(ctx context.Context, env topo.Env, pp Payload,
	audit *facetproof.MeshAudit, volume measurement.Measurement, volRat *big.Rat,
	meshSlabs, placedSlabs bool, patchLabels []int, faceGeom map[*topo.Face]float64) (*topo.Body, error) {
	in := meshOfPayload(pp)
	if faceGeom == nil {
		faceGeom = map[*topo.Face]float64{}
	}
	in.faceGeom = faceGeom
	in.transferMeshSlabs, in.transferPlacedSlabs = meshSlabs, placedSlabs
	in.patchLabels = patchLabels
	body, faceOf, diameterReading, err := AssembleBody(ctx, env, in,
		audit, volume, volRat)
	if err != nil {
		return nil, err
	}
	pp.Diameter = diameterReading
	pp.FaceOf = faceOf
	pp.Enclosure = nil
	pp.AreaByBorder = !pp.BordersInSlack
	pp.AreaTerms = areaTermsOf(pp, orderedTerms(body, faceGeom))
	body.Payload = pp
	body.HeldChecks = slices.Clone(pp.HeldChecks)
	body.Wide, body.LateWide = pp.WideBound(), pp.LateWideBound()
	markUnplaced(body, pp)
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return body, nil
}

// BuildWithProofBounded uses the caller's single proof budget for the private
// direct-shell route. A false result refuses this route before publication.
// Existing BuildWithProof callers keep their independent work counters.
func BuildWithProofBounded(ctx context.Context, budget *proofbound.WorkBudget, env topo.Env, pp Payload,
	audit *facetproof.MeshAudit, volume measurement.Measurement, volRat *big.Rat) (*topo.Body, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if budget == nil || audit == nil || volRat == nil {
		return nil, false, nil
	}
	if err := budget.Err(); err != nil {
		return nil, false, boundedBuildError(ctx, err)
	}
	body, faceOf, diameterReading, ok, err := AssembleBodyBounded(ctx, budget, env, meshOfPayload(pp),
		audit, volume, volRat)
	if err != nil || !ok {
		return nil, ok, err
	}
	pp.Diameter = diameterReading
	pp.FaceOf = faceOf
	pp.Enclosure = nil
	pp.AreaByBorder = false
	pp.AreaTerms = AreaTerms{}
	body.Payload = pp
	body.HeldChecks = slices.Clone(pp.HeldChecks)
	body.Wide, body.LateWide = pp.WideBound(), pp.LateWideBound()
	markUnplaced(body, pp)
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if err := budget.Err(); err != nil {
		return nil, false, boundedBuildError(ctx, err)
	}
	return body, true, nil
}

// BuildWithProofReplay keeps the bounded single-shell arithmetic checks while
// admitting up to 65,536 facets under the caller's cumulative replay budget.
func BuildWithProofReplay(ctx context.Context, budget *proofbound.WorkBudget, env topo.Env, pp Payload,
	audit *facetproof.MeshAudit, volume measurement.Measurement, volRat *big.Rat, transferMeshSlabs bool) (*topo.Body, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if budget == nil || audit == nil || volRat == nil {
		return nil, false, nil
	}
	in := meshOfPayload(pp)
	in.transferMeshSlabs = transferMeshSlabs
	body, faceOf, diameter, ok, err := assembleBodyBounded(ctx, budget, env, in, audit, volume, volRat, 65536)
	if err != nil || !ok {
		return nil, ok, err
	}
	pp.Diameter = diameter
	pp.FaceOf = faceOf
	pp.Enclosure = nil
	pp.AreaByBorder = false
	pp.AreaTerms = AreaTerms{}
	body.Payload = pp
	body.HeldChecks = slices.Clone(pp.HeldChecks)
	body.Wide, body.LateWide = pp.WideBound(), pp.LateWideBound()
	markUnplaced(body, pp)
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if err := budget.Err(); err != nil {
		return nil, false, err
	}
	return body, true, nil
}

// ChargeAreaSlack adds extra to the AreaSlack of body, a body Build assembled
// from a Payload, and to every area bound AssembleBody composed from it: each
// face's and the body's. AreaSlack enters no other reading, so the result is
// the body Build would assemble from the payload with the larger AreaSlack, up
// to the rounding of the sums: each bound is its old value plus extra, rounded
// up. A zero extra changes nothing; a negative or non-finite one is
// ErrUnsupported.
func ChargeAreaSlack(body *topo.Body, extra float64) error {
	pp, ok := body.Payload.(Payload)
	if !ok {
		return fmt.Errorf("%w: the body holds no faceted payload", decaderr.ErrUnsupported)
	}
	if extra == 0 {
		return nil
	}
	if !(extra > 0) || proofbound.IsNonFinite(extra) {
		return fmt.Errorf("%w: an area slack charge must be finite and positive", decaderr.ErrUnsupported)
	}
	slack := proofbound.AbsSumUpper(pp.AreaSlack, extra)
	bound := proofbound.AbsSumUpper(body.Area.Bound.Base(), extra)
	if proofbound.IsNonFinite(slack) || proofbound.IsNonFinite(bound) {
		return fmt.Errorf("%w: the charged body has no finite area bound", decaderr.ErrUnsupported)
	}
	for _, f := range topobuild.Faces(body) {
		f.AreaBound = proofbound.AbsSumUpper(f.AreaBound, extra)
	}
	body.Area.Bound = units.SquareMillimeters(bound)
	body.Area.Exactness = measurement.ExactnessOf(bound)
	pp.AreaSlack = slack
	body.Payload = pp
	body.HeldChecks = slices.Clone(pp.HeldChecks)
	return nil
}

func meshOfPayload(pp Payload) Mesh {
	in := Mesh{Verts: pp.Verts, VertexBound: pp.VertexBound, Tris: pp.Tris, Src: pp.Src,
		Groups: pp.Groups, AxialSectionJoin: pp.AxialSectionJoin, BordersInSlack: pp.BordersInSlack,
		RimsSettled: pp.RimsSettled(), Unplaced: pp.UnplacedVertices(),
		VolSymDiff: pp.VolSymDiff, AreaSlack: pp.AreaSlack, DPair: pp.DPair, Enclosure: pp.Enclosure}
	return in
}

// markUnplaced gives the topological vertices at pp's unplaced corners the late WideBound: no surface bound says where such
// a corner is.
func markUnplaced(body *topo.Body, pp Payload) {
	marks := pp.UnplacedVertices()
	if marks == nil || body.LateWide == nil {
		return
	}
	// The largest reach stated for a position holds for the vertex there, zero for none.
	at := map[r3.Vec]float64{}
	for v, marked := range marks {
		if !marked {
			continue
		}
		reach := math.Inf(1)
		if len(pp.UnplacedReach) == len(marks) && pp.UnplacedReach[v] > 0 {
			reach = pp.UnplacedReach[v]
		}
		at[pp.Verts[v]] = max(at[pp.Verts[v]], reach)
	}
	for _, f := range topobuild.Faces(body) {
		for _, loop := range f.Loops {
			for _, ce := range loop.CoEdges {
				for _, v := range [2]*topo.Vertex{ce.Edge.Start, ce.Edge.End} {
					if v == nil || v.WideBound() != nil {
						continue
					}
					if reach, ok := at[v.Position]; ok {
						wide := body.LateWide
						if reach < wide.Reach {
							wide = &topo.WideBound{Reach: reach, Area: wide.Area, Derived: wide.Derived}
						}
						v.Note = &topo.VertexNote{Level: v.LevelToken(), Wide: wide}
					}
				}
			}
		}
	}
}

// orderedTerms lists faceGeom in body's Faces() order. It is nil when a face has no term.
func orderedTerms(body *topo.Body, faceGeom map[*topo.Face]float64) []float64 {
	faces := topobuild.Faces(body)
	out := make([]float64, len(faces))
	for i, f := range faces {
		g, ok := faceGeom[f]
		if !ok {
			return nil
		}
		out[i] = g
	}
	return out
}
