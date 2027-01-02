// Package export writes decad bodies as STL, OBJ, 3MF, and AP214 STEP files.
package export

import (
	"context"
	"fmt"
	"io"
	"math"
	"slices"
	"strconv"
	"time"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/closedstep"
	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/facedeparture"
	"github.com/lestrrat-3d/decad/internal/heldproof"
	"github.com/lestrrat-3d/decad/internal/payloadclass"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/step"
	"github.com/lestrrat-3d/step/ap214"
	"github.com/lestrrat-3d/units"
	"github.com/lestrrat-go/option/v3"
)

// STEPOption configures the STEP writer.
type STEPOption interface {
	option.Interface
	stepOption()
}

type stepOption struct{ option.Interface }

func (stepOption) stepOption() {}

type identSTEPHeader struct{}
type identSTEPName struct{}
type identSTEPTimestamp struct{}
type identSTEPAuthor struct{}
type identSTEPOrganization struct{}

// WithSTEPHeader supplies the complete Part 21 header. It cannot be combined
// with individual STEP field options. If supplied more than once, the last
// header wins.
func WithSTEPHeader(header step.Header) STEPOption {
	return stepOption{option.New(identSTEPHeader{}, header)}
}

// WithSTEPName sets the file name and product name in a STEP file.
func WithSTEPName(name string) STEPOption {
	return stepOption{option.New(identSTEPName{}, name)}
}

// WithSTEPTimestamp sets the STEP file's timestamp.
func WithSTEPTimestamp(timestamp time.Time) STEPOption {
	return stepOption{option.New(identSTEPTimestamp{}, timestamp)}
}

// WithSTEPAuthor sets the STEP file's author.
func WithSTEPAuthor(author string) STEPOption {
	return stepOption{option.New(identSTEPAuthor{}, author)}
}

// WithSTEPOrganization sets the STEP file's organization.
func WithSTEPOrganization(organization string) STEPOption {
	return stepOption{option.New(identSTEPOrganization{}, organization)}
}

// NewSTEPFile builds an AP214 file from one solid or supported sheet. It runs
// no check of the body: call Verify for those. A refusal a verification has
// already found for the body is returned. tol is Body.Tessellate's chord tolerance. The caller supplies the mandatory
// header fields, including a timestamp; AP214's schema replaces Header.Schemas.
// Supported plane, cylinder, cone, sphere and torus boundaries retain analytic
// faces, lines, circles and ellipses. Other boundaries write their mesh as planar ADVANCED_FACE faces: one for each
// connected part of a source face whose triangles lie exactly on one plane, else one per triangle.
// A solid with cavities writes a BREP_WITH_VOIDS: the outer shell and each void
// shell as an ORIENTED_CLOSED_SHELL
// (agent-docs/step-export-design.md §9). A round cavity that a Cut left strictly inside a prism is written with its
// exact faces on the body that Cut returned, although it holds a mesh. A body of several lumps writes one
// solid per lump, all as items of one representation. A supported sheet is an open surface model.
// ctx and body must not be nil.
func NewSTEPFile(ctx context.Context, body *decad.Body, tol units.Value, header step.Header) (step.Document, error) {
	return newSTEPFile(ctx, body, tol, header, analyticSTEPPreferred)
}

// NewFacetedSTEPFile writes the tessellation as planar STEP faces, one per triangle.
// It accepts the same arguments and checks as NewSTEPFile. ctx and body must
// not be nil.
func NewFacetedSTEPFile(ctx context.Context, body *decad.Body, tol units.Value, header step.Header) (step.Document, error) {
	return newSTEPFile(ctx, body, tol, header, facetedSTEPRequired)
}

type stepFileMode uint8

const (
	analyticSTEPPreferred stepFileMode = iota
	facetedSTEPRequired
	compactSTEPFallback
)

func newSTEPFile(ctx context.Context, body *decad.Body, tol units.Value, header step.Header, mode stepFileMode) (step.Document, error) {
	if ctx == nil {
		return step.Document{}, fmt.Errorf("export: STEP: %w: nil context", decad.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return step.Document{}, err
	}
	if body == nil {
		return step.Document{}, fmt.Errorf("export: STEP: %w: nil body", decad.ErrDegenerate)
	}
	plan, err := planSTEPBodyMode(stationbound.WithChordTrigMemo(ctx), body, tol, mode == facetedSTEPRequired)
	if err != nil {
		return step.Document{}, err
	}
	plan.compactFacets = mode == compactSTEPFallback &&
		len(plan.solids) == 1 && len(plan.solids[0].voids) == 0 && !hasShortEdge(plan.vertices, plan.triangles)
	return assembleSTEPFile(ctx, body, header, plan)
}

// stepPlan is one admitted body's writer arm and mesh
// (agent-docs/step-export-design.md).
type stepPlan struct {
	sheet    bool
	analytic bool
	// standIn, not nil, is the exact body whose faces are written in place of the planned body's mesh.
	standIn *decad.Body
	// stated reports whether the faces are proven to keep within statedUncertainty, which the file then states.
	stated        bool
	compactFacets bool
	closed        *closedstep.Coverage
	cylinders     map[*decad.Face]cylinderWallOrientation
	vertices      []r3.Vec
	triangles     [][3]int
	components    []int
	sheetFaces    []int
	sheetClosed   []bool
	solids        []meshSolid
	// faceLabels gives each triangle of a faceted solid its source face's number, counted from 0 by first
	// appearance in triangle order.
	faceLabels []int
	// wholeFlat writes each flat source face of a faceted solid as one face (flatFacets), else one face per triangle.
	wholeFlat bool
}

// planSTEPBody admits body, a non-nil solid, and picks its writer arm. The
// faceted arm tessellates at tol and checks the mesh against the body's
// shells; the analytic arm reads the body's own record. Neither runs a check
// the body carries (stepVerification). ctx must not be nil.
func planSTEPBody(ctx context.Context, body *decad.Body, tol units.Value) (stepPlan, error) {
	return planSTEPBodyMode(ctx, body, tol, false)
}

func planSTEPBodyMode(ctx context.Context, body *decad.Body, tol units.Value, forceFaceted bool) (stepPlan, error) {
	var cylinders map[*decad.Face]cylinderWallOrientation
	if body.Kind() == decad.BodySheet {
		level, err := stepVerification(ctx, body, tol)
		if err != nil {
			return stepPlan{}, err
		}
		mesh, err := body.Tessellate(ctx, tol, decad.WithVerification(level))
		if err != nil {
			return stepPlan{}, err
		}
		vertices, triangles := mesh.Vertices(), mesh.Triangles()
		checked, err := decad.NewMeshBody(ctx, vertices, triangles)
		if err != nil {
			return stepPlan{}, err
		}
		groups, faceGroups, closed, err := sheetGroups(ctx, body, mesh.SourceFaces(), triangles, checked.Report())
		if err != nil {
			return stepPlan{}, err
		}
		// A face that chords a curve is not proven to lie on its analytic loops, so such a sheet is written as facets.
		analytic := false
		if !forceFaceted && !slices.ContainsFunc(body.Faces(), func(f *decad.Face) bool { return facedeparture.Chorded(f) }) {
			cylinders, analytic, err = admitAnalyticSTEP(ctx, body)
			if err != nil {
				return stepPlan{}, err
			}
		}
		if analytic {
			if err := writtenWithin(body, tol); err != nil {
				return stepPlan{}, err
			}
		}
		return stepPlan{sheet: true, analytic: analytic, stated: analytic && allKeepStated(body), cylinders: cylinders, vertices: vertices, triangles: triangles,
			components: groups, sheetFaces: faceGroups, sheetClosed: closed}, nil
	}
	if body.Kind() != decad.BodySolid || !body.IsSolid() {
		return stepPlan{}, fmt.Errorf("export: STEP: %w: body does not enclose a valid region", decad.ErrNotSolid)
	}
	level, err := stepVerification(ctx, body, tol)
	if err != nil {
		return stepPlan{}, err
	}
	if !forceFaceted && level == decad.VerifyNone {
		if plan, ok, err := planStandInSTEP(ctx, body, tol); ok || err != nil {
			return plan, err
		}
	}
	shells := body.Shells()
	analytic, stated := false, false
	var closed *closedstep.Coverage
	if !forceFaceted && lumpsHaveOneOuterShell(body) {
		if len(body.Faces()) == 1 {
			c, ok, e := admitClosedSTEP(ctx, body)
			if e != nil {
				return stepPlan{}, e
			}
			if ok {
				closed = &c
				analytic, stated = true, true
			}
		}
		if closed == nil {
			if cylinders, analytic, err = admitAnalyticSTEP(ctx, body); err != nil {
				return stepPlan{}, err
			}
			analytic = analytic && edgesPaired(body)
			stated = analytic && allKeepStated(body)
		}
	}
	// A closed single face is not checked: the body holds no vertex or edge there. The seam vertex and circles that
	// addClosedRing writes for it are unchecked too, their rounding being of the order of 1e-17 mm.
	if analytic && closed == nil {
		if err := writtenWithin(body, tol); err != nil {
			return stepPlan{}, err
		}
	}
	if analytic && level == decad.VerifyNone {
		// The analytic arm writes the body's own faces and edges and needs no mesh.
		return stepPlan{analytic: true, stated: stated, closed: closed, cylinders: cylinders}, nil
	}

	mesh, err := body.Tessellate(ctx, tol, decad.WithVerification(level))
	if err != nil {
		return stepPlan{}, err
	}
	vertices, triangles := mesh.Vertices(), mesh.Triangles()
	components, count, err := checkMesh(ctx, vertices, triangles)
	if err != nil {
		return stepPlan{}, err
	}
	if count != len(shells) {
		return stepPlan{}, fmt.Errorf("export: STEP: %w: the mesh holds %d connected shells and the body %d",
			decad.ErrUnsupported, count, len(shells))
	}

	var solids []meshSolid
	var labels []int
	if !analytic {
		sources := mesh.SourceFaces()
		if solids, err = meshSolids(body, sources, vertices, triangles, components, count); err != nil {
			return stepPlan{}, err
		}
		if labels, err = faceLabels(sources); err != nil {
			return stepPlan{}, err
		}
	}
	// The wire's bound describes the mesh its receiver reads, so only the writers that write flat faces whole
	// remove needles. meshSolids has read the mesh; the split keeps every facet set.
	if !analytic && !forceFaceted {
		if triangles, labels, err = stepbrep.SplitNeedles(ctx, vertices, triangles, labels); err != nil {
			return stepPlan{}, err
		}
	}
	return stepPlan{
		analytic: analytic, stated: stated, closed: closed, cylinders: cylinders, vertices: vertices, triangles: triangles,
		components: components, solids: solids, faceLabels: labels, wholeFlat: !forceFaceted,
	}, nil
}

// planStandInSTEP plans the faces of the exact body that stands in for body's mesh (agent-docs/step-export-design.md
// §9). ok=false is a miss, and body is then planned as it is: only a context error is returned.
func planStandInSTEP(ctx context.Context, body *decad.Body, tol units.Value) (stepPlan, bool, error) {
	v, ok, err := closedstep.StandIn(ctx, body)
	exact, isBody := v.(*decad.Body)
	if err != nil || !ok || !isBody || !lumpsHaveOneOuterShell(exact) {
		return stepPlan{}, false, ctx.Err()
	}
	cylinders, analytic, err := admitAnalyticSTEP(ctx, exact)
	if err != nil || !analytic || !edgesPaired(exact) || writtenWithin(exact, tol) != nil {
		return stepPlan{}, false, ctx.Err()
	}
	return stepPlan{analytic: true, stated: allKeepStated(exact), cylinders: cylinders, standIn: exact}, true, nil
}

// writtenWithin refuses a tol that the vertices and circles the analytic arm writes for body do not keep: a vertex
// whose [decad.Vertex] bound is above tol, or a circle or arc edge with an end farther than tol from the circle written
// for it. The vertex bounds of a faceted body are not read: a mesh Boolean states them above tight tolerances at
// ordinary coordinates. It only refuses (agent-docs/step-export-design.md, geometry contract).
func writtenWithin(body *decad.Body, tol units.Value) error {
	limit, err := tol.In(units.Millimeter)
	if err != nil {
		return err
	}
	var vertices []*decad.Vertex
	if !payloadclass.HoldsFacets(body) {
		vertices = body.Vertices()
	}
	for _, v := range vertices {
		bound := v.Position().Bound
		worst, err := bound.In(units.Millimeter)
		if err != nil {
			return err
		}
		if worst > limit {
			return fmt.Errorf("export: STEP: %w: requested tolerance %s is below a vertex bound of %s; retry with a tolerance of at least %s",
				decad.ErrUnsupported, tol, bound, bound)
		}
	}
	for _, edge := range body.Edges() {
		var center, axis r3.Vec
		var radius units.Value
		switch curve := edge.Curve().(type) {
		case decad.Circle3:
			center, axis, radius = curve.Center, curve.Axis, curve.Radius
		case decad.Arc3:
			center, axis, radius = curve.Center, curve.Axis, curve.Radius
		default:
			continue
		}
		r, err := radius.In(units.Millimeter)
		if err != nil {
			return err
		}
		for _, v := range []*decad.Vertex{edge.Start(), edge.End()} {
			from := v.Position().Value.Sub(center)
			along := from.Dot(axis)
			off := math.Hypot(from.Sub(axis.Scale(along)).Len()-r, along)
			if off > limit {
				return fmt.Errorf("export: STEP: %w: a vertex lies %s from its circle, above the requested tolerance %s",
					decad.ErrUnsupported, units.Millimeters(off), tol)
			}
		}
	}
	return nil
}

// stepVerification is the level the writer asks the body's mesh at. The writer
// runs no check the body carries: those are Document.Verify's
// (agent-docs/step-export-design.md, geometry contract), so it asks for
// VerifyNone, which chords and audits the same closed mesh. A direct faceted
// mesh held beside a cut returns its own known refusal here. The other paths
// use VerifyBoundary to relay a failed check. It refuses a tol no mesh accepts, so
// the arm that builds no mesh refuses the same arguments.
func stepVerification(ctx context.Context, body *decad.Body, tol units.Value) (decad.Verification, error) {
	chord, err := sectionrecord.MagnitudeIn(tol, units.Length, units.Millimeter, "the chord tolerance")
	if err != nil {
		return 0, err
	}
	if chord == 0 {
		return 0, fmt.Errorf("export: STEP: %w: a zero chord tolerance admits no chord", decad.ErrDegenerate)
	}
	if applies, refusal := heldproof.OwnFacetedRefusal(body); applies {
		return decad.VerifyNone, refusal
	}
	if _, refusal := heldproof.Passed(ctx, body); refusal != nil {
		return decad.VerifyBoundary, nil //nolint:nilerr // the mesh asked at this level returns the refusal
	}
	return decad.VerifyNone, nil
}

// edgesPaired reports whether every edge of body's loops lies between two
// faces. The analytic arm writes each edge once for both faces, so this is what
// closes its shell; the faceted arm reads the same from its mesh (checkMesh).
func edgesPaired(body *decad.Body) bool {
	for _, face := range body.Faces() {
		for _, loop := range face.Loops() {
			for _, edge := range loop.Edges() {
				if len(edge.Faces()) != 2 {
					return false
				}
			}
		}
	}
	return true
}

// faceLabels numbers each triangle's source face from 0 by first appearance in triangle order
// (agent-docs/step-export-design.md, face labels). A triangle with no source face is ErrUnsupported: the
// tessellation contract gives every facet one.
func faceLabels(sources []*decad.Face) ([]int, error) {
	numbers := make(map[*decad.Face]int)
	labels := make([]int, len(sources))
	for i, f := range sources {
		if f == nil {
			return nil, fmt.Errorf("export: STEP: %w: facet %d has no source face", decad.ErrUnsupported, i)
		}
		k, ok := numbers[f]
		if !ok {
			k = len(numbers)
			numbers[f] = k
		}
		labels[i] = k
	}
	return labels, nil
}

// assembleSTEPFile writes the product structure and the shell of one admitted
// body: its analytic faces when the plan is analytic, else one planar face per
// triangle of the mesh, grouped into solids.
func assembleSTEPFile(ctx context.Context, body *decad.Body, header step.Header, plan stepPlan) (step.Document, error) {
	productDescription := "faceted decad solid"
	if plan.analytic {
		productDescription = "analytic decad solid"
	}
	if plan.sheet {
		productDescription = "faceted decad sheet"
		if plan.analytic {
			productDescription = "analytic decad sheet"
		}
	}
	b := &fileBuilder{Builder: ap214.NewBuilder(header)}
	sc := b.addSTEPContext(plan.statesUncertainty(), !plan.statesUncertainty())
	product := b.Add(ap214.Product("1", header.Name, productDescription, sc.productContext))
	b.Add(ap214.ProductRelatedProductCategory("part", product))
	formation := b.Add(ap214.ProductDefinitionFormation("1", "", product))
	definitionContext := b.Add(ap214.ProductDefinitionContext("part definition", sc.app, "design"))
	definition := b.Add(ap214.ProductDefinition("design", "", formation, definitionContext))
	shape := b.Add(ap214.ProductDefinitionShape("shape", "", definition))

	if plan.sheet {
		model, err := b.addSTEPSheet(ctx, body, header.Name, plan)
		if err != nil {
			return step.Document{}, err
		}
		representation := b.Add(step.NewEntity("MANIFOLD_SURFACE_SHAPE_REPRESENTATION", step.String(header.Name), step.NewList(model), sc.of(plan)))
		b.Add(ap214.ShapeDefinitionRepresentation(shape, representation))
		return b.Build()
	}
	var representation step.Reference
	if plan.compactFacets {
		compact, err := b.addCompactSTEPRepresentation(ctx, header.Name, plan, sc.of(plan))
		if err != nil {
			return step.Document{}, err
		}
		representation = compact
	} else {
		items, err := b.addSTEPSolids(ctx, body, header.Name, plan)
		if err != nil {
			return step.Document{}, err
		}
		representation = b.Add(ap214.AdvancedBrepShapeRepresentation(header.Name, sc.of(plan), items...))
	}
	b.Add(ap214.ShapeDefinitionRepresentation(shape, representation))
	if err := ctx.Err(); err != nil {
		return step.Document{}, err
	}
	return b.Build()
}

// compactEdgeFloor is the shortest facet edge, in millimetres, the compact
// writer takes. A POLY_LOOP has no edge of its own, so a reader that merges
// points this close, as OCCT does at 1e-7 mm, drops a side of the facet and
// reads an invalid solid. The edge curves of the other faceted writer keep it.
const compactEdgeFloor = 1e-7

// hasShortEdge reports whether a triangle side is shorter than compactEdgeFloor.
func hasShortEdge(vertices []r3.Vec, triangles [][3]int) bool {
	for _, tri := range triangles {
		for j := range 3 {
			side := vertices[tri[(j+1)%3]].Sub(vertices[tri[j]])
			if side.Dot(side) < compactEdgeFloor*compactEdgeFloor {
				return true
			}
		}
	}
	return false
}

// compactSTEPRecords counts the records addCompactSTEPRepresentation and the
// product link add: a point per vertex, four plane and three face records per
// facet, and four records for the shell, solid, representation, and product
// link.
func compactSTEPRecords(plan stepPlan) uint64 {
	return uint64(len(plan.vertices)) + 7*uint64(len(plan.triangles)) + 4
}

// addCompactSTEPRepresentation writes the facets of one closed shell.
func (b *fileBuilder) addCompactSTEPRepresentation(
	ctx context.Context, name string, plan stepPlan, representationContext step.Reference,
) (step.Reference, error) {
	vertices := plan.vertices
	normals, err := triangleNormals(vertices, plan.triangles)
	if err != nil {
		return 0, fmt.Errorf("export: STEP: %w", err)
	}
	if records := compactSTEPRecords(plan); records <= math.MaxInt {
		b.Grow(int(records))
	}
	facets, err := plan.facets(ctx, normals)
	if err != nil {
		return 0, err
	}
	points := make([]step.Reference, len(vertices))
	for i, point := range vertices {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		if !facets.dropped[i] {
			points[i] = b.Add(ap214.CartesianPoint("", real3(point)))
		}
	}
	faces := make([]step.Reference, len(facets.faces))
	for i, facet := range facets.faces {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		plane, _ := b.addFacetPlane([3]int(facet.loops[0][:3]), facet.normal, vertices, points)
		bounds := make([]step.Value, len(facet.loops))
		for l, corners := range facet.loops {
			refs := make([]step.Value, len(corners))
			for k, v := range corners {
				refs[k] = points[v]
			}
			loop := b.Add(step.NewEntity("POLY_LOOP", step.String(""), step.NewList(refs...)))
			bounds[l] = b.addFacetBound(l, loop)
		}
		faces[i] = b.Add(step.NewEntity("FACE_SURFACE",
			step.String(faceLabelName(facet.label)), step.NewList(bounds...), plane, step.Enumeration("T"),
		))
	}
	shell := b.Add(ap214.ClosedShell("", faces...))
	solid := b.Add(step.NewEntity("FACETED_BREP", step.String(name), shell))
	return b.Add(step.NewEntity("FACETED_BREP_SHAPE_REPRESENTATION",
		step.String(name), step.NewList(solid), representationContext,
	)), nil
}

// statedUncertainty is the uncertainty, in the file's millimetres, that the
// context of every part with exact faces states: the proven departure of each
// of its faces, edges and vertices from the body is at most this
// (agent-docs/step-export-design.md "Geometry contract"). The writer prints the
// shortest decimal text that gives a float back bit for bit, so printing adds
// nothing to it.
const statedUncertainty = 1e-7

// statesUncertainty reports whether the part plan writes refers to the context that states statedUncertainty.
func (plan stepPlan) statesUncertainty() bool {
	return plan.analytic && plan.stated
}

// stepContext holds the shared representation and application contexts the
// products of a file refer to. exact states statedUncertainty and faceted
// states none, for a faceted part and for an exact one whose faces are not proven that near; one a file does not use
// is zero.
type stepContext struct{ exact, faceted, productContext, app step.Reference }

// of is the context of a part written by plan.
func (c stepContext) of(plan stepPlan) step.Reference {
	if plan.statesUncertainty() {
		return c.exact
	}
	return c.faceted
}

// shared is the context of the file's own records: the one that states nothing, if a part refers to it.
func (c stepContext) shared() step.Reference {
	if c.faceted != 0 {
		return c.faceted
	}
	return c.exact
}

// addSTEPContext writes the units, a geometric representation context for the
// exact parts and one for the faceted parts, each only where it is asked for,
// the application context and protocol, and the product context.
func (b *fileBuilder) addSTEPContext(exact, faceted bool) stepContext {
	millimetre := b.Add(ap214.Millimetre())
	radian := b.Add(ap214.Radian())
	steradian := b.Add(ap214.Steradian())
	var c stepContext
	if exact {
		uncertainty := b.Add(step.NewEntity("UNCERTAINTY_MEASURE_WITH_UNIT",
			step.Typed{Type: "LENGTH_MEASURE", Value: step.Real(statedUncertainty)}, millimetre,
			step.String("distance_accuracy_value"), step.String("largest departure of a face, edge or vertex")))
		c.exact = b.Add(step.NewComplexEntity(
			step.NewRecord("GEOMETRIC_REPRESENTATION_CONTEXT", step.Integer(3)),
			step.NewRecord("GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT", step.NewList(uncertainty)),
			step.NewRecord("GLOBAL_UNIT_ASSIGNED_CONTEXT", step.NewList(millimetre, radian, steradian)),
			step.NewRecord("REPRESENTATION_CONTEXT", step.String("3D"), step.String("model")),
		))
	}
	if faceted {
		c.faceted = b.Add(ap214.GeometricRepresentationContext("3D", "model", millimetre, radian, steradian))
	}
	c.app = b.Add(ap214.ApplicationContext("automotive design"))
	b.Add(ap214.ApplicationProtocolDefinition("international standard", 2003, c.app))
	c.productContext = b.Add(ap214.ProductContext("mechanical parts", c.app, "mechanical"))
	return c
}

// addSTEPSolids writes the plan's faces and returns one item per lump,
// MANIFOLD_SOLID_BREP or BREP_WITH_VOIDS, named name.
func (b *fileBuilder) addSTEPSolids(ctx context.Context, body *decad.Body, name string, plan stepPlan) ([]step.Reference, error) {
	if plan.standIn != nil {
		body = plan.standIn
	}
	var faces []step.Reference
	var faceComponent []int
	var err error
	if plan.analytic {
		if plan.closed != nil {
			if plan.closed.Ring {
				faces = b.addClosedRing(*plan.closed)
			} else {
				faces = b.addClosedSphere(*plan.closed)
			}
		} else {
			faces, err = b.addAnalyticFaces(ctx, body, plan.cylinders)
		}
		if err != nil {
			return nil, err
		}
	} else {
		vertices := plan.vertices
		normals, err := triangleNormals(vertices, plan.triangles)
		if err != nil {
			return nil, fmt.Errorf("export: STEP: %w", err)
		}
		facets, err := plan.facets(ctx, normals)
		if err != nil {
			return nil, err
		}
		pointRefs := make([]step.Reference, len(vertices))
		vertexRefs := make([]step.Reference, len(vertices))
		for i, p := range vertices {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			if !facets.dropped[i] {
				pointRefs[i] = b.Add(ap214.CartesianPoint("", real3(p)))
				vertexRefs[i] = b.Add(ap214.VertexPoint("", pointRefs[i]))
			}
		}

		edges := make(map[edgeKey]step.Reference, len(plan.triangles)*3/2)
		faces = make([]step.Reference, 0, len(facets.faces))
		for _, facet := range facets.faces {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			faces = append(faces, b.addFacet(facet, faceLabelName(facet.label), vertices, pointRefs, vertexRefs, edges))
			faceComponent = append(faceComponent, facet.component)
		}
	}
	if plan.analytic {
		return b.addAnalyticLumps(body, name, faces), nil
	}
	var items []step.Reference
	count := 0
	for _, solid := range plan.solids {
		count += 1 + len(solid.voids)
	}
	perComponent := make([][]step.Reference, count)
	for i, face := range faces {
		perComponent[faceComponent[i]] = append(perComponent[faceComponent[i]], face)
	}
	for _, solid := range plan.solids {
		var voids [][]step.Reference
		for _, c := range solid.voids {
			voids = append(voids, perComponent[c])
		}
		items = append(items, b.addSolid(name, perComponent[solid.outer], voids))
	}
	return items, nil
}

// addSolid writes one lump from the faces of its outer shell and of each void shell: a MANIFOLD_SOLID_BREP, or a
// BREP_WITH_VOIDS where it has a void.
func (b *fileBuilder) addSolid(name string, outer []step.Reference, voids [][]step.Reference) step.Reference {
	outerShell := b.Add(ap214.ClosedShell("", outer...))
	if len(voids) == 0 {
		return b.Add(ap214.ManifoldSolidBrep(name, outerShell))
	}
	refs := make([]step.Reference, 0, len(voids))
	for _, faces := range voids {
		// A void's faces already look into the cavity, away from the material, which
		// is the orientation BREP_WITH_VOIDS asks of its void shells.
		closed := b.Add(ap214.ClosedShell("", faces...))
		refs = append(refs, b.Add(ap214.OrientedClosedShell("", closed, true)))
	}
	return b.Add(ap214.BrepWithVoids(name, outerShell, refs...))
}

// STEP writes one AP214 file. Supply the name, author, and organization
// as options, or use WithSTEPHeader for a complete step.Header. When no
// timestamp option is supplied, STEP uses the current UTC time.
// A faceted solid with one closed outer shell uses a compact FACETED_BREP,
// unless a facet edge is shorter than 1e-7 mm: the file then holds the same
// facets as NewSTEPFile writes them.
// A file with analytic surfaces is refused with decad.ErrUnsupported where a vertex bound of a body that is not faceted,
// or the distance from an end of a circle or arc to the circle written for it, is above tol.
// Geometry and references are built before the writer is touched. Invalid
// header data also leaves the writer untouched. An I/O error may leave a
// partial file. ctx, w, and body must not be nil.
func STEP(ctx context.Context, w io.Writer, body *decad.Body, tol units.Value, opts ...STEPOption) error {
	if ctx == nil {
		return fmt.Errorf("export: STEP: %w: nil context", decad.ErrDegenerate)
	}
	if w == nil {
		return fmt.Errorf("export: STEP: %w: nil writer", decad.ErrDegenerate)
	}
	header, err := stepHeader(opts, "decad solid")
	if err != nil {
		return err
	}
	file, err := newSTEPFile(ctx, body, tol, header, compactSTEPFallback)
	if err != nil {
		return err
	}
	return file.Write(w)
}

// stepHeader folds the writer options into a Part 21 header whose description
// is description.
func stepHeader(opts []STEPOption, description string) (step.Header, error) {
	var name, author, organization *string
	var timestamp *time.Time
	var fullHeader *step.Header
	for _, opt := range opts {
		if opt == nil {
			return step.Header{}, fmt.Errorf("export: STEP: %w: nil option", decad.ErrDegenerate)
		}
		switch opt.Ident().(type) {
		case identSTEPHeader:
			value, ok := option.Get[step.Header](opt)
			if !ok {
				return step.Header{}, fmt.Errorf("export: STEP: %w: invalid header option", decad.ErrDegenerate)
			}
			fullHeader = &value
		case identSTEPName:
			value, _ := option.Get[string](opt)
			name = &value
		case identSTEPTimestamp:
			value, _ := option.Get[time.Time](opt)
			timestamp = &value
		case identSTEPAuthor:
			value, _ := option.Get[string](opt)
			author = &value
		case identSTEPOrganization:
			value, _ := option.Get[string](opt)
			organization = &value
		}
	}
	if fullHeader != nil && (name != nil || author != nil || organization != nil || timestamp != nil) {
		return step.Header{}, fmt.Errorf("export: STEP: %w: WithSTEPHeader cannot be combined with field options", decad.ErrDegenerate)
	}
	if fullHeader != nil {
		return *fullHeader, nil
	}
	header := step.Header{
		Description:         []string{description},
		Timestamp:           time.Now().UTC(),
		PreprocessorVersion: "decad export",
		OriginatingSystem:   "decad",
	}
	if name != nil {
		header.Name = *name
	}
	if timestamp != nil {
		header.Timestamp = *timestamp
	}
	if author != nil {
		header.Authors = []string{*author}
	}
	if organization != nil {
		header.Organizations = []string{*organization}
	}
	if header.Name == "" || len(header.Authors) == 0 || header.Authors[0] == "" ||
		len(header.Organizations) == 0 || header.Organizations[0] == "" {
		return step.Header{}, fmt.Errorf("export: STEP: %w: name, author, and organization are required", decad.ErrDegenerate)
	}
	return header, nil
}

type fileBuilder struct{ *step.Builder }

type edgeKey struct{ a, b int }

func orderedEdge(a, b int) edgeKey {
	if a < b {
		return edgeKey{a, b}
	}
	return edgeKey{b, a}
}

func real3(v r3.Vec) [3]step.Real {
	return [3]step.Real{step.Real(v.X), step.Real(v.Y), step.Real(v.Z)}
}

// faceLabelName names a faceted solid's source face number k.
func faceLabelName(k int) string { return "decad:face:" + strconv.Itoa(k) }

// addFacetPlane shares the plane construction between both facet encodings.
func (b *fileBuilder) addFacetPlane(tri [3]int, z r3.Vec, vertices []r3.Vec, points []step.Reference) (step.Reference, r3.Vec) {
	x, ok := vertices[tri[1]].Sub(vertices[tri[0]]).Normalize()
	if !ok {
		e := longestEdge(tri, vertices)
		if x, ok = e.Sub(z.Scale(e.Dot(z))).Normalize(); !ok {
			x, _ = anyPerpendicular(z)
		}
	}
	axis := b.Add(ap214.Direction("", real3(z)))
	refDirection := b.Add(ap214.Direction("", real3(x)))
	placement := b.Add(ap214.Axis2Placement3D("", points[tri[0]], axis, refDirection))
	return b.Add(ap214.Plane("", placement)), x
}

// addFacetBound bounds a faceted face with loop number l, the outer one first.
func (b *fileBuilder) addFacetBound(l int, loop step.Reference) step.Reference {
	if l == 0 {
		return b.Add(ap214.FaceOuterBound("", loop, true))
	}
	return b.Add(ap214.FaceBound("", loop, true))
}

// addFacet writes one facet face as a planar ADVANCED_FACE named name, sharing edges through edges.
func (b *fileBuilder) addFacet(facet stepFacet, name string, vertices []r3.Vec, points, topologicalVertices []step.Reference,
	edges map[edgeKey]step.Reference) step.Reference {
	plane, x := b.addFacetPlane([3]int(facet.loops[0][:3]), facet.normal, vertices, points)
	bounds := make([]step.Reference, len(facet.loops))
	for l, corners := range facet.loops {
		oriented := make([]step.Reference, 0, len(corners))
		for j := range corners {
			u, v := corners[j], corners[(j+1)%len(corners)]
			oriented = append(oriented, b.Add(ap214.OrientedEdge("",
				b.addFacetEdge(orderedEdge(u, v), x, vertices, points, topologicalVertices, edges), u < v)))
		}
		bounds[l] = b.addFacetBound(l, b.Add(ap214.EdgeLoop("", oriented...)))
	}
	return b.Add(ap214.AdvancedFace(name, plane, true, bounds...))
}

// addFacetEdge is the line edge of a faceted solid between key's two vertices, written once. x is a direction in the
// plane of the face that asks first.
func (b *fileBuilder) addFacetEdge(key edgeKey, x r3.Vec, vertices []r3.Vec, points, topologicalVertices []step.Reference,
	edges map[edgeKey]step.Reference) step.Reference {
	if edge, exists := edges[key]; exists {
		return edge
	}
	vector, ok := vertices[key.b].Sub(vertices[key.a]).Normalize()
	if !ok {
		// A side shorter than r3's direction guard takes its direction from the exact difference of its
		// ends, so the line still passes through both. Only equal ends take the face's in-plane direction.
		side := proof.DvSub(proof.DyVec(vertices[key.b]), proof.DyVec(vertices[key.a]))
		if vector, ok = exactTriangleNormal(side); !ok {
			vector = x
		}
	}
	direction := b.Add(ap214.Direction("", real3(vector)))
	unitVector := b.Add(ap214.Vector("", direction, 1))
	line := b.Add(ap214.Line("", points[key.a], unitVector))
	edge := b.Add(ap214.EdgeCurve("", topologicalVertices[key.a], topologicalVertices[key.b], line, true))
	edges[key] = edge
	return edge
}

// checkMesh is a reject-only guard for the STEP shell's narrower topology:
// exactly two opposite uses of each edge. It returns the connected facet
// component of each triangle, numbered from zero in the order of their first
// triangles, and how many there are.
func checkMesh(ctx context.Context, vertices []r3.Vec, triangles [][3]int) ([]int, int, error) {
	if len(triangles) == 0 {
		return nil, 0, fmt.Errorf("export: STEP: %w: mesh has no facets", decad.ErrUnsupported)
	}
	parents := make([]int, len(triangles))
	for i := range parents {
		parents[i] = i
	}
	// Store the first facet as a signed, one-based index. A present zero
	// marks an edge already matched by an opposite use.
	uses := edgetable.New(len(triangles) * 3 / 2)
	openEdges := 0
	for i, tri := range triangles {
		if err := ctx.Err(); err != nil {
			return nil, 0, err
		}
		for _, index := range tri {
			if index < 0 || index >= len(vertices) {
				return nil, 0, fmt.Errorf("export: STEP: %w: facet %d has an invalid vertex index", decad.ErrUnsupported, i)
			}
		}
		for j := range 3 {
			u, v := tri[j], tri[(j+1)%3]
			if u == v {
				return nil, 0, fmt.Errorf("export: STEP: %w: facet %d has a repeated vertex", decad.ErrUnsupported, i)
			}
			key := orderedEdge(u, v)
			use, exists := uses.Get(key.a, key.b)
			forward := u == key.a
			if !exists {
				use = i + 1
				if !forward {
					use = -use
				}
				uses.Set(key.a, key.b, use)
				openEdges++
				continue
			}
			if use == 0 || (use > 0) == forward {
				return nil, 0, fmt.Errorf("export: STEP: %w: inconsistent mesh edge", decad.ErrUnsupported)
			}
			if use < 0 {
				use = -use
			}
			parents[meshRoot(parents, i)] = meshRoot(parents, use-1)
			uses.Set(key.a, key.b, 0)
			openEdges--
		}
	}
	if openEdges != 0 {
		return nil, 0, fmt.Errorf("export: STEP: %w: open mesh edge", decad.ErrUnsupported)
	}
	components := make([]int, len(triangles))
	ids := map[int]int{}
	for i := range triangles {
		root := meshRoot(parents, i)
		id, ok := ids[root]
		if !ok {
			id = len(ids)
			ids[root] = id
		}
		components[i] = id
	}
	return components, len(ids), nil
}

func meshRoot(parents []int, i int) int {
	for parents[i] != i {
		i = parents[i]
	}
	return i
}

func edgeLength(vertices []r3.Vec, t [3]int, j int) float64 {
	return vertices[t[(j+1)%3]].Sub(vertices[t[j]]).Len()
}

func longestEdge(t [3]int, vertices []r3.Vec) r3.Vec {
	best := r3.Vec{}
	for j := range 3 {
		if e := vertices[t[(j+1)%3]].Sub(vertices[t[j]]); e.Len() > best.Len() {
			best = e
		}
	}
	return best
}

func anyPerpendicular(z r3.Vec) (r3.Vec, bool) {
	ref := r3.Vec{X: 1}
	if math.Abs(z.X) > 0.9 {
		ref = r3.Vec{Y: 1}
	}
	return ref.Cross(z).Normalize()
}
