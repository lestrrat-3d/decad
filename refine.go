package decad

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/revolveshell"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// refineWorkLimit is Refine's fixed exact-work ceiling, in occupancy.Budget
// units. No caller sets it.
const refineWorkLimit = 1 << 28

// Refine returns the command that builds a new body holding source's held mesh with a surface bound
// no larger than maxBound, and retires source
// (agent-docs/body-refine-design.md §7). It moves no vertex: the result has
// source's vertices, triangles, topology, Volume, Area and every vertex and
// edge reading, and fresh face identities. What changes is the bound a
// public Tessellate publishes: every point of the held mesh lies within it of
// the true boundary, and every point of the true boundary within it of the
// held mesh, so Tessellate succeeds at any tolerance at or above
// Mesh.Bound().
//
// source MUST be a live solid made by mesh Unions whose every operand traces
// back to a solid of one whole circle (an extruded cylinder, a Revolve clear of
// its axis, a Sweep along lines and arcs, or a Coil, placed or not), each Union taken
// on its own two operands, optionally followed by Cuts whose tools are
// extruded cylinders. A straight prism with a hole, which is what a Cut that
// drills a prism clean through returns when it needs no mesh, is taken too, as
// is any prism or stacked prism a Union, Cut or Intersect returned: such a body
// holds no mesh, so the result is the same body, once it tessellates
// within maxBound. Any other body, or a mesh
// whose bound cannot be proven within maxBound inside the fixed work ceiling,
// is ErrUnsupported and changes nothing. A Union result that was placed after
// its last Union is outside the class: placement drops the record Refine
// reads. Placing the refined result instead keeps its bound, grown by the
// rounding the placement charges. A later Boolean on the result reads
// the bounds source published, so refining never loosens what a chain admits.
//
// A straight-bevel sector join (a Union of a revolve blank and copies of one
// point-Loft tooth, still carrying its join record) is the exception to
// "moves no vertex": its cone caps stop refining at a 0.1 mm bound, so Refine
// rebuilds it with finer caps until its bound is at most maxBound. The result
// has new vertices and readings and keeps the bound for later Unions and Cuts.
//
// An exact bore across a bore keeps its faces and can chord them anew when the
// original mesh is too coarse for maxBound.
//
// maxBound is a length: wrong kind is ErrUnitKind, non-finite ErrNotFinite,
// negative ErrNegativeMagnitude and zero ErrDegenerate. A nil context or body
// is ErrDegenerate, returned by Do. A canceled context stops the certificate before the
// document changes.
func Refine(source *Body, maxBound units.Value) *RefineCommand {
	return &RefineCommand{source: source, maxBound: maxBound}
}

// RefineCommand refines a mesh body's bound. Build it with [Refine].
type RefineCommand struct {
	state    opcommand.State
	source   *Body
	maxBound units.Value
}

// Do runs the refinement once. A second Do returns [ErrConsumed].
//
//go:noinline
func (c *RefineCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationRefine, c.run)
}

func (c *RefineCommand) run(ctx context.Context) (*Body, error) {
	return refine(ctx, c.source, c.maxBound)
}

func refine(ctx context.Context, source *Body, maxBound units.Value) (*Body, error) {
	if source == nil || source.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	d := documentHandle(source.n.Doc)
	if err := d.requireLive(source); err != nil {
		return nil, err
	}
	target, err := sectionrecord.MagnitudeIn(maxBound, units.Length, units.Millimeter, "the refinement bound")
	if err != nil {
		return nil, err
	}
	if target == 0 {
		return nil, fmt.Errorf(`%w: a zero bound admits no held mesh`, ErrDegenerate)
	}
	if source.Kind() != BodySolid {
		return nil, fmt.Errorf(`%w: Refine needs a solid body`, ErrNotSolid)
	}
	if holes, ok := ownNode(source).ReadPayload().(boredshaft.Holes); ok {
		return refineCrossedHole(ctx, d, source, holes, maxBound, target)
	}
	if err := readOperands(ctx, &source); err != nil {
		return nil, err
	}
	source, err = source.turnedMesh(ctx) // the fresh record would have no mesh to stand under a pose
	if err != nil {
		return nil, err
	}
	payload := bodyNode(source).ReadPayload()
	if refinesByRecord(ctx, d, source, payload) {
		return refineRecord(ctx, d, source, payload, maxBound)
	}
	fp, ok := payload.(facetedPayload)
	if !ok {
		return nil, fmt.Errorf(`%w: Refine takes a mesh Union result`, ErrUnsupported)
	}
	if fp.RevolveLoftJoin != nil {
		return refineSectorJoin(ctx, d, source, fp, target)
	}
	// The crossing bound a facet keeps has to take in the surface patches along it, which the body reads on first use.
	// The result keeps the source's own vertex bounds and inherits its checks.
	settled, whole, err := facetedrecord.SettledWhole(ctx, bodyNode(source))
	if err != nil {
		return nil, err
	}
	sigma, err := settled.RefinedSurfaceBounds(ctx, target, refineWorkLimit, whole)
	if err != nil {
		return nil, err
	}
	fp.SurfaceBound = sigma
	fp.SurfaceMesh = occupancy.Bind(fp.Verts, fp.Tris)
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	node, err := facetedrecord.Build(ectx, envOf(documentNode(d), d.producerID(ectx)), fp)
	if err != nil {
		return nil, err
	}
	// The result is the same solid under the same mesh, so the source's own volume, centroid, area and box hold for it.
	if err := heldmass.Tighter(node, heldmass.Of(bodyNode(source))); err != nil {
		return nil, err
	}
	if err := heldmass.TighterArea(node, bodyNode(source).Area); err != nil {
		return nil, err
	}
	if box := bodyNode(source).Bounds; box.Bound.Base() < node.Bounds.Bound.Base() {
		node.Bounds = box
	}
	return commitModifyResult(ctx, OperationRefine, source, bodyHandle(node))
}

// refinesByRecord reports whether source is a straight prism with a hole, or
// the prism or stacked prism of a Union, Cut or Intersect. Root reads the
// document's operation record.
func refinesByRecord(ctx context.Context, d *Document, source *Body, payload topo.Payload) bool {
	switch p := payload.(type) {
	case prismPayload:
		if len(p.Profile.Holes) != 0 {
			return true
		}
	case stackedPrismPayload:
	default:
		return false
	}
	_, _, ok := historySourceIn(ctx, d).BooleanProducer(bodyNode(source))
	return ok
}

// refineRecord refines a body refinesByRecord takes. It holds no
// mesh to certify: every Tessellate chords its record afresh, so a mesh at
// maxBound is the whole proof, and the result is the same record under fresh
// face identities. The root adapter owns the document environment, the
// tessellation entry and the history commit.
func refineRecord(ctx context.Context, d *Document, source *Body, payload topo.Payload, maxBound units.Value) (*Body, error) {
	if _, err := tessellateContext(ctx, source.operand(), maxBound, VerifyNone); err != nil {
		return nil, err
	}
	node, err := payload.Placed(ctx, envOf(documentNode(d), d.producerID(ctx)), payload.Transform())
	if err != nil {
		return nil, err
	}
	return commitModifyResult(ctx, OperationRefine, source, bodyHandle(node))
}

// refineSectorJoin rebuilds a straight-bevel sector join (Union of a revolve
// blank and copies of one point-Loft tooth) with its cone caps subdivided
// until the join's boundary bound is at most target. Unlike every other
// Refine it builds a new mesh from the join's retained sources, so the result
// has new vertices, triangles and Volume. The root adapter owns the document
// environment and the history commit that the internal rebuild needs.
func refineSectorJoin(ctx context.Context, d *Document, source *Body,
	fp facetedPayload, target float64) (*Body, error) {
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	node, err := revolveshell.RebuildSectorsJoin(ectx,
		envOf(documentNode(d), d.producerID(ectx)), fp.RevolveLoftJoin, target)
	if err != nil {
		return nil, err
	}
	return commitModifyResult(ctx, OperationRefine, source, bodyHandle(node))
}

// refineCrossedHole copies the exact faces and keeps the original mesh when it meets maxBound.
// A mesh floor above maxBound permits a new chording, checked on the copy before it is committed.
func refineCrossedHole(ctx context.Context, d *Document, source *Body, holes boredshaft.Holes,
	maxBound units.Value, target float64) (*Body, error) {
	// A late surface bound (agent-docs/faceted-vertex-bounds-design.md §3.2.6) stands in for no chording.
	_, heldErr := ownMesh(ctx, source, maxBound, VerifyAll)
	_, tooCoarse := errors.AsType[*MeshBoundError](heldErr)
	if heldErr != nil && !tooCoarse {
		return nil, heldErr
	}
	ref := d.producerAt(ctx)
	place := func(ctx context.Context, shape *Body) (*Body, error) {
		node := ownNode(shape)
		if faceted, ok := node.ReadPayload().(facetedPayload); ok {
			return bodyResult(faceted.CopyUnchanged(ctx, envOf(documentNode(d), ref), node))
		}
		copied, err := placeBodyPayload(ctx, shape, d, ref, node.ReadPayload().Transform(), false)
		if err == nil {
			carryCorners(copied, shape, r3.Identity())
		}
		return copied, err
	}
	out, ok, err := movedBores(ctx, d, source, r3.Identity(), place)
	if err != nil {
		return nil, err
	}
	if !ok {
		return nil, fmt.Errorf(`%w: Refine of a bore across a bore needs a document that can put the mesh off`, ErrUnsupported)
	}
	if tooCoarse {
		out.cut.build = func(ctx context.Context) (*Body, error) {
			env := envOf(documentNode(d), ref)
			chord := target / 2 // leave room for the charges where two walls meet
			mesh, err := holeMeshAt(ctx, env, holes, chord, chord)
			if err != nil {
				return nil, err
			}
			shape, err := crossMeshBody(ctx, env, out, mesh)
			out.cut.direct.Store(err == nil)
			return shape, err
		}
		if _, err := out.Tessellate(ctx, maxBound); err != nil {
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, ctxErr
			}
			return nil, heldErr
		}
	}
	return commitModifyResult(ctx, OperationRefine, source, out)
}
