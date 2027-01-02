package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"
	"sync"
	"sync/atomic"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/tessellation"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvecontactmemo"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/tessaudit"
	"github.com/lestrrat-3d/decad/internal/tessdispatch"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
	"github.com/lestrrat-go/option/v3"
)

// This file owns the public mesh, tessellation dispatch, and prism mesh handle
// adapter (core §11, agent-docs/evaluator-design.md §9).
// A boolean-faceted body restates its held mesh here; the exact-predicate
// mesh boolean that produces it lives in boolean.go.

// sourceTessellationTrace bounds nested source replays and rejects cycles.
type sourceTessellationTrace struct {
	body     *topo.Body
	previous *sourceTessellationTrace
	depth    int
}

type sourceTessellationTraceKey struct{}

const maxSourceTessellationDepth = 64

// Mesh is a triangle mesh: an OUTPUT of [Body.Tessellate], never the body
// representation (core §3 invariant #1 — the public vocabulary stays
// Body → Face → Edge → Vertex). Vertices lie on the evaluator's held boundary;
// curve chording and inherited payload displacement are bounded by Bound. A Mesh
// is immutable: the accessors return copies of its slices.
type Mesh struct {
	_ noCopy
	// n is the node data internal packages read and build (internal/topo).
	n         topo.Mesh
	queryOnce sync.Once
	queryData *pointquery.PreparedMesh
	// scale is the largest absolute vertex coordinate, kept by vertexScale.
	scaleOnce sync.Once
	scale     float64
}

// Vertices returns the mesh vertex positions in millimetres (core §5.2).
// Every vertex lies on the held boundary. Its deviation from the denoted body,
// including inherited payload displacement, is covered by Bound.
func (m *Mesh) Vertices() []r3.Vec { return append([]r3.Vec(nil), m.n.Vertices...) }

// Triangles returns the facets as index triples into Vertices, wound
// counter-clockwise seen from outside the body. On a [BodySheet] there is no
// "outside": the winding is counter-clockwise seen from the shell's own
// positive side (agent-docs/surface-design.md §2.3) — the same side [Face.NormalAt]
// answers on for a wall the solid the sheet came from would have carried. The
// indices describe the mesh's own connectivity; they are not selectors
// (core §3 invariant #3).
//
// "Outside the body" presupposes an EMBEDDED surface, which is what the
// facet-contact audit proves, so the word holds as a geometric statement only
// when [Mesh.BoundaryVerified] is true. On a mesh built below [VerifyBoundary]
// the winding is still consistent across every shared edge and still outward
// under the construction's own convention — the signed-volume orientation
// audit runs at every level — but a self-intersecting closed mesh can carry a
// positive signed volume while having points where "outside" names nothing.
// For a renderer culling back faces or lighting them the two readings agree;
// for a caller who needs the guarantee, ask for it.
func (m *Mesh) Triangles() [][3]int { return append([][3]int(nil), m.n.Triangles...) }

// SourceFaces returns, parallel to Triangles, the analytic face each facet
// approximates — the provenance the mesh boolean groups its output by
// (agent-docs/evaluator-design.md §9). The elements are the body's live faces.
func (m *Mesh) SourceFaces() []*Face { return faceHandles(m.n.Source) }

// Bound returns the proven deviation bound: no point of the body's boundary
// lies farther than this from the mesh, and vice versa. It is the largest
// complete displacement the tessellation used, including curve chording and
// inherited payload coordinate bounds. Its chording component is at most the
// requested tolerance — it is a PROVEN upper bound on the chord-to-arc
// deviation rather than that deviation itself, so it can read above the
// deviation a chord actually takes by the factor [Body.Tessellate] states;
// inherited payload displacement is added on top, so
// Bound can exceed that tolerance. It is zero only when every held boundary
// coordinate is exact. A scalar quantity is a units.Value (core §5.1): Kind
// Length, millimetres.
//
// Where a corner of a mesh Boolean has no proven position
// (agent-docs/faceted-vertex-bounds-design.md §3.2.2), Bound is larger than the
// whole body. Where a corner may only have slid along an edge
// (agent-docs/faceted-vertex-bounds-design.md §3.2.3), a tolerance below its
// position bound gets the smaller distance between the two surfaces.
func (m *Mesh) Bound() units.Value {
	bound, _ := m.n.SurfaceBound(context.Background())
	return units.Millimeters(bound)
}

// Tessellate approximates the body's boundary as a triangle mesh whose
// chording deviates from the held analytic faces by no more than tol. Inherited
// payload displacement is added to the returned Bound. It is an OUTPUT, not
// the representation (core §11). tol is a magnitude: Kind Length
// ([ErrUnitKind] otherwise), finite ([ErrNotFinite]), non-negative
// ([ErrNegativeMagnitude]); a zero tolerance asks for a chord that is the
// curve and is [ErrDegenerate].
//
// A [Fillet] that rounds only part of an edge loop, and a rounded [Shell],
// may deviate by up to about 1.5 times tol on the rounded faces, and a seam
// between two curved rounded faces may add a little more. [Mesh.Bound] always
// covers the deviation the mesh really has, so compare it with tol where the
// limit matters.
//
// Planar faces triangulate exactly. Circular and free-form boundaries are
// chorded at parameter samples chosen once per boundary curve and shared by
// every face that meets it — a cap and the cylinder wall use the same chording
// of their shared edge — so the mesh is watertight and consistently oriented by
// construction, and Bound carries the complete displacement actually taken. A
// free-form (Tier A NURBS) boundary is chorded by exact dyadic bisection of its
// own Bézier chain, measured against agent-docs/spline-design.md §6.2.1's sagitta,
// and refuses rather than coarsen when its exact arithmetic passes the fixed
// free-form work budget or when the chain would carry more chords than one
// curve may.
//
// Two things follow from the chording sagitta being PROVEN rather than tight
// (agent-docs/tessellation-design.md §3 derives it; tessellation.ChordSagitta implements it).
// First, the chording component of [Mesh.Bound] sits above the deviation the
// chords take by the factor (x/sin x)² at x = a chord's own quarter angle —
// at most π²/9, about 9.66% high, at the coarsest chording a closed walk
// reaches (three chords over a full circle), and 0.83% at ten. Second, the
// chord count is chosen against that same proven figure, so the finest tol
// this mesh admits is set by it and not by the tighter true sagitta: a tol
// within about 3.06e-9 relative of the finest chording the per-curve cap
// allows leaves no admissible count and is [ErrUnsupported]. Both point the
// same way — a finer mesh, or a refusal, never a coarser mesh under a claim
// this package cannot prove.
//
// Prism, revolve, cup, loft, cap-loop chamfer and boolean-built bodies
// tessellate. A one-span [Sweep] reuses its prism or Revolve mesh.
// A composite Sweep with line and circular profile walks chooses shared
// profile stations across its spans and maps each facet to the body's live
// face. A solid composite mesh carries an occupied-volume proof; a sheet
// mesh does not. Composite free-form profile walks and meridian poles are
// [ErrUnsupported] (agent-docs/sweep-design.md Table D row D2).
// A revolved body meshes its meridian section and one GLOBAL angular sequence,
// so every generator face shares its whole latitude edge and a full turn
// closes with no seam; its two coordinate stages — the construction that computes each sample
// and the placement that moves it — are reserved from tol before any chord is
// chosen, and a tol they exhaust is [ErrUnsupported]. What tol then buys is
// split between the meridian and the angles, so a CIRCULAR generator (a sphere
// or a torus wall) is chorded along its meridian as well as around the axis. A
// section a bounded number of refinements cannot prove simple, correctly
// nested and free of non-adjacent facet contact is [ErrUnsupported] rather
// than a mesh, and so is a positive-radius ring that collapses onto itself: a
// revolve mesh is refined or refused, never snapped, welded or coarsened. It
// also proves the volume it and the body it stands for differ by, so [Union],
// [Cut] and [Intersect] take a revolved body as an operand.
//
// A cap-loop chamfer result meshes its trimmed side walls, its chamfer band and
// its two cap faces from ONE chord count per wall walk, shared by the side
// wall's own rings, the band patch ruled off them and the cap contour the band
// ends on, so no strip is sampled at two densities and the mesh is watertight
// by construction. Where every band is a whole turn or joins only line-line
// miters and exactly tangent corners, it also proves the volume it and the
// body it stands for differ by, so [Union], [Cut] and [Intersect] take it as
// an operand; a band with a mitered circular wall or a reflex corner carries
// no such proof, and that mesh serves export while the booleans refuse it.
//
// A tapered extrude (a draft body, agent-docs/modify-design.md Part D) meshes as that same
// band with no straight slab: one ruled wall per section walk between the near
// cap's rim and the far section, a sharp miter at every line-line corner,
// convex or reflex, and both caps triangulated. Where every circular wall
// meets its neighbours exactly tangent, or meets a line or an arc tangent up
// to a turn whose sine is at most 2⁻³², a sliver the proof charges
// (agent-docs/modify-design.md Part D §9.1.1), it also proves the volume it and the
// body differ by, so [Union], [Cut] and [Intersect] take it as an operand.
//
// A lofted body RESTATES the flat triangle set its construction already built
// and audited: nothing is chorded here, so tol binds nothing on that path and
// the returned Bound is the payload's own facet departure, which can sit either
// side of tol. A boolean-built body also only RESTATES its held mesh, so tol
// must be at least the body's own Bound: a
// finer tol is [ErrUnsupported], because the analytic identity is gone and no
// finer mesh can be proven. Where a corner of that body has no proven position
// (agent-docs/faceted-vertex-bounds-design.md §3.2.2), Tessellate returns the
// held mesh at any tol, with no proof and a Bound past the whole body. A prism the analytic prism boolean assembled holds
// its section within a proven displacement of the section it denotes
// (agent-docs/prism-boolean-design.md §7); that displacement is reserved from tol
// before any chord is chosen, so a tol it exhausts is [ErrUnsupported] too.
// A body this evaluator did not build at all is also [ErrUnsupported].
//
// A pipe with bores through its walls, as a [Cut] of a round bar leaves it, is
// meshed at tol itself where tol is at least four times the chord tolerance the
// cut's Booleans ask for, so the mesh is coarser and [Mesh.Bound] larger than
// theirs, and still within tol. Finer tolerances read the Booleans' mesh
// (agent-docs/bored-shaft-design.md §8).
//
// A [BodySheet] built by a surface-result prism or revolve
// (`SurfaceResult`) meshes its walls exactly as the solid the same
// record would have built. A prism sheet, and a partial-sweep revolve
// sheet, omit both caps: no cap triangulation runs and no cap face appears
// in SourceFaces. A full-turn revolve mints no cap in either kind, so its
// sheet mesh is bit-identical to the solid's and carries no free edge at
// all. The mandatory audit runs agent-docs/tessellation-design.md §1.2's
// manifold-with-boundary check in place of the closed-mesh audit a solid
// takes, over the same directed-edge structure — with no free edge, the two
// audits agree with no arm of their own. The signed-volume orientation
// check runs only when the mesh is closed — a solid, or a full-turn sheet —
// and never on an open partial-sweep sheet, where that sum is
// anchor-dependent and decides nothing. A sheet's areaSlack drops the cap
// terms it no longer carries, and it publishes no occupied-volume proof at
// all — [Union], [Cut] and [Intersect] refuse a sheet operand outright
// (agent-docs/surface-design.md Table X), so the absence costs nothing a caller
// reaches through this method. Export still succeeds: export.STL and
// export.OBJ write a sheet's mesh exactly as they write a solid's.
//
// [WithVerification] chooses how much of the mesh's proof this call runs. The
// default is [VerifyAll]: every audit and proof the body's payload supports,
// which is the only mesh [Union], [Cut] and [Intersect] accept. A lower level
// returns the SAME mesh — same vertices, same indices, same order, same proven
// Bound — and simply declines to prove some of it, which both costs less and
// reaches tolerances the facet-pair audit's own work ceiling refuses. The
// mesh says which proofs it ended up with through [Mesh.BoundaryVerified] and
// [Mesh.VolumeVerified].
//
// It returns ctx.Err() unchanged when ctx is canceled before or during
// tessellation. A nil ctx is [ErrDegenerate] (core §12): the context is polled
// rather than merely stored, so a nil one is a caller mistake this call cannot
// carry out.
func (b *Body) Tessellate(ctx context.Context, tol units.Value, opts ...TessellateOption) (*Mesh, error) {
	if ctx == nil {
		return nil, fmt.Errorf(`%w: a nil context cannot control a tessellation`, ErrDegenerate)
	}
	folded := make([]option.Interface, len(opts))
	for i, o := range opts {
		folded[i] = o
	}
	verify, err := foldVerification(folded, VerifyAll)
	if err != nil {
		return nil, err
	}
	ctx = topo.WithDirectRead(ctx)
	if o, ok, err := b.meshShape(ctx); err != nil {
		return nil, err
	} else if ok {
		mesh, err := o.Tessellate(ctx, tol, opts...)
		if err != nil {
			return nil, err
		}
		return b.onOwnFaces(o, mesh)
	}
	if b != nil && b.cut != nil {
		if mesh, ok, err := b.coarseMesh(ctx, tol, verify); err != nil || ok {
			return mesh, err
		}
	}
	mesh, err := ownMesh(ctx, b, tol, verify)
	// A record's own mesher refuses a chord so coarse that two of its walls could meet. Where the body keeps the mesh its
	// Boolean gave, which answers any chord, a finer chord of the record answers that request too
	// (agent-docs/prism-boolean-design.md §3.1).
	if tessellation.IsClearanceRefusal(err) && b.spare != nil {
		mesh, err = finerMesh(ctx, b, tol, verify, err)
	}
	refusal, ok := errors.AsType[*MeshBoundError](err)
	if !ok {
		if err != nil {
			return nil, err
		}
		return b.loftSurfaceBound(ctx, mesh)
	}
	bound, err := b.lateBound(ctx, refusal, nil)
	if err != nil {
		return nil, err
	}
	if want := refusal.Requested().Base(); want < bound {
		return nil, decaderr.NewMeshBoundError(want, bound)
	}
	// The bound is of the whole boundary, so the mesh keeps the figures its vertices and faces have at their own bound.
	whole := ownNode(b).ReadPayload().(facetedPayload).MeshBound //nolint:forcetypeassert // lateBound read it
	held, err := ownMesh(ctx, b, units.Millimeters(whole), verify)
	if err != nil {
		return nil, err
	}
	out := bornMesh(&Mesh{n: held.n})
	out.n.Bound = bound
	return out, nil
}

// finerMesh meshes b past a clearance refusal of tol, at a tenth of tol clamped to the diagonal of b's box and then at
// tenths of that, coarsest first: a chord larger than the body chords it no more coarsely, and the gate shrinks with the
// chord. A mesh at a finer chord is within the requested one. Where a refusal holds at every chord it returns refused,
// the refusal of tol itself. It is in root because it reads b's box.
func finerMesh(ctx context.Context, b *Body, tol units.Value, verify Verification, refused error) (*Mesh, error) {
	box, err := b.heldBounds()
	if err != nil {
		return nil, refused
	}
	asked, err := tol.In(units.Millimeter)
	if err != nil {
		return nil, refused
	}
	err = refused
	for chord := min(asked/10, box.Max.Sub(box.Min).Len()); chord > 0; chord /= 10 {
		if e, ok := errors.AsType[*tessellation.ExpectedError](err); ok && e.AnyChord {
			break
		}
		var mesh *Mesh
		mesh, err = ownMesh(ctx, b, units.Millimeters(chord), verify)
		if !tessellation.IsClearanceRefusal(err) {
			return mesh, err
		}
	}
	return nil, refused
}

// loftSurfaceBound states the surface bound of a Boolean on a loft where it is under the bound of mesh, b's own
// mesh: the smaller of the payload's BoundaryBound and lateBound's reading. A loft's flat wall cells give a Boolean
// vertex bounds, and a BoundaryBound, small enough to fit a tolerance that would otherwise be refused and answered
// from the late reading, so both are read here or the stated figure would widen there. The mesh keeps the figures its
// vertices and faces have at their own bound. It is in root because it reads b's own node. Its only error is that of
// ctx.
func (b *Body) loftSurfaceBound(ctx context.Context, mesh *Mesh) (*Mesh, error) {
	fp, ok := ownNode(b).ReadPayload().(facetedPayload)
	if !ok || !fp.LoftProof || b.n.Wide != nil || !slices.Equal(mesh.n.Triangles, fp.Tris) || !slices.Equal(mesh.n.Vertices, fp.Verts) {
		return mesh, nil
	}
	late, err := b.lateBound(ctx, decaderr.NewMeshBoundError(0, fp.BoundaryBound()), mesh)
	if err != nil {
		return nil, err
	}
	bound := min(fp.BoundaryBound(), late)
	if !(bound < mesh.n.Bound) {
		return mesh, nil
	}
	// The mesh may be the body's cached one, which internal readers share.
	out := bornMesh(&Mesh{n: mesh.n})
	out.n.Bound = bound
	return out, nil
}

// lateBound is the smallest tolerance the mesh of b at the floor of refusal can state: its late surface bound where that is
// less than the floor, and where held, unless nil, is that mesh (agent-docs/faceted-vertex-bounds-design.md §3.2.6). Nothing
// it reads is kept in a cached mesh, so no other reader's answer depends on whether it ran. A body Refine still takes keeps its floor: a caller that refines on a
// refusal needs the bounds Refine gives the next Boolean. It is in root because it reads b's own node.
func (b *Body) lateBound(ctx context.Context, refusal *MeshBoundError, held *Mesh) (float64, error) {
	floor := refusal.Floor().Base()
	fp, ok := ownNode(b).ReadPayload().(facetedPayload)
	if !ok || b.n.Wide != nil || fp.SurfaceBounds() != nil || fp.LateBoundaryOf() == nil ||
		fp.OccupancyRecord() != nil || fp.RevolveLoftJoin != nil || floor != fp.BoundaryBound() ||
		held != nil && (!slices.Equal(held.n.Triangles, fp.Tris) || !slices.Equal(held.n.Vertices, fp.Verts)) {
		return floor, nil
	}
	bound, err := fp.LateBoundaryOf().Bound(ctx)
	return min(floor, bound), err
}

// readerMesh is tessellateContext for a reader outside a modeling operation
// that rests on the mesh's proofs: they stay withheld while a check that they
// assume is unrun (topo.HeldChecksPending).
//
// Where only the cut of a body with two shapes has passed its checks, that shape answers. It is never built for this.
func readerMesh(ctx context.Context, b *Body, tol units.Value, verify Verification) (*Mesh, error) {
	// A point or face reader needs a proven mesh. A plain Verify reads a bore from a flat floor by its record, so the
	// checks of the mesh Boolean that this reader meshes run here.
	if b != nil && b.cut != nil && b.floored() {
		o, err := b.operandIn(ctx)
		if err != nil {
			return nil, err
		}
		if err := topo.SettleHeldChecks(topo.WithVerifying(ctx), ownNode(o)); err != nil {
			return nil, err
		}
	}
	if o := b.proven(ctx); o != b && !b.cut.exact {
		return b.cutMesh(ctx, o, tol, verify)
	}
	return ownMesh(ctx, b, recordedChord(b, tol), verify)
}

// recordedChord raises a tolerance finer than the chord an exact record holds its meshes at (brepPayload.MeshChord) to
// that chord, so a reader answers from the mesh the body holds. Every other tolerance stays, a refused one too.
func recordedChord(b *Body, tol units.Value) units.Value {
	if b == nil {
		return tol
	}
	bp, ok := ownNode(b).ReadPayload().(brepPayload)
	if !ok || bp.MeshChord == 0 {
		return tol
	}
	chord, err := sectionrecord.MagnitudeIn(tol, units.Length, units.Millimeter, "the chord tolerance")
	if err != nil || chord == 0 || chord >= bp.MeshChord {
		return tol
	}
	return units.Millimeters(bp.MeshChord)
}

// ownMesh is the mesh of the surface b itself holds. Verify changes nothing in it but its proofs. Where Verify found a
// body's own mesh failing beside a cut, the mesh stays as it was before that call, with its proofs withheld. The call refuses only
// where the cut has failed as well, with that check's own error.
func ownMesh(ctx context.Context, b *Body, tol units.Value, verify Verification) (*Mesh, error) {
	if b != nil && b.cut != nil && (b.cut.exact || ctx != nil && b.meshRead()) {
		return b.exactMesh(ctx, tol, verify)
	}
	if ctx != nil && verify >= VerifyBoundary && b != nil && ownNode(b).MeshCheckPostponed() {
		// The check below audits the whole mesh, so a tolerance the mesh refuses is refused first.
		if _, err := tessellateContext(ctx, b, tol, VerifyNone); err != nil {
			return nil, err
		}
	}
	// Read before the build, so a verification that ends meanwhile only leaves
	// the proofs withheld.
	pending := ctx != nil && verify >= VerifyBoundary && b != nil && topo.HeldChecksPending(ctx, ownNode(b))
	mesh, err := tessellateContext(ctx, b, tol, verify)
	if tessellation.IsClearanceRefusal(err) {
		kept, ok, keptErr := b.keptMesh(ctx, tol, verify)
		if keptErr != nil {
			return nil, keptErr
		}
		if ok {
			return kept, nil
		}
	}
	if err != nil && b != nil && b.cut != nil && ctx.Err() == nil && verify >= VerifyBoundary {
		if _, refusal := topo.HeldChecksPassed(ctx, ownNode(b)); refusal != nil {
			if final := b.finalRefusal(ctx, refusal); final != nil {
				return nil, final
			}
			mesh, err = tessellateContext(ctx, b, tol, VerifyNone)
			pending = true
		}
	}
	// What the held mesh states rests on the missing corner proof. Refine's
	// surface bounds do not (agent-docs/body-refine-design.md §5); without them
	// the mesh states one bound past the whole body, whatever tol asks, so no
	// floor of the held mesh refuses tol.
	reach := 0.0
	if b != nil && b.n.Wide != nil {
		if floor, ok := errors.AsType[*MeshBoundError](err); ok {
			mesh, err = tessellateContext(ctx, b, floor.Floor(), verify)
		}
		reach = b.n.Wide.Reach
		if fp, ok := ownNode(b).ReadPayload().(facetedPayload); ok && err == nil {
			if sigma := fp.SurfaceBounds(); sigma != nil {
				reach = slices.Max(sigma)
				if want := tol.Base(); want < reach {
					return nil, decaderr.NewMeshBoundError(want, reach)
				}
			}
		}
	}
	if err != nil || !pending && b.n.Wide == nil {
		return mesh, err
	}
	// The mesh may be the body's cached one, which internal readers share.
	draft := bornMesh(&Mesh{n: mesh.n})
	if b.n.Wide != nil {
		draft.n.SetUniformBound(reach)
	}
	draft.withholdProofs()
	draft.n.BoundaryOK = false
	return draft, nil
}

// keptMesh is the mesh of the ordinary Boolean result kept beside b's record, for a record with a section too thin to
// chord, with its facets on b's own faces (cutMesh). ok is false where b keeps none, where that result has no mesh at
// tol either, or where the faces of the two do not match. An error is the context's own.
func (b *Body) keptMesh(ctx context.Context, tol units.Value, verify Verification) (*Mesh, bool, error) {
	s := b.spare
	if s == nil && b.cut != nil && b.cut.strict {
		s = b.cut
	}
	if s == nil {
		return nil, false, nil
	}
	o, err := b.shapeOf(ctx, s)
	if err != nil {
		return nil, false, err
	}
	if o == b {
		return nil, false, nil
	}
	mesh, err := b.cutMesh(ctx, o, tol, verify)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	return mesh, err == nil, nil
}

// tessellateContext is the read-only evaluator's cancellable tessellation
// entry. It builds an unowned Mesh from the body's current geometry.
//
// It is also the one writer of the mesh's boundaryOK reading and the one place
// a level below VerifyAll withholds agent-docs/tessellation-design.md §2's area and
// volume proofs. Both live here rather than in each payload path so the
// contract holds for every path by construction: a path that skipped some
// terms of a proof cannot publish the rest of it, and a path that runs no
// facet-contact audit cannot forget to say what it did prove.
func tessellateContext(ctx context.Context, b *Body, tol units.Value, verify Verification) (*Mesh, error) {
	var budget *proofbound.ReplayBudget
	if verify == VerifyAll {
		budget = proofbound.NewReplayTrialBudget()
	}
	return tessellateContextWithBudget(ctx, b, tol, verify, budget)
}

func tessellateContextWithBudget(ctx context.Context, b *Body, tol units.Value, verify Verification,
	blindBudget *proofbound.ReplayBudget) (*Mesh, error) {
	if b != nil && b.cut != nil && b.floored() { // the record meshes nothing: its mesh is the mesh Boolean it keeps
		return b.flooredMesh(ctx, tol, verify)
	}
	// core §12's rule for every operation that takes a context: a nil one
	// cannot be polled, and every cancellation check below would dereference
	// it, so it is refused at the entry before the body is examined.
	if ctx == nil {
		return nil, fmt.Errorf(`%w: a nil context cannot control a tessellation`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if b == nil || b.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	chord, err := sectionrecord.MagnitudeIn(tol, units.Length, units.Millimeter, "the chord tolerance")
	if err != nil {
		return nil, err
	}
	if chord == 0 {
		return nil, fmt.Errorf(`%w: a zero chord tolerance admits no chord`, ErrDegenerate)
	}
	body := ownNode(b)
	if body.ReadPayload() == nil {
		return nil, fmt.Errorf(`%w: this evaluator cannot tessellate a body it did not build`, ErrUnsupported)
	}
	if o, ok, err := b.meshShape(ctx); err != nil {
		return nil, err
	} else if ok {
		mesh, err := tessellateContextWithBudget(ctx, o, tol, verify, blindBudget)
		if err != nil {
			return nil, err
		}
		return b.onOwnFaces(o, mesh)
	}
	if verify == VerifyBoundary && b.blindProof != nil {
		return nil, ErrUnsupported
	}
	if verify >= VerifyBoundary {
		// Before the cache read: an operation that assumed the checks may have
		// filled the entry.
		if err := topo.SettleHeldChecks(ctx, body); err != nil {
			return nil, err
		}
	}
	key := math.Float64bits(chord)
	if cached := tessCacheOf(ctx, b).Load(); cached != nil && cached.ChordBits == key && cached.Verify == int(verify) &&
		(cached.Mesh.Refused == nil || !topo.AssumesChecks(ctx)) && mayTake(ctx, cached.Mesh) {
		if cached.Mesh.Refused != nil {
			if err := cached.Mesh.Refused(); err != nil {
				return nil, err
			}
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if err := topo.SettleMeshChecks(ctx, cached.Checks); err != nil {
			return nil, err
		}
		if cached.Blind || b.blindProof != nil {
			if cached.Blind && verify == VerifyAll {
				mesh, hit, err := replayBlindCachedMesh(ctx, b, chord, cached, blindBudget)
				if err != nil {
					return nil, err
				}
				if hit {
					return mesh, nil
				}
			}
		} else {
			if cached.Mesh.DirectOnly || cached.Mesh.Admit != nil {
				topo.MarkDirectAdmission(ctx)
			}
			return meshHandle(cached.Mesh), nil
		}
	}
	var node *topo.Mesh
	bounded := false
	ctx, meshChecks := topo.WithMeshChecks(ctx)
	ctx, directOnly := topo.WithDirectBuild(ctx)
	if verify == VerifyAll {
		node, bounded, err = groupBlindVerifyAllWithBudget(ctx, b, chord, blindBudget)
		if err == nil && !bounded && b.blindProof != nil {
			return nil, ErrUnsupported
		}
	}
	if err == nil && !bounded {
		if d, ok := b.n.Doc.Owner.(*Document); ok && d != nil && verify >= VerifyBoundary &&
			tessaudit.AuditsFacetContact(body.ReadPayload()) {
			ctx = revolvecontactmemo.WithDocument(ctx, b.n.Doc, contactMemoOf(ctx, d))
		}
		node, err = tessdispatch.Body(ctx, body, chord, tessdispatch.Verify(verify), tessdispatch.Options{
			Surface: func(s surfacegeom.Surface) any { return publicSurface(s) },
			Curve:   func(c surfacegeom.Curve) any { return publicCurve(c) },
			Alloc:   handleAlloc{},
			SourceMesh: func(ctx context.Context, source *topo.Body, sourceChord float64) (*topo.Mesh, error) {
				trace, _ := ctx.Value(sourceTessellationTraceKey{}).(*sourceTessellationTrace)
				depth := 1
				if trace != nil {
					depth = trace.depth + 1
				}
				if source == nil || source == body || depth > maxSourceTessellationDepth {
					return nil, fmt.Errorf(`%w: invalid or excessively nested source tessellation`, ErrUnsupported)
				}
				for p := trace; p != nil; p = p.previous {
					if p.body == source {
						return nil, fmt.Errorf(`%w: cyclic source tessellation`, ErrUnsupported)
					}
				}
				ctx = context.WithValue(ctx, sourceTessellationTraceKey{}, &sourceTessellationTrace{body: source, previous: trace, depth: depth})
				owner := shapeHandle(source)
				if owner == nil {
					return nil, fmt.Errorf(`%w: an unstitched face has no source body handle`, ErrUnsupported)
				}
				mesh, err := tessellateContext(ctx, owner, units.Millimeters(sourceChord), verify)
				if err != nil {
					return nil, err
				}
				return meshNode(mesh), nil
			},
		})
	}
	if err != nil && ctx.Err() == nil && b.cut != nil && b.severalPipes() {
		return b.pipesMesh(ctx, tol, verify, err)
	}
	if err != nil && ctx.Err() == nil && b.cut != nil && b.boxBall() {
		ordinary, readErr := b.operandIn(ctx)
		if readErr != nil {
			return nil, readErr
		}
		if ordinary != b {
			mesh, err := tessellateContextWithBudget(ctx, ordinary, tol, verify, blindBudget)
			if err != nil || !b.boxCarved() {
				return mesh, err
			}
			return b.onOwnFaces(ordinary, mesh)
		}
	}
	if err != nil {
		return nil, err
	}
	// A mesh that takes such an admission from a mesh it is built of states no count of its own to read.
	node.DirectOnly = node.DirectOnly || node.Admit == nil && directOnly()
	return finishTessellation(ctx, b, body, node, meshChecks(), key, verify, bounded, blindBudget)
}

// mayTake reports whether this reader may take a cached mesh (topo.Mesh.DirectOnly, topo.Mesh.Admit). A canceled
// count leaves the mesh to the build, which reports the context's error.
func mayTake(ctx context.Context, m *topo.Mesh) bool {
	if topo.DirectRead(ctx) {
		return true
	}
	if m.DirectOnly {
		return false
	}
	if m.Admit == nil {
		return true
	}
	ok, err := m.Admit(ctx)
	return ok && err == nil
}

// finishTessellation owns winding, root mesh handles and the body cache.
func finishTessellation(ctx context.Context, b *Body, body *topo.Body, node *topo.Mesh, checks []*topo.HeldCheck, key uint64, verify Verification, bounded bool, blindBudget *proofbound.ReplayBudget) (*Mesh, error) {
	// agent-docs/tessellation-design.md §4: every outer shell winds outward and
	// every void shell into its cavity, at every verification level.
	if !bounded {
		if err := topobuild.RequireShellWinding(ctx, node, body.ReadLumps()); err != nil {
			return nil, err
		}
	}
	if bounded {
		if err := blindBudget.ReserveRecords(ctx, 2); err != nil {
			return nil, err
		}
		if err := blindBudget.ReserveArray(ctx, 1, uint64(unsafe.Sizeof(topo.TessEntry{}))); err != nil {
			return nil, err
		}
		if err := blindBudget.ReserveArray(ctx, 1, uint64(unsafe.Sizeof(blindTessBinding{}))); err != nil {
			return nil, err
		}
		if err := blindBudget.SpendWork(ctx, 64); err != nil {
			return nil, err
		}
	}
	mesh := bornMesh(&Mesh{n: *node})
	if verify < VerifyAll {
		mesh.withholdProofs()
	}
	mesh.n.BoundaryOK = verify >= VerifyBoundary || !tessaudit.BodyAuditsFacetContact(body)
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if work := proofbound.CarriedWork(ctx); work != nil {
		if err := work.Err(); err != nil { // a spent attempt keeps nothing
			return nil, err
		}
	}
	if b.blindProof != nil && !bounded {
		return mesh, nil
	}
	entry := &topo.TessEntry{ChordBits: key, Verify: int(verify), Mesh: meshNode(mesh), Blind: bounded, Checks: checks}
	if bounded {
		blindCacheOf(ctx, b).Store(&blindTessBinding{body: b, operation: b.blindProof.cut, entry: entry, mesh: entry.Mesh})
	}
	tessCacheOf(ctx, b).Store(entry)
	return mesh, nil
}

// The mesh caches are read and written through the three functions below alone, so that a trial's requests use its
// private copies of them (booloperand.TrialCache).

func tessCacheOf(ctx context.Context, b *Body) *atomic.Pointer[topo.TessEntry] {
	return booloperand.TrialPointer(booloperand.MeshTrialOf(ctx), &b.n.Tess)
}

// keptMeshOf is what a placement of b can take from b's last mesh, or from the mesh of a body b is a placement of.
func keptMeshOf(ctx context.Context, b *Body) any {
	if cached := tessCacheOf(ctx, b).Load(); cached != nil && cached.Mesh.Kept != nil {
		return cached.Mesh.Kept
	}
	return b.n.KeptMesh
}

func blindCacheOf(ctx context.Context, b *Body) *atomic.Pointer[blindTessBinding] {
	return booloperand.TrialPointer(booloperand.MeshTrialOf(ctx), &b.blindProof.cache)
}

func contactMemoOf(ctx context.Context, d *Document) *revolvecontactmemo.Memo {
	return booloperand.TrialCache(booloperand.MeshTrialOf(ctx), &d.revolveContact, d.revolveContact.Fork)
}

// VerifyNone is the same tessellation at VerifyNone (verifiedmesh.DraftMesher).
func (verifyAllMesher) VerifyNone(ctx context.Context, b *topo.Body, tolMM float64) (*topo.Mesh, error) {
	m, err := tessellateContext(ctx, shapeHandle(b), units.Millimeters(tolMM), VerifyNone)
	if err != nil {
		return nil, err
	}
	return &m.n, nil
}

// verifyAllMesher gives the internal builders a body's mesh at VerifyAll
// (internal/verifiedmesh), tessellated as Body.Tessellate would.
type verifyAllMesher struct{}

func (verifyAllMesher) VerifyAll(ctx context.Context, b *topo.Body, tolMM float64) (*topo.Mesh, error) {
	m, err := tessellateContext(ctx, shapeHandle(b), units.Millimeters(tolMM), VerifyAll)
	if err != nil {
		return nil, err
	}
	return &m.n, nil
}
