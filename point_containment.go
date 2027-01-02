package decad

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/cavityrecord"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/boxball"
	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantprism"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// PointLocation is a certified point classification against a solid body.
// PointUndecided carries no inside or outside claim.
type PointLocation int

const (
	PointUndecided PointLocation = iota
	PointOutside
	PointInside
	PointOnBoundary
)

// String names the certified point classification.
func (l PointLocation) String() string {
	switch l {
	case PointOutside:
		return "Outside"
	case PointInside:
		return "Inside"
	case PointOnBoundary:
		return "OnBoundary"
	default:
		return "Undecided"
	}
}

// LocatePoint classifies a world-coordinate point in millimetres against b.
// A straight prism with an undisplaced section and exact denoted levels
// (agent-docs/point-containment-design.md §7), stacked prism, stack BRep or
// line-only A7 crossing blind Cut (§9), and a full solid Revolve (§10) are
// classified against their own records in exact arithmetic where their
// boundaries are exact rational data, and so is one with blended edges of its
// planar faces (§13). A Boolean result, also a moved one,
// combines its operands' exact answers through the operation history (§8). Every other
// body and point reads the verified mesh. tol is the positive tessellation
// chord tolerance. A body that holds a coarser mesh than tol asks for is read
// at the mesh it holds. Where a body's mesh is refused, a point that its record
// or its operands decide is still answered, and only a point that needs the
// mesh, such as one on the walls of two operands, returns that refusal.
// An approximate boundary can leave points near it undecided; a finer
// tolerance may decide them. A point that needs the mesh is PointUndecided
// while a check left to [Document.Verify] is unrun on b. Retired bodies remain
// readable. A sheet or unsound solid is ErrNotSolid.
func (b *Body) LocatePoint(ctx context.Context, p r3.Vec, tol units.Value) (PointLocation, error) {
	if ctx != nil && b != nil && b.cut != nil && (b.cut.exact || b.cut.ballRim) {
		// The operands answer a clear point. Only a point that they leave open is worth the mesh of these exact faces.
		// A ball pocket's record meshes the ball, so a tolerance it cannot mesh is left to the second shape too.
		at, decided, err := b.recordedPoint(ctx, p, tol)
		if err != nil && (!b.cut.ballRim || !errors.Is(err, ErrUnsupported)) || err == nil && decided {
			return at, err
		}
		o, err := b.operandIn(ctx)
		if err != nil {
			return PointUndecided, err
		}
		return o.locatePoint(ctx, p, tol)
	}
	if ctx != nil && b != nil && b.n.Doc != nil {
		mesh, err := b.chamferMesh(ctx)
		if err != nil {
			return PointUndecided, err
		}
		b = mesh
	}
	at, err := b.locatePoint(ctx, p, tol)
	if err == nil && at != PointUndecided {
		return at, err
	}
	if o := b.passedCut(ctx); o != nil { // the thread's own mesh leaves the point open
		if again, err := o.locatePoint(ctx, p, tol); err == nil || b.proven(ctx) == o {
			return again, err
		}
	}
	return at, err
}

// recordedPoint applies LocatePoint's gates and answers where no mesh is needed.
func (b *Body) recordedPoint(ctx context.Context, p r3.Vec, tol units.Value) (at PointLocation, decided bool, err error) {
	if ctx == nil || b == nil || b.n.Doc == nil {
		return PointUndecided, false, fmt.Errorf(`%w: point location requires a body and context`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return PointUndecided, false, err
	}
	if !proofbound.FiniteVec(p) {
		return PointUndecided, false, fmt.Errorf(`%w: the query point must be finite`, ErrNotFinite)
	}
	if !b.n.Solid || b.n.Kind != topo.BodySolid {
		return PointUndecided, false, ErrNotSolid
	}
	result, decided, err := locateExact(ctx, b, p, tol)
	if err != nil {
		return PointUndecided, false, err
	}
	if !b.n.Solid || b.n.Kind != topo.BodySolid {
		return PointUndecided, false, ErrNotSolid
	}
	return PointLocation(result), decided, nil
}

func (b *Body) locatePoint(ctx context.Context, p r3.Vec, tol units.Value) (PointLocation, error) {
	if at, decided, err := b.recordedPoint(ctx, p, tol); err != nil || decided {
		return at, err
	}
	mesh, err := heldReaderMesh(ctx, b, tol)
	if err != nil {
		return PointUndecided, err
	}
	if !mesh.n.BoundaryOK || !mesh.n.SymDiffOK {
		return PointUndecided, nil
	}
	surface, err := mesh.n.SurfaceBound(ctx)
	if err != nil {
		return PointUndecided, err
	}
	result, err := pointquery.LocatePreparedByPath(ctx, p, mesh.pointQueryData(), surface, mesh.n.VolSymDiff, placedAxes(ownNode(b)))
	return PointLocation(result), err
}

// keepingRim is blend, the chamfer or with round the fillet of size mm of what q selects on exact, noting on its result
// the exact solid that result denotes, where exact is a bored round shaft and the selection one of its end rims
// (internal/boredshaft.KeepRim). The note is made before the result is committed, so no reader sees the body without it.
func keepingRim(blend blendFunc, exact *Body, q *EdgeQuery, size float64, round bool) blendFunc {
	return func(ctx context.Context, b *Body, on blendPick, recipe bool) (blended, error) {
		res, err := blend(ctx, b, on, recipe)
		if err != nil || recipe || res.committed != nil || len(res.edges) != 1 || bodyHandle(res.Body).cut != nil {
			return res, err
		}
		// The record describes the edge the blend used, so the query must name that edge on exact too.
		if edges, serr := selectSeenEdges(q, exact); serr == nil && len(edges) == 1 &&
			edgesCoincide(edgeNode(edges[0]), edgeNode(res.edges[0])) {
			boredshaft.KeepRim(ownNode(exact), res.Body, edgeNode(edges[0]), size, round)
		}
		return res, nil
	}
}

// placedAxes are the world directions of the axes n's record was drawn along, before its placement turned it.
func placedAxes(n *topo.Body) [3]r3.Vec {
	axes := [3]r3.Vec{{X: 1}, {Y: 1}, {Z: 1}}
	payload := n.ReadPayload()
	if payload == nil {
		return axes
	}
	if xf := payload.Transform(); xf.IsValid() {
		for i, axis := range axes {
			axes[i] = xf.ApplyDir(axis)
		}
	}
	return axes
}

// heldReaderMesh is readerMesh for a point query. A body that holds a coarser
// mesh than tol asks for is read at the mesh it holds: the answer rests on
// that mesh's own bound, never on tol, so the bound a caller reads back states
// what was proven (agent-docs/point-containment-design.md §2). The second
// read covers a body whose surface bounds lie above its mesh floor.
func heldReaderMesh(ctx context.Context, b *Body, tol units.Value) (*Mesh, error) {
	mesh, err := readerMesh(ctx, b, tol, VerifyAll)
	for range 2 {
		floor, ok := errors.AsType[*MeshBoundError](err)
		if !ok {
			break
		}
		mesh, err = readerMesh(ctx, b, floor.Floor(), VerifyAll)
	}
	return mesh, err
}

func (m *Mesh) pointQueryData() *pointquery.PreparedMesh {
	m.queryOnce.Do(func() {
		m.queryData = pointquery.NewPreparedMesh(m.n.Vertices, m.n.Triangles)
	})
	return m.queryData
}

// locateExact runs LocatePoint's routes that answer without a mesh: the
// exact analytic records (agent-docs/point-containment-design.md §7, §9,
// §10) and the operation-history combination for a Boolean result (§8). decided is false when no route applies or the route leaves p open.
// They answer without a mesh, so it applies Tessellate's tolerance gates
// itself first. It stays in root because §8 reads the document's producer
// records through historyProducers, which only root holds.
func locateExact(ctx context.Context, b *Body, p r3.Vec, tol units.Value) (pointquery.Location, bool, error) {
	node := ownNode(b)
	payload := node.ReadPayload()
	switch admitted := payload.(type) {
	case prismPayload, stackedPrismPayload, brepPayload, capBlendPayload, revolvePayload, facetedPayload, revolveinset.Payload,
		revolveinset.Bored, revolveinset.Floored, pipejoin.Payload, apartrecord.Payload, sweeprecord.Payload, coilshell.Payload, slantprism.Payload,
		cupwall.Payload, cavityrecord.Payload, draftPayload, boolchain.BooleanRecord:
	case boxball.Payload:
		if !admitted.Carved() {
			return pointquery.Undecided, false, nil
		}
	case revolvebore.Payload:
		if !admitted.Candidate.Overrun {
			return pointquery.Undecided, false, nil
		}
	default:
		return pointquery.Undecided, false, nil
	}
	chord, err := sectionrecord.MagnitudeIn(tol, units.Length, units.Millimeter, "the chord tolerance")
	if err != nil {
		return pointquery.Undecided, false, err
	}
	if chord == 0 {
		return pointquery.Undecided, false, fmt.Errorf(`%w: a zero chord tolerance admits no chord`, ErrDegenerate)
	}
	switch record := payload.(type) {
	case boxball.Payload:
		if !record.Bite() {
			return pointquery.LocateBoolean(ctx, p, node, historyProducers{documentHandle(b.n.Doc)})
		}
		return [...]pointquery.Location{pointquery.Inside, pointquery.OnBoundary, pointquery.Outside}[record.Side(p)+1], true, nil
	case revolvePayload:
		if record.Full && !record.SurfaceResult && record.OutlineDelta() > 0 {
			if at, decided, err := pointquery.LocateBoolean(ctx, p, node, historyProducers{documentHandle(b.n.Doc)}); err != nil || decided {
				return at, decided, err
			}
			return pointquery.LocateRecord(ctx, p, node)
		}
		// A ring's Union leaves a point on one of its arcs' chords to its operands, which a mesh result read. So does half a
		// torus for a point on its surface (agent-docs/coplanar-contact-design.md §29.14).
		if record.ArcCapSides || record.HalfCut {
			if at, decided, err := pointquery.LocateRecord(ctx, p, node); err != nil || decided {
				return at, decided, err
			}
			return pointquery.LocateBoolean(ctx, p, node, historyProducers{documentHandle(b.n.Doc)})
		}
	case prismPayload:
		if record.SectionDelta > 0 && len(record.Profile.Holes) == 0 {
			if at, decided, err := pointquery.LocateCircularPrismPair(ctx, p, node, historyProducers{documentHandle(b.n.Doc)}); err != nil || decided {
				return at, decided, err
			}
		}
		// A prism's own record decides first; its recorded operands read only what that record leaves open.
		if at, decided, err := pointquery.LocateRecord(ctx, p, node); err != nil || decided {
			return at, decided, err
		}
		return pointquery.LocateBoolean(ctx, p, node, historyProducers{documentHandle(b.n.Doc)})
	case revolveinset.Floored: // as a mesh result is read, where the record leaves the point open
		if at, decided, err := pointquery.LocateRecord(ctx, p, node); err != nil || decided {
			return at, decided, err
		}
		return pointquery.LocateBoolean(ctx, p, node, historyProducers{documentHandle(b.n.Doc)})
	case facetedPayload, brepPayload, stackedPrismPayload, revolvebore.Payload, pipejoin.Payload, cavityrecord.Payload, draftPayload, boolchain.BooleanRecord:
		return pointquery.LocateBoolean(ctx, p, node, historyProducers{documentHandle(b.n.Doc)})
	}
	return pointquery.LocateRecord(ctx, p, node)
}

// requireVerified refuses a mesh whose boundary is unproven because b has a check only Document.Verify runs.
func requireVerified(ctx context.Context, b *Body, mesh *Mesh) error {
	if !mesh.n.BoundaryOK && topo.HeldChecksPending(ctx, ownNode(b)) {
		return fmt.Errorf(`%w: the body has not been verified; call Document.Verify first`, ErrUnsupported)
	}
	return nil
}

// recordSide is where b's exact record puts p, or Undecided. A distance query needs no mesh for a point the record puts
// in or on the solid, and no Verify, as LocatePoint needs none. A body with a check that has failed gets no answer here,
// so the query's mesh refuses it. open says that the record read p, with no error and no failed check, and left it
// undecided: a refused tolerance is not open, and is the mesh's to report.
func (b *Body) recordSide(ctx context.Context, p r3.Vec, tol units.Value) (side pointquery.Location, open bool) {
	at, decided, err := locateExact(ctx, b, p, tol)
	if err != nil {
		return pointquery.Undecided, false
	}
	if _, err := topo.HeldChecksPassed(ctx, ownNode(b)); err != nil {
		return pointquery.Undecided, false
	}
	if !decided {
		return pointquery.Undecided, true
	}
	return at, false
}

// recordClosest answers a distance query for p, which recordSide puts at side, without a mesh. ok is false where the query
// needs one. open is recordSide's.
func (b *Body) recordClosest(ctx context.Context, p r3.Vec, side pointquery.Location, open bool) (pointquery.Closest, bool, error) {
	switch side {
	case pointquery.Inside, pointquery.OnBoundary:
		return pointquery.Closest{Point: p, Distance: pointquery.ZeroDistance()}, true, nil
	case pointquery.Outside:
		history := historyProducers{documentHandle(b.n.Doc)}
		node := ownNode(b)
		if b.boxCarved() { // the record has no closest-point reader, and its cut's history does
			node = provenNode(ctx, b)
		}
		return pointquery.RecordClosest(ctx, p, node, history, topo.HeldChecksPending(ctx, node))
	case pointquery.Undecided: // a rounded rim blend leaves a point by it open and still bounds its distance
		if open {
			return pointquery.RoundedClosest(ctx, p, ownNode(b))
		}
	}
	return pointquery.Closest{}, false, nil
}

// meshSide is side where that is decided, and otherwise what LocatePoint reads off the mesh. Undecided stands where
// LocatePoint refuses.
func (b *Body) meshSide(ctx context.Context, p r3.Vec, tol units.Value, side pointquery.Location) pointquery.Location {
	if side != pointquery.Undecided {
		return side
	}
	at, err := b.LocatePoint(ctx, p, tol)
	if err != nil {
		return pointquery.Undecided
	}
	return pointquery.Location(at)
}

// DistanceToPoint measures the minimum distance in millimetres from p to this
// solid. An interior or boundary point has distance zero, without a mesh where
// the body's own record proves it. A prism or a stack of prisms with arcs or
// circles in its outline, a full revolve and a prism with turned parts also
// measure an outside point off their record where LocatePoint reads that
// record, and the result's Bound holds no mesh error: it is of rounding size, or
// covers which piece or point is nearest where that is not known, as very near a
// circle's center. A point in the mouth of a turned hole is not measured so. No
// answer off a record needs Verify; a point that needs the mesh of an unverified
// body is ErrUnsupported (agent-docs/point-containment-design.md §6.2).
// Any other result encloses the true distance using a verified mesh boundary; when
// membership cannot be proved, its lower bound
// is zero. tol is the positive tessellation chord tolerance, not an accuracy: a
// body that holds a coarser mesh than tol asks for is read at the mesh it
// holds, and the result's Bound shows it. Retired bodies remain readable; sheets
// return ErrNotSolid.
func (b *Body) DistanceToPoint(ctx context.Context, p r3.Vec, tol units.Value) (Measurement, error) {
	if ctx == nil || b == nil || b.n.Doc == nil {
		return Measurement{}, fmt.Errorf(`%w: point distance requires a body and context`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return Measurement{}, err
	}
	if !proofbound.FiniteVec(p) {
		return Measurement{}, fmt.Errorf(`%w: the query point must be finite`, ErrNotFinite)
	}
	if !b.n.Solid {
		return Measurement{}, ErrNotSolid
	}
	b, err := b.chamferMesh(ctx)
	if err != nil {
		return Measurement{}, err
	}
	side, open := b.recordSide(ctx, p, tol)
	if c, ok, err := b.recordClosest(ctx, p, side, open); ok || err != nil {
		return c.Distance, err
	}
	mesh, err := heldReaderMesh(ctx, b, tol)
	if err != nil {
		return Measurement{}, err
	}
	if err := requireVerified(ctx, b, mesh); err != nil {
		return Measurement{}, err
	}
	return distanceResult(pointquery.BodyDistance(ctx, p, &mesh.n, mesh.pointQueryData(), b.meshSide(ctx, p, tol, side)))
}

// DistanceToPoint measures the minimum distance in millimetres from p to this
// face's trimmed patch. The face may belong to a solid or sheet, including a
// retired body. tol is the positive tessellation chord tolerance. A verified
// two-sided face displacement bounds the returned measurement. A body with an
// unrun check left to [Document.Verify] is ErrUnsupported.
func (f *Face) DistanceToPoint(ctx context.Context, p r3.Vec, tol units.Value) (Measurement, error) {
	if ctx == nil || f == nil || f.n.Body == nil || f.n.Body.Doc == nil {
		return Measurement{}, fmt.Errorf(`%w: face distance requires a face and context`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return Measurement{}, err
	}
	if !proofbound.FiniteVec(p) {
		return Measurement{}, fmt.Errorf(`%w: the query point must be finite`, ErrNotFinite)
	}
	mesh, err := readerMesh(ctx, shapeHandle(f.n.Body), tol, VerifyBoundary)
	if err != nil {
		return Measurement{}, err
	}
	return distanceResult(pointquery.FaceDistance(ctx, p, &mesh.n, faceNode(f)))
}

// ClosestPoint is the nearest point to a query point that Body.ClosestPoint and
// Face.ClosestPoint read. Point lies within OffSurface of the true boundary (or
// patch), and its distance from the query point is within OffSurface of the
// true minimum distance. Distance is the reading DistanceToPoint gives. A
// query point proven inside or on a solid is its own closest point, with
// OffSurface zero. So is one that lies by a wall a blended rim's rounding moved,
// with OffSurface a bound on its distance, of that rounding's size. Where [Body.LocatePoint] leaves the location undecided, Point
// is on the mesh and OffSurface is no less than its distance from the query
// point.
type ClosestPoint struct {
	Point      r3.Vec
	Distance   Measurement
	OffSurface units.Value
}

// ClosestPoint finds the point of this solid nearest p (agent-docs/point-containment-design.md).
// When [Body.LocatePoint] proves p inside or on the solid, p is returned. For
// any other point it reads what DistanceToPoint measures, the body's record or the verified mesh boundary. On the mesh
// the nearest point is found in exact rational arithmetic and rounded to
// floats, and the result states how far that point can lie from the true
// boundary. tol is the positive tessellation chord tolerance. A body that holds
// a coarser mesh than tol asks for is read at the mesh it holds, and OffSurface
// shows it. As for DistanceToPoint, only a point that needs the mesh of an
// unverified body is ErrUnsupported. Retired bodies remain readable; sheets
// return ErrNotSolid.
func (b *Body) ClosestPoint(ctx context.Context, p r3.Vec, tol units.Value) (ClosestPoint, error) {
	if ctx == nil || b == nil || b.n.Doc == nil {
		return ClosestPoint{}, fmt.Errorf(`%w: closest point requires a body and context`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return ClosestPoint{}, err
	}
	if !proofbound.FiniteVec(p) {
		return ClosestPoint{}, fmt.Errorf(`%w: the query point must be finite`, ErrNotFinite)
	}
	if !b.n.Solid {
		return ClosestPoint{}, ErrNotSolid
	}
	b, err := b.chamferMesh(ctx)
	if err != nil {
		return ClosestPoint{}, err
	}
	side, open := b.recordSide(ctx, p, tol)
	if c, ok, err := b.recordClosest(ctx, p, side, open); ok || err != nil {
		return closestResult(c, err)
	}
	mesh, err := heldReaderMesh(ctx, b, tol)
	if err != nil {
		return ClosestPoint{}, err
	}
	if err := requireVerified(ctx, b, mesh); err != nil {
		return ClosestPoint{}, err
	}
	return closestResult(pointquery.BodyClosest(ctx, p, &mesh.n, mesh.pointQueryData(), b.meshSide(ctx, p, tol, side)))
}

// ClosestPoint finds the point of this face's trimmed patch nearest p. It
// reads the triangles a verified mesh attributes to the face, as
// Face.DistanceToPoint does, so Point lies within OffSurface of the patch.
// The face may belong to a solid or sheet, including a retired body. tol is
// the positive tessellation chord tolerance. A body with an unrun check left to
// [Document.Verify] is ErrUnsupported.
func (f *Face) ClosestPoint(ctx context.Context, p r3.Vec, tol units.Value) (ClosestPoint, error) {
	if ctx == nil || f == nil || f.n.Body == nil || f.n.Body.Doc == nil {
		return ClosestPoint{}, fmt.Errorf(`%w: closest point requires a face and context`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return ClosestPoint{}, err
	}
	if !proofbound.FiniteVec(p) {
		return ClosestPoint{}, fmt.Errorf(`%w: the query point must be finite`, ErrNotFinite)
	}
	mesh, err := readerMesh(ctx, shapeHandle(f.n.Body), tol, VerifyBoundary)
	if err != nil {
		return ClosestPoint{}, err
	}
	return closestResult(pointquery.FaceClosest(ctx, p, &mesh.n, faceNode(f)))
}

// closestResult converts a closest-point reading to its public form.
func closestResult(c pointquery.Closest, err error) (ClosestPoint, error) {
	if err != nil {
		return ClosestPoint{}, err
	}
	return ClosestPoint{Point: c.Point, Distance: c.Distance, OffSurface: units.Millimeters(c.OffSurface)}, nil
}

// distanceResult converts a distance reading to its public measurement.
func distanceResult(m measurement.Measurement, err error) (Measurement, error) {
	if err != nil {
		return Measurement{}, err
	}
	return m, nil
}
