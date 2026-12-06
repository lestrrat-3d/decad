package exactcut

import (
	"context"
	"fmt"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/sketch/geom"
)

// CellTriangle carries the exact graph point handles of a triangulated cell.
type CellTriangle [3]geom.RationalPointID

// TriangleCell is a part of one original source triangle. Covering contains the
// other operand's coplanar triangle indices over this cell.
type TriangleCell struct {
	Face      geom.RationalFaceID
	Covering  []int
	Triangles []CellTriangle
}

// Arrangement owns the Sketch handles for one projected source triangle.
type Arrangement struct {
	mu         sync.RWMutex
	closed     bool
	snapshot   *geom.RationalSnapshot
	graph      *geom.RationalSubdivision
	faces      *geom.RationalFaces
	membership *geom.RationalMembership
	cells      []TriangleCell
}

func rationalRecord(v *big.Rat) geom.Rational {
	return geom.Rational{Negative: v.Sign() < 0, Numerator: v.Num().Bytes(), Denominator: v.Denom().Bytes()}
}
func pointRecord(p PlanePoint) geom.RationalPoint {
	return geom.RationalPoint{X: rationalRecord(p.X), Y: rationalRecord(p.Y)}
}
func triangleContains(t [3]PlanePoint, p PlanePoint) bool {
	var positive, negative bool
	for i := range 3 {
		s := orient(t[i], t[(i+1)%3], p)
		positive = positive || s > 0
		negative = negative || s < 0
	}
	return !(positive && negative)
}

// arrangementInput derives the complete ordered 2D scene from the captured 3D
// triangle-pair records. The external producer identities remain a caller gate.
func arrangementInput(ctx context.Context, scene PlaneScene) (geom.RationalTriangleScene, map[uint64]int, error) {
	if len(scene.Contacts) > 32768 {
		return geom.RationalTriangleScene{}, nil, fmt.Errorf("%w: triangle contact limit", decaderr.ErrUnsupported)
	}
	var out geom.RationalTriangleScene
	peers := map[uint64]int{}
	type outline struct {
		id     uint64
		points [3]PlanePoint
	}
	outlines := []outline{{id: 0, points: scene.Outline}}
	for _, event := range scene.Contacts {
		if err := ctx.Err(); err != nil {
			return geom.RationalTriangleScene{}, nil, err
		}
		if event.Kind == 3 {
			id := uint64(len(outlines))
			outlines = append(outlines, outline{id: id, points: event.OtherOutline})
			peers[id] = event.OtherTriangle
		}
	}
	if len(outlines) > 256 {
		return geom.RationalTriangleScene{}, nil, fmt.Errorf("%w: coplanar outline limit", decaderr.ErrUnsupported)
	}
	for _, o := range outlines {
		lines := make([]geom.RationalLine, 3)
		for i := range 3 {
			lines[i] = geom.RationalLine{ID: uint64(i), Start: pointRecord(o.points[i]), End: pointRecord(o.points[(i+1)%3])}
		}
		out.Outlines.Sources = append(out.Outlines.Sources, geom.RationalSource{ID: o.id, Loops: []geom.RationalLoop{{Lines: lines}}})
	}
	for _, e := range scene.Contacts {
		if err := ctx.Err(); err != nil {
			return geom.RationalTriangleScene{}, nil, err
		}
		if e.Kind != 2 {
			continue
		}
		out.Segments = append(out.Segments, geom.RationalSegment{ID: uint64(e.Contact), Label: uint64(e.OtherTriangle), Start: pointRecord(e.P0), End: pointRecord(e.P1)})
	}
	for _, e := range scene.Contacts {
		if err := ctx.Err(); err != nil {
			return geom.RationalTriangleScene{}, nil, err
		}
		if e.Kind != 1 {
			continue
		}
		first, second := scene.Triangle, e.OtherTriangle
		if scene.Side == 1 {
			first, second = second, first
		}
		event := geom.RationalEvent{ID: uint64(e.Contact), Point: pointRecord(e.P0), Provenance: []geom.RationalEventProvenance{{First: uint64(first), Second: uint64(second), Occurrence: uint64(e.Contact)}}}
		for i, o := range outlines {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return geom.RationalTriangleScene{}, nil, err
				}
			}
			if triangleContains(o.points, e.P0) {
				event.References = append(event.References, geom.RationalEventRef{Kind: geom.RationalEventTriangle, SourceID: o.id})
			}
			for i := range 3 {
				if onSegment(o.points[i], o.points[(i+1)%3], e.P0) {
					event.References = append(event.References, geom.RationalEventRef{Kind: geom.RationalEventEdge, SourceID: o.id, LineID: uint64(i)})
				}
			}
		}
		for i, segment := range scene.Contacts {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return geom.RationalTriangleScene{}, nil, err
				}
			}
			if segment.Kind == 2 && onSegment(segment.P0, segment.P1, e.P0) {
				event.References = append(event.References, geom.RationalEventRef{Kind: geom.RationalEventSegment, LineID: uint64(segment.Contact)})
			}
		}
		if len(event.References) == 0 {
			return geom.RationalTriangleScene{}, nil, fmt.Errorf("%w: point contact outside all local sources", decaderr.ErrUnsupported)
		}
		out.Events = append(out.Events, event)
	}
	return out, peers, nil
}

func rationalValue(r geom.Rational) *big.Rat {
	v := new(big.Rat).SetFrac(new(big.Int).SetBytes(r.Numerator), new(big.Int).SetBytes(r.Denominator))
	if r.Negative {
		v.Neg(v)
	}
	return v
}

// BuildArrangement feeds one captured triangle's exact contacts through Sketch
// and triangulates its selected cells. It does not authenticate live producers,
// classify the other solid or certify a complete Cut.
func BuildArrangement(ctx context.Context, op *geom.ExactOperation, source *Snapshot, side, index int) (*Arrangement, error) {
	if ctx == nil || op == nil || source == nil {
		return nil, fmt.Errorf("%w: invalid triangle arrangement input", decaderr.ErrUnsupported)
	}
	scene, err := source.Scene(ctx, side, index)
	if err != nil {
		return nil, err
	}
	// This provisional reservation does not yet cover every adapter allocation.
	// Production dispatch must remain disabled until the shared meter audit passes.
	reserve, err := op.Reserve(uint64(len(scene.Contacts)+1) * 2048)
	if err != nil {
		return nil, err
	}
	defer reserve.Close()
	in, peers, err := arrangementInput(ctx, scene)
	if err != nil {
		return nil, err
	}
	if err := op.Charge(uint64(len(scene.Contacts)+1), uint64(len(in.Segments)+len(in.Events)+len(in.Outlines.Sources))); err != nil {
		return nil, err
	}
	a := &Arrangement{}
	ok := false
	defer func() {
		if !ok {
			a.Close()
		}
	}()
	a.snapshot, err = op.NewTriangleSnapshot(in)
	if err != nil {
		return nil, err
	}
	freshScene, err := source.Scene(ctx, side, index)
	if err != nil {
		return nil, err
	}
	fresh, _, err := arrangementInput(ctx, freshScene)
	if err != nil {
		return nil, err
	}
	if err = a.snapshot.AuthenticateTriangle(fresh); err != nil {
		return nil, err
	}
	a.graph, err = a.snapshot.Subdivide()
	if err != nil {
		return nil, fmt.Errorf("triangle subdivision: %w", err)
	}
	a.faces, err = a.graph.WalkFaces()
	if err != nil {
		return nil, fmt.Errorf("triangle face walks: %w", err)
	}
	a.membership, err = a.faces.Classify()
	if err != nil {
		return nil, fmt.Errorf("triangle face membership: %w", err)
	}
	count, err := a.faces.Count()
	if err != nil {
		return nil, err
	}
	totalTriangles := 0
	for i := 0; i < count; i++ {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		face, info, err := a.faces.Face(i)
		if err != nil {
			return nil, err
		}
		inside, err := a.membership.Inside(face, 0)
		if err != nil {
			return nil, err
		}
		if info.Exterior {
			if inside {
				return nil, fmt.Errorf("%w: source contains exterior", decaderr.ErrUnsupported)
			}
			continue
		}
		if !inside {
			continue
		}
		cell := TriangleCell{Face: face}
		for id := uint64(1); id <= uint64(len(peers)); id++ {
			other := peers[id]
			inside, err := a.membership.Inside(face, id)
			if err != nil {
				return nil, err
			}
			if inside {
				cell.Covering = append(cell.Covering, other)
			}
		}
		var cycles [][]PlanePoint
		var handles []geom.RationalPointID
		for k := 0; k < info.Cycles; k++ {
			cycle, err := a.faces.Boundary(face, k)
			if err != nil {
				return nil, err
			}
			var boundary []PlanePoint
			for j := 0; j < cycle.Edges; j++ {
				p, _, err := a.faces.BoundaryEdge(face, k, j)
				if err != nil {
					return nil, err
				}
				point, err := a.graph.Point(p)
				if err != nil {
					return nil, err
				}
				handles = append(handles, p)
				boundary = append(boundary, PlanePoint{X: rationalValue(point.X), Y: rationalValue(point.Y)})
			}
			cycles = append(cycles, boundary)
		}
		boundary, triangles, err := TriangulateHoles(ctx, cycles)
		if err != nil {
			return nil, err
		}
		var events []PlanePoint
		var eventHandles []geom.RationalPointID
		for j := range in.Events {
			adjacent, err := a.faces.EventFaces(j)
			if err != nil {
				return nil, err
			}
			belongs := false
			for _, f := range adjacent {
				if f == face {
					belongs = true
					break
				}
			}
			if !belongs {
				continue
			}
			id, err := a.graph.EventPoint(j)
			if err != nil {
				return nil, err
			}
			p, err := a.graph.Point(id)
			if err != nil {
				return nil, err
			}
			eventHandles = append(eventHandles, id)
			events = append(events, PlanePoint{X: rationalValue(p.X), Y: rationalValue(p.Y)})
		}
		vertices, triangles, ids, err := InsertPoints(ctx, boundary, triangles, events)
		if err != nil {
			return nil, err
		}
		for j, id := range ids {
			if id < len(handles) {
				if handles[id] != eventHandles[j] {
					return nil, fmt.Errorf("%w: point identity mismatch", decaderr.ErrUnsupported)
				}
				continue
			}
			if id == len(handles) {
				handles = append(handles, eventHandles[j])
				continue
			}
			return nil, fmt.Errorf("%w: missing graph point identity", decaderr.ErrUnsupported)
		}
		if len(triangles) > 500000-totalTriangles {
			return nil, fmt.Errorf("%w: triangle subdivision limit", decaderr.ErrUnsupported)
		}
		totalTriangles += len(triangles)
		area := new(big.Rat)
		for _, t := range triangles {
			p, q, r := vertices[t[0]], vertices[t[1]], vertices[t[2]]
			cross := new(big.Rat).Sub(new(big.Rat).Mul(new(big.Rat).Sub(q.X, p.X), new(big.Rat).Sub(r.Y, p.Y)), new(big.Rat).Mul(new(big.Rat).Sub(q.Y, p.Y), new(big.Rat).Sub(r.X, p.X)))
			if cross.Sign() <= 0 {
				return nil, fmt.Errorf("%w: reversed cell triangle", decaderr.ErrUnsupported)
			}
			area.Add(area, cross)
			tri := CellTriangle{handles[t[0]], handles[t[1]], handles[t[2]]}
			if scene.Orientation < 0 {
				tri[1], tri[2] = tri[2], tri[1]
			}
			cell.Triangles = append(cell.Triangles, tri)
		}
		area.Quo(area, big.NewRat(2, 1))
		if area.Cmp(rationalValue(info.Area)) != 0 {
			return nil, fmt.Errorf("%w: incomplete cell coverage", decaderr.ErrUnsupported)
		}
		a.cells = append(a.cells, cell)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	ok = true
	return a, nil
}

// Cells returns copies of the selected cells and their graph-local handles.
func (a *Arrangement) Cells() ([]TriangleCell, error) {
	if a == nil {
		return nil, decaderr.ErrUnsupported
	}
	a.mu.RLock()
	defer a.mu.RUnlock()
	if a.closed {
		return nil, decaderr.ErrUnsupported
	}
	out := make([]TriangleCell, len(a.cells))
	for i, c := range a.cells {
		out[i] = TriangleCell{Face: c.Face, Covering: append([]int(nil), c.Covering...), Triangles: append([]CellTriangle(nil), c.Triangles...)}
	}
	return out, nil
}

// Point returns copied coordinates from this arrangement's graph.
func (a *Arrangement) Point(id geom.RationalPointID) (PlanePoint, error) {
	if a == nil {
		return PlanePoint{}, decaderr.ErrUnsupported
	}
	a.mu.RLock()
	defer a.mu.RUnlock()
	if a.closed {
		return PlanePoint{}, decaderr.ErrUnsupported
	}
	p, err := a.graph.Point(id)
	if err != nil {
		return PlanePoint{}, err
	}
	return PlanePoint{X: rationalValue(p.X), Y: rationalValue(p.Y)}, nil
}

// Close invalidates the arrangement and releases its Sketch descendants.
func (a *Arrangement) Close() error {
	if a == nil {
		return nil
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	if a.closed {
		return nil
	}
	for _, close := range []func() error{func() error {
		if a.membership != nil {
			return a.membership.Close()
		}
		return nil
	}, func() error {
		if a.faces != nil {
			return a.faces.Close()
		}
		return nil
	}, func() error {
		if a.graph != nil {
			return a.graph.Close()
		}
		return nil
	}, func() error {
		if a.snapshot != nil {
			return a.snapshot.Close()
		}
		return nil
	}} {
		if err := close(); err != nil {
			return err
		}
	}
	a.closed = true
	a.cells = nil
	return nil
}
