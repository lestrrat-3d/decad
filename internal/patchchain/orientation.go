package patchchain

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// OrientedEdge is an edge whose new patch face takes the given walk direction.
type OrientedEdge[E comparable, V comparable] struct {
	Edge       E
	Start, End V
	Forward    bool
}

// Orient walks the chosen edge senses into one connected cyclic order. Each
// selected edge's sense must already oppose its adjacent face's use. The
// chosen end of each edge must meet exactly one next start, and the walk must
// visit every edge before closing; disagreement is Table R row R18.
func Orient[E comparable, V comparable](edges []OrientedEdge[E, V], row string) ([]OrientedEdge[E, V], error) {
	nextFrom := map[V]*OrientedEdge[E, V]{}
	ends := map[E][2]V{}
	for i := range edges {
		oe := &edges[i]
		ends[oe.Edge] = [2]V{oe.Start, oe.End}
		start := oe.End
		if oe.Forward {
			start = oe.Start
		}
		if _, dup := nextFrom[start]; dup {
			return nil, fmt.Errorf(`%w: the chain's adjacent faces do not agree on its orientation (%s)`, decaderr.ErrDegenerate, row)
		}
		nextFrom[start] = oe
	}

	order := make([]OrientedEdge[E, V], 0, len(edges))
	seen := map[E]bool{}
	cur, curForward := edges[0].Edge, edges[0].Forward
	for range edges {
		if seen[cur] {
			return nil, fmt.Errorf(`%w: the chain's adjacent faces do not agree on its orientation (%s)`, decaderr.ErrDegenerate, row)
		}
		seen[cur] = true
		pair := ends[cur]
		order = append(order, OrientedEdge[E, V]{Edge: cur, Start: pair[0], End: pair[1], Forward: curForward})
		end := pair[0]
		if curForward {
			end = pair[1]
		}
		nxt, ok := nextFrom[end]
		if !ok {
			return nil, fmt.Errorf(`%w: the chain's adjacent faces do not agree on its orientation (%s)`, decaderr.ErrDegenerate, row)
		}
		cur, curForward = nxt.Edge, nxt.Forward
	}
	if cur != edges[0].Edge || len(seen) != len(edges) {
		return nil, fmt.Errorf(`%w: the chain's adjacent faces do not agree on its orientation (%s)`, decaderr.ErrDegenerate, row)
	}
	return order, nil
}

// CurveKind identifies the curve record a patch boundary can emit.
type CurveKind uint8

const (
	Line CurveKind = iota
	Circle
	Arc
	Unsupported
)

// GeometryEdge is one ordered edge of the rebuilt patch boundary.
type GeometryEdge struct {
	Start, End   r3.Vec
	Center, Axis r3.Vec
	Radius       units.Value
	Kind         CurveKind
	CurveName    string
	Forward      bool
	// Bound is how far the denoted edge can lie from the held one that runs the same
	// way: its ends, its centre and every point between. It is infinite where the
	// builder does not prove it.
	Bound float64
}

// orientedNormal returns a normal of the chain's plane, on the side from which the
// whole walk runs counter-clockwise. Reversing the walk negates it.
//
// The direction is the axis of the first circular edge, or a straight chain's
// Newell sum: Σ Pi × Pi+1 in walk order is twice its signed area vector,
// independent of the origin. The sum states the side as well. An axis does not: an
// arc that cuts into the rim turns the other way than the walk does. So the side
// comes from the area vector of the whole walk (walkSide), whichever edge is first.
// Where that area does not decide the side of the denoted rim, the axis stays as it is.
// The walk itself is never changed here. An exact-arm patch publishes this normal; a
// level-arm patch uses it only to choose the level normal's sign
// (agent-docs/surface-design.md §5.2). Float operations retain their order.
func orientedNormal(ctx context.Context, p *placing, edges []GeometryEdge) (r3.Vec, error) {
	for _, edge := range edges {
		if edge.Kind != Circle && edge.Kind != Arc {
			continue
		}
		axis := edge.Axis
		if !edge.Forward {
			axis = axis.Scale(-1)
		}
		side, err := walkSide(ctx, p, edges, axis)
		if err != nil {
			return r3.Vec{}, err
		}
		if side < 0 {
			axis = axis.Scale(-1)
		}
		return axis, nil
	}

	var sum r3.Vec
	for _, edge := range edges {
		a, b := edge.Start, edge.End
		if !edge.Forward {
			a, b = b, a
		}
		sum = sum.Add(a.Cross(b))
	}
	if _, ok := sum.Normalize(); !ok {
		return r3.Vec{}, fmt.Errorf(`%w: a PatchEdges chain's orientation is degenerate`, decaderr.ErrDegenerate)
	}
	return sum, nil
}

// walkArea is twice the area vector of a closed walk: that of the polygon through its
// corners, and for each circular edge the part between the edge and its chord. An
// arc runs counter-clockwise about its axis from Start to End. With s and e the
// corners read from its centre and θ the sweep, that part is |s||e|·θ − axis·(s × e).
// A full circle has no chord, and its part is 2π|s|².
//
// The second result is how far that sum can be from the denoted rim's. Each edge adds
// three shares.
//   - For the float steps: its size times its size and largest coordinate together,
//     times 2⁻⁴⁶ for every edge of the walk and eight more.
//   - For its Bound d: 256·d times its size and d together. Both walks are read from
//     the same point. A chord whose ends move by d changes its cross product by at most
//     d(|a| + |b|) + d². An arc that runs the same way round, its ends and its centre
//     off by at most d and its radius r by 2d, turns by at most about 7d/r more or less,
//     so its part changes by less than a hundred times d(r + d).
//   - For products below the normal range: 2⁻¹⁰⁶⁰, where each of them is off by at most
//     2⁻¹⁰⁷⁵.
//
// An arc whose ends lie in one direction from its centre to within its shares can be a
// point or a whole turn, so it adds the whole turn. An edge whose size, coordinates or
// Bound are past 2⁴⁰⁰ makes the result infinite: no product below that overflows.
func walkArea(ctx context.Context, p *placing, edges []GeometryEdge) (r3.Vec, float64, error) {
	from := edges[0].Start
	var sum r3.Vec
	slack, unit := 0.0, 0x1p-46*float64(len(edges)+8)
	for _, edge := range edges {
		if err := p.step(ctx); err != nil {
			return r3.Vec{}, 0, err
		}
		a, b := edge.Start.Sub(from), edge.End.Sub(from)
		s, e := edge.Start.Sub(edge.Center), edge.End.Sub(edge.Center)
		size, far := a.Len()+b.Len(), max(vecReach(edge.Start), vecReach(edge.End), vecReach(from))
		if edge.Kind != Line {
			size, far = size+s.Len()+e.Len(), max(far, vecReach(edge.Center))
		}
		if !(max(size, far, edge.Bound) <= 0x1p400) {
			return r3.Vec{}, math.Inf(1), nil
		}
		area := a.Cross(b)
		off := unit*size*(size+far) + 256*edge.Bound*(size+edge.Bound) + 0x1p-1060
		switch edge.Kind {
		case Circle:
			area = edge.Axis.Scale(2 * math.Pi * s.Dot(s))
		case Arc:
			sin, cos := edge.Axis.Dot(s.Cross(e)), s.Dot(e)
			sweep, both := math.Atan2(sin, cos), math.Hypot(sin, cos)
			if sweep <= 0 {
				sweep += 2 * math.Pi
			}
			area = area.Add(edge.Axis.Scale(float64(both*sweep) - sin))
			if math.Abs(sin) <= off && cos >= -off {
				off += 2 * math.Pi * (both + off)
			}
		}
		if !edge.Forward {
			area = area.Scale(-1)
		}
		sum = sum.Add(area)
		slack += off
	}
	return sum, slack, nil
}

func vecReach(v r3.Vec) float64 { return max(math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z)) }

// walkSide is 1 where the walk runs counter-clockwise seen from axis's side, -1 where it
// runs clockwise, and 0 where its area does not stand clear of the slack.
func walkSide(ctx context.Context, p *placing, edges []GeometryEdge, axis r3.Vec) (int, error) {
	area, slack, err := walkArea(ctx, p, edges)
	if err != nil {
		return 0, err
	}
	switch along := area.Dot(axis); {
	case along > slack:
		return 1, nil
	case along < -slack:
		return -1, nil
	}
	return 0, nil
}

// LevelNormal uses the fitted normal only to choose the recorded normal's sign.
// The published direction is the token's frame-derived normal or its exact
// negation, never the tilt or magnitude fitted to bounded vertices.
func LevelNormal(fitted, tokenNormal r3.Vec) (r3.Vec, error) {
	sign := fitted.Dot(tokenNormal)
	if sign == 0 {
		return r3.Vec{}, fmt.Errorf(`%w: a PatchEdges chain's orientation is degenerate against its own level`, decaderr.ErrDegenerate)
	}
	if sign < 0 {
		return tokenNormal.Scale(-1), nil
	}
	return tokenNormal, nil
}

// PlaneFrameFromNormal builds the plane frame from the chain's chosen normal.
// It projects a nonparallel reference into the plane with r3 operations,
// then delegates orthonormal frame construction to r3.NewFrame.
func PlaneFrameFromNormal(origin, normal r3.Vec) (r3.Frame, error) {
	n, ok := normal.Normalize()
	if !ok {
		return r3.Frame{}, fmt.Errorf(`%w: a PatchEdges chain's plane normal is degenerate`, decaderr.ErrDegenerate)
	}
	ref := r3.NewVec(1, 0, 0)
	if math.Abs(n.Dot(ref)) > 0.9 {
		ref = r3.NewVec(0, 1, 0)
	}
	u, ok := ref.Sub(n.Scale(ref.Dot(n))).Normalize()
	if !ok {
		return r3.Frame{}, fmt.Errorf(`%w: a PatchEdges chain's plane normal is degenerate`, decaderr.ErrDegenerate)
	}
	v := n.Cross(u)
	return r3.NewFrame(origin, u, v)
}

// SegmentsInFrame records each ordered edge in the chosen plane frame. When
// a curved edge's effective axis opposes the frame normal, the segment swaps
// Start and End together with TStart and TEnd. Reversing only the range would
// record the same arc backwards; swapping both describes the complementary
// arc while preserving the chain's walked endpoints (surface §5.2).
func SegmentsInFrame(frame r3.Frame, edges []GeometryEdge) ([]sectionrecord.CurveSegment, error) {
	segs := make([]sectionrecord.CurveSegment, len(edges))
	for i, edge := range edges {
		start, end := edge.Start, edge.End
		if !edge.Forward {
			start, end = end, start
		}
		p2Start := point2(frame, start)
		p2End := point2(frame, end)
		switch edge.Kind {
		case Line:
			segs[i] = sectionrecord.LineSeg{Start: p2Start, End: p2End, TStart: 0, TEnd: 1}
		case Circle:
			axis := edge.Axis
			if !edge.Forward {
				axis = axis.Scale(-1)
			}
			center := point2(frame, edge.Center)
			if axis.Dot(frame.N()) > 0 {
				segs[i] = sectionrecord.CircleSeg{Center: center, Radius: edge.Radius, CCW: true, TStart: 0, TEnd: 1}
			} else {
				segs[i] = sectionrecord.CircleSeg{Center: center, Radius: edge.Radius, CCW: false, TStart: 1, TEnd: 0}
			}
		case Arc:
			axis := edge.Axis
			if !edge.Forward {
				axis = axis.Scale(-1)
			}
			center := point2(frame, edge.Center)
			if axis.Dot(frame.N()) > 0 {
				segs[i] = sectionrecord.ArcSeg{Center: center, Start: p2Start, End: p2End, TStart: 0, TEnd: 1}
			} else {
				segs[i] = sectionrecord.ArcSeg{Center: center, Start: p2End, End: p2Start, TStart: 1, TEnd: 0}
			}
		default:
			return nil, fmt.Errorf(`%w: PatchEdges cannot represent curve kind %s`, decaderr.ErrUnsupported, edge.CurveName)
		}
	}
	return segs, nil
}

func point2(frame r3.Frame, p r3.Vec) sectionrecord.Point2 {
	local := frame.ToLocal(p)
	return sectionrecord.Point2{U: local.X, V: local.Y}
}
