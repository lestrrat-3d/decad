package prismrecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// PlacementShape carries an admitted source prism's immutable record and
// the number of curve identities reserved by a repeat of its rim walk.
type PlacementShape struct {
	Payload Payload
	extent  float64
	Curves  int
}

const prismPlacementGridLimit = 1 << 21

// Admits checks that a signed axis permutation and shift keep the prism on its grid.
func (s *PlacementShape) Admits(t r3.Transform) bool {
	if !t.IsValid() {
		return false
	}
	b := t.Basis()
	if !replaySignedBasis([3]r3.Vec{b.EX, b.EY, b.EZ}) {
		return false
	}
	offset := t.Translation()
	return gridVector(offset) && s.extent+maxAbsCoordinate(offset) <= prismPlacementGridLimit
}

// AdmitsCopyMotion checks the requested motion before it is composed with the
// source. A proper turn fixes a coordinate axis. A coordinate-plane reflection fixes two.
func (s *PlacementShape) AdmitsCopyMotion(t r3.Transform) bool {
	if !s.Admits(t) {
		return false
	}
	b := t.Basis()
	fixed := 0
	identity := r3.Identity().Basis()
	axes := [3]r3.Vec{identity.EX, identity.EY, identity.EZ}
	for i, axis := range [3]r3.Vec{b.EX, b.EY, b.EZ} {
		if axis == axes[i] {
			fixed++
		}
	}
	return fixed >= 2 || fixed == 1 && !t.IsReflection()
}

// AdmitsQuarterPattern bounds the moved plane record and its world placement.
// Relative to the source origin, a quarter turn moves the record by a signed
// permutation plus the difference of the center and its permutation.
func (s *PlacementShape) AdmitsQuarterPattern(center r3.Vec) bool {
	origin := s.Payload.Xform.Translation()
	return gridVector(center) &&
		s.extent+2*maxAbsCoordinate(center.Sub(origin))+maxAbsCoordinate(origin) <= prismPlacementGridLimit
}

func gridVector(v r3.Vec) bool {
	return PlacementGrid(v.X) && PlacementGrid(v.Y) && PlacementGrid(v.Z)
}

func maxAbsCoordinate(v r3.Vec) float64 {
	return max(math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
}

// PlacementGrid admits an integral coordinate within the replay envelope.
func PlacementGrid(v float64) bool {
	return math.Abs(v) <= prismPlacementGridLimit && math.Trunc(v) == v
}

// PlacementShapeOf reads a native grid prism and counts its rim identities.
// Lines and full circles keep their walk combinatorics on this grid.
func PlacementShapeOf(node *topo.Body) *PlacementShape {
	p, ok := node.ReadPayload().(Payload)
	if !ok || !node.Solid {
		return nil
	}
	s := placementShape(p)
	if s == nil {
		return nil
	}
	for _, v := range topobuild.Vertices(node) {
		if v.CurveToken().ID != 0 {
			s.Curves++
		}
	}
	for _, e := range topobuild.Edges(node) {
		if e.CurveToken().ID != 0 {
			s.Curves++
		}
	}
	return s
}

// WithMovedProfile checks a frame-keeping instance against the placement grid.
// Exact frame-keeping motion preserves the source's rim combinatorics.
func (s *PlacementShape) WithMovedProfile(p Payload) *PlacementShape {
	moved := placementShape(p)
	if moved != nil {
		moved.Curves = s.Curves
	}
	return moved
}

func placementShape(p Payload) *PlacementShape {
	if p.Frame.Origin() != (r3.Vec{}) ||
		p.Frame.U() != (r3.Vec{X: 1}) || p.Frame.V() != (r3.Vec{Y: 1}) ||
		p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 ||
		p.BlendKind != "" || len(p.BlendSegs) != 0 || p.Carriers != nil ||
		p.ExactCarriers != nil || len(p.Upstream) != 0 {
		return nil
	}
	if !PlacementGrid(p.Z0) || !PlacementGrid(p.Z1) {
		return nil
	}
	s := &PlacementShape{Payload: p, extent: max(math.Abs(p.Z0), math.Abs(p.Z1))}
	loops := append([]sectionrecord.LoopRecord{p.Profile.Outer}, p.Profile.Holes...)
	segments := 0
	for _, loop := range loops {
		for _, edge := range loop.Segments {
			switch seg := edge.(type) {
			case sectionrecord.LineSeg:
				if !wholeGridEdge(seg.TStart, seg.TEnd) || !s.include(seg.Start, 0) || !s.include(seg.End, 0) {
					return nil
				}
			case sectionrecord.CircleSeg:
				if len(loop.Segments) != 1 || !wholeGridEdge(seg.TStart, seg.TEnd) ||
					!s.include(seg.Center, seg.Radius.Base()) {
					return nil
				}
			default:
				return nil
			}
			segments++
		}
	}
	if segments > 1024 || !s.Admits(p.Xform) {
		return nil
	}
	return s
}

func wholeGridEdge(start, end float64) bool {
	return start == 0 && end == 1 || start == 1 && end == 0
}

func (s *PlacementShape) include(p sectionrecord.Point2, radius float64) bool {
	if !PlacementGrid(p.U) || !PlacementGrid(p.V) || !PlacementGrid(radius) {
		return false
	}
	s.extent = max(s.extent, math.Abs(p.U)+radius, math.Abs(p.V)+radius)
	return true
}
