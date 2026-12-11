package prismrecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// TranslationShape carries an admitted source prism's immutable record and
// the number of curve identities reserved by a repeat of its rim walk.
type TranslationShape struct {
	Payload Payload
	extent  float64
	Curves  int
}

const prismTranslationGridLimit = 1 << 21

// Admits checks that t keeps the recorded coordinates on the grid.
func (s *TranslationShape) Admits(t r3.Transform) bool {
	if !t.IsValid() || t.Basis() != r3.Identity().Basis() {
		return false
	}
	offset := t.Translation()
	return TranslationGrid(offset.X) && TranslationGrid(offset.Y) && TranslationGrid(offset.Z) &&
		s.extent+max(math.Abs(offset.X), math.Abs(offset.Y), math.Abs(offset.Z)) <= prismTranslationGridLimit
}

// TranslationGrid admits an integral coordinate within the replay envelope.
func TranslationGrid(v float64) bool {
	return math.Abs(v) <= prismTranslationGridLimit && math.Trunc(v) == v
}

// TranslationShapeOf reads a native grid prism and counts its rim identities.
// Lines and full circles keep their walk combinatorics on this grid.
func TranslationShapeOf(node *topo.Body) *TranslationShape {
	p, ok := node.ReadPayload().(Payload)
	if !ok || !node.Solid || p.Frame.Origin() != (r3.Vec{}) ||
		p.Frame.U() != (r3.Vec{X: 1}) || p.Frame.V() != (r3.Vec{Y: 1}) ||
		p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 ||
		p.BlendKind != "" || len(p.BlendSegs) != 0 || p.Carriers != nil ||
		p.ExactCarriers != nil || len(p.Upstream) != 0 {
		return nil
	}
	if !TranslationGrid(p.Z0) || !TranslationGrid(p.Z1) {
		return nil
	}
	s := &TranslationShape{Payload: p, extent: max(math.Abs(p.Z0), math.Abs(p.Z1))}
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
	for _, v := range topobuild.Vertices(node) {
		if v.Denot.ID != 0 {
			s.Curves++
		}
	}
	for _, e := range topobuild.Edges(node) {
		if e.Denot.ID != 0 {
			s.Curves++
		}
	}
	return s
}

func wholeGridEdge(start, end float64) bool {
	return start == 0 && end == 1 || start == 1 && end == 0
}

func (s *TranslationShape) include(p sectionrecord.Point2, radius float64) bool {
	if !TranslationGrid(p.U) || !TranslationGrid(p.V) || !TranslationGrid(radius) {
		return false
	}
	s.extent = max(s.extent, math.Abs(p.U)+radius, math.Abs(p.V)+radius)
	return true
}
