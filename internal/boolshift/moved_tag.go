package boolshift

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfaceplace"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// SpanningPieces marks a face in FacePieces whose facets lie in more than one
// connected piece of the mesh.
const SpanningPieces = -1

// FacePieces maps each source face of m to the connected piece of pc its facets
// lie in, or to SpanningPieces when they lie in several. A face with no facet in
// m has no entry.
func FacePieces(m *topo.Mesh, pc Pieces) map[*topo.Face]int {
	out := map[*topo.Face]int{}
	for f := range m.Triangles {
		if f >= len(m.Source) || m.Source[f] == nil {
			continue
		}
		src, c := m.Source[f], pc.ofFacet[f]
		prev, seen := out[src]
		switch {
		case !seen:
			out[src] = c
		case prev != c:
			out[src] = SpanningPieces
		}
	}
	return out
}

// TagReach bounds the distance of any true boundary point of m from a held
// vertex: the largest vertex bound or mesh bound, plus the mesh bound, as a
// placement reads it (facetedrecord.PlacedTagDeparture).
func TagReach(m *topo.Mesh) (float64, error) {
	beta, err := topobuild.VertexBounds(m)
	if err != nil {
		return 0, err
	}
	reach := m.Bound
	for _, b := range beta {
		reach = max(reach, b)
	}
	return proofbound.AbsSumUpper(reach, m.Bound), nil
}

// MovedGroup returns the group of a face of the second operand on a shifted
// retry (agent-docs/gap-tolerance-design.md §5.2), g being the group SourceTag
// read from the unmoved face. piece is the face's entry in FacePieces, and ok
// whether it has one. verts and reach are the unmoved operand mesh's vertices
// and TagReach.
//
// The true solid of the result is A∘(B+s), so a face of a piece translated by s
// lies on its tag translated by s, never on the unmoved tag. A face of a piece
// no shift names keeps g. A face of a translated piece carries the translated
// tag, charged as a placement by the same translation
// (facetedrecord.PlacedTagDeparture): the charge is zero when every position
// parameter of the tag plus s is exactly representable, and otherwise the
// rounding of the moved origin. Every other face keeps its provenance and no
// tag: a grown piece (not a translation), a face spanning Pieces, a tag that is
// not retained, a denoted patch, a Cone and a placement charge that is not
// stated.
func MovedGroup(g facetedrecord.Group, piece int, ok bool, shifts map[int]PieceShift, verts []r3.Vec,
	reach float64) facetedrecord.Group {
	sh, moved := shifts[piece]
	return MovedGroupWithShift(g, piece, ok, sh, moved, verts, reach)
}
func MovedGroupWithShift(g facetedrecord.Group, piece int, ok bool, sh PieceShift, moved bool, verts []r3.Vec, reach float64) facetedrecord.Group {
	bare := facetedrecord.Group{Origins: g.Origins, Upstream: g.Upstream, Source: g.Source, Split: g.Split,
		TruePlane: g.TruePlane.Untagged()}
	if !ok || piece == SpanningPieces {
		return bare
	}
	if !moved {
		return g
	}
	if sh.Grow != 0 || g.Surface == nil || !g.Retained || g.Denoted != nil {
		return bare
	}
	delta, err := r3.Translation(sh.Move)
	if err != nil {
		return bare
	}
	tag, err := surfaceplace.TransformSurface(g.Surface, delta)
	if err != nil {
		return bare
	}
	add, stated := facetedrecord.PlacedTagDeparture(g.Surface, tag, delta, verts, reach)
	if !stated {
		return bare
	}
	placedPlane := facetedrecord.PlacedPlane(g, tag, delta)
	g.FilletCarrier = nil
	g.TrueCylinder = nil
	g.TrueWall, g.AreaWall = nil, facetedrecord.PlacedAreaWall(g, tag, add)
	g.TruePlane, g.AreaPlane = facetedrecord.PlacedTruePlane(g, tag, delta), facetedrecord.PlacedAreaPlane(g, tag, delta)
	g.Surface = tag
	g.PlacedPlane = placedPlane
	g.NormalBound = min(2, proofbound.AbsSumUpper(g.NormalBound, add))
	// The extent bound describes the unmoved tag: it drops, the departed tag
	// stays.
	g.ExtentDelta = 0
	// A stated displacement with no record is relative to the tag alone, so
	// the translation keeps it; one relative to a record is dropped with it.
	if g.CapRecord != nil {
		g.CapRecord = g.CapRecord.Under(delta)
		if g.CapRecord == nil {
			g.AxialDelta, g.HasAxialDelta = 0, false
		}
	}
	return g
}
