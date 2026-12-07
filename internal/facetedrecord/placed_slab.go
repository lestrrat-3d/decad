package facetedrecord

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

type slabPlacement struct {
	linear      [3][3]*big.Rat
	translation [3]*big.Rat
	stretch     float64
	anchor      r3.Vec
	reach       float64
}

// placedSlabSources reads the published source faces, including every
// disconnected fragment of a group. A group whose face declined retention
// cannot regain a positional proof from its payload tag.
func (fp Payload) placedSlabSources(source *topo.Body, unchanged bool) map[int]float64 {
	if source == nil || len(fp.Src) != len(fp.FaceOf) ||
		!source.HasPlacedSlabs() && (unchanged || !slices.ContainsFunc(fp.Groups, slabSourceGroup)) {
		return nil
	}
	faces := topobuild.Faces(source)
	var bounds map[int]float64
	// Read each face once, even when its facets are interleaved.
	seen := make([]bool, len(faces))
	for i, fi := range fp.FaceOf {
		if fi < 0 || fi >= len(faces) || fp.Src[i] < 0 || fp.Src[i] >= len(fp.Groups) {
			return nil
		}
		if seen[fi] {
			continue
		}
		seen[fi] = true
		id := fp.Src[i]
		f, g := faces[fi], fp.Groups[id]
		if !g.Retained {
			continue
		}
		distance, ok := slabSource(f, g, unchanged)
		if !ok {
			distance = math.Inf(1)
		}
		if bounds == nil {
			bounds = make(map[int]float64)
		}
		bounds[id] = max(bounds[id], distance)
	}
	return bounds
}

func slabSourceGroup(g Group) bool {
	if !g.Retained || g.NormalBound != 0 || g.Denoted != nil || g.ExtentDelta != 0 || g.Source == nil {
		return false
	}
	switch g.Surface.(type) {
	case surfacegeom.Plane, surfacegeom.Cylinder:
		return true
	default:
		return false
	}
}

func slabSource(f *topo.Face, group Group, unchanged bool) (float64, bool) {
	if !group.Retained || !f.RetainedTag || f.Denoted != nil || f.ExtentDelta != 0 ||
		f.Source == nil || f.Source != group.Source {
		return 0, false
	}
	claim := f.PlacedSlab()
	switch f.Surface.(type) {
	case surfacegeom.Plane:
		if f.NormalBound != 0 && claim == nil {
			return 0, false
		}
	case surfacegeom.Cylinder:
		if f.TagDeparture != 0 && claim == nil {
			return 0, false
		}
	default:
		return 0, false
	}
	if f.Surface != group.Surface {
		return 0, false
	}
	if distance, ok := claim.Distance(f.Surface); ok {
		return distance, true
	}
	if unchanged {
		return 0, false
	}
	if !f.HasAxialDelta {
		return 0, true
	}
	return f.AxialDelta, f.AxialDelta >= 0 && !proofbound.IsNonFinite(f.AxialDelta)
}

func newSlabPlacement(delta r3.Transform, verts []r3.Vec, reach float64) *slabPlacement {
	linear, err := massmoment.PlacementRotation(delta)
	if err != nil || len(verts) == 0 {
		return nil
	}
	charge, err := massmoment.MapChargeOf(linear)
	translation, ok := massmoment.ExactVec(delta.Translation())
	if err != nil || !ok || !(charge.Stretch <= placedTagMaxDefect) {
		return nil
	}
	return &slabPlacement{linear: linear, translation: translation, stretch: charge.Stretch,
		anchor: verts[0], reach: proofbound.AbsSumUpper(reach, SourceDiameterUpper(verts, 0))}
}

// move bounds the image of a source carrier using the exact affine map
// and the held patch's reach (faceted-source-retention-design.md §11).
func (p *slabPlacement) move(old, moved surfacegeom.Surface, distance float64) *topo.PlacedSlab {
	if p == nil {
		return nil
	}
	var origin, placedOrigin r3.Vec
	var slope float64
	switch tag := old.(type) {
	case surfacegeom.Plane:
		placed, ok := moved.(surfacegeom.Plane)
		if !ok || !tag.Frame.IsValid() || !placed.Frame.IsValid() {
			return nil
		}
		origin, placedOrigin = tag.Frame.Origin(), placed.Frame.Origin()
		a := max(imageGap(p.linear, tag.Frame.U(), placed.Frame.U()), imageGap(p.linear, tag.Frame.V(), placed.Frame.V()))
		slope = proofbound.ProductUpper(4, a)
	case surfacegeom.Cylinder:
		placed, ok := moved.(surfacegeom.Cylinder)
		if !ok || tag.Radius != placed.Radius || !proofbound.FiniteVec(tag.Axis) || !proofbound.FiniteVec(placed.Axis) ||
			proofbound.DvLenAtLeast(0.5, proof.DyVec(tag.Axis)) || proofbound.DvLenAtLeast(0.5, proof.DyVec(placed.Axis)) {
			return nil
		}
		origin, placedOrigin = tag.Origin, placed.Origin
		a := imageGap(p.linear, tag.Axis, placed.Axis)
		slope = proofbound.AbsSumUpper(proofbound.ProductUpper(3, p.stretch), proofbound.ProductUpper(4, a))
	default:
		return nil
	}
	if !proofbound.FiniteVec(origin) || !proofbound.FiniteVec(placedOrigin) {
		return nil
	}
	far := proofbound.AbsSumUpper(p.reach, proofbound.DvLenUpper(proofbound.HeldDelta(origin, p.anchor)), distance)
	bound := proofbound.AbsSumUpper(
		proofbound.ProductUpper(proofbound.AbsSumUpper(1, p.stretch), distance),
		pointGap(p.linear, p.translation, origin, placedOrigin),
		proofbound.ProductUpper(slope, far),
	)
	return topo.NewPlacedSlab(moved, bound)
}
