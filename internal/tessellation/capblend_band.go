package tessellation

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/r3"
)

// CapBlendBandInput records one band's shared ring indices and proof terms.
type CapBlendBandInput struct {
	Loop                        int
	Start                       bool
	Walks                       []survey2d.SideWalk
	Joins                       []CapBlendJoin
	Count, ArcCount             []int
	SideStart, CapWallStart     []int
	CapArcStart                 []int
	SideV, CapV                 []int
	SideSag, CapSag, CapRadius  []float64
	ArcSag, LocusGap            []float64
	D, Delta, LevelDelta, Axial float64
	// Amounts, when non-nil, is each walk's own in-plane setback in place of
	// D: a subset draft's kept wall reads zero (agent-docs/modify-design.md Part D §10.2).
	Amounts []float64
	// MatchedGap and Miter are CapBlendChords', nil for a band that takes
	// neither (agent-docs/tessellation-reach-design.md §7.2).
	MatchedGap []float64
	Miter      []bool
	// CapBound is each cap sample's station gap, DDelta the setback's
	// conversion rounding and Motion the largest distance from a held vertex to
	// its point of the ideal polyhedron; MiterArea, when non-nil, gathers the
	// slice area a genuine miter's wall adds.
	CapBound       []proofbound.WalkEndBound
	DDelta, Motion float64
	MiterArea      *float64
}

// CapBlendBandPatch is the numeric part of the built patch with one role.
type CapBlendBandPatch struct {
	Circular   bool
	SideRadius float64
	CapRadius  float64
	Skew       float64
	// SkewArea bounds the area between the ruled patch and the frustum sector
	// at its cap window, over any part of them (capband.SkewAreaAllow).
	SkewArea  float64
	AreaAllow float64
	// Area and AreaBound are the built face's own area and its error bound.
	Area, AreaBound float64
}

// CapBlendBandMesh lets the tessellator append facets in the root mesh's
// existing order while retaining its face attribution and area accumulator.
type CapBlendBandMesh[F comparable] interface {
	AddTriangle([3]int, F)
	Vertices() []r3.Vec
	Triangles() [][3]int
	Bump(F, float64)
	AddAreaSlack(float64, float64)
}

// EmitCapBlendBand writes apex fans first, then one fixed-diagonal strip per
// wall. Patch returns the built face and its proof inputs by patch index.
func EmitCapBlendBand[F comparable](budget *proofbound.WorkBudget, mesh CapBlendBandMesh[F],
	in CapBlendBandInput, patch func(int) (F, CapBlendBandPatch, error),
) error {
	n := len(in.Walks)
	if in.Amounts != nil && len(in.Amounts) != n {
		return fmt.Errorf(`%w: %d setbacks for the %d walks of loop %d`, decaderr.ErrDegenerate, len(in.Amounts), n, in.Loop)
	}
	apexIdx := map[int]int{}
	next := 0
	for i := range n {
		if in.Joins != nil && in.Joins[i].Arc {
			apexIdx[i] = next
			next++
		}
	}

	for i := range n {
		p, isApex := apexIdx[i]
		if !isApex {
			continue
		}
		if err := budget.Step(); err != nil {
			return err
		}
		face, g, err := patch(p)
		if err != nil {
			return err
		}
		if !g.Circular || g.SideRadius != 0 {
			return fmt.Errorf(`%w: patch %d of the chamfer band on loop %d is not the apex patch its corner states`, decaderr.ErrDegenerate, p, in.Loop)
		}
		apex := in.SideV[in.SideStart[i]]
		base := in.CapArcStart[i]
		count := in.ArcCount[i]
		for k := range count {
			a := in.CapV[base+k]
			bIndex := base + k + 1
			if k == count-1 {
				bIndex = in.CapWallStart[i]
			}
			b := in.CapV[bIndex]
			if in.Start {
				mesh.AddTriangle([3]int{a, b, apex}, face)
			} else {
				mesh.AddTriangle([3]int{apex, b, a}, face)
			}
		}
		mesh.Bump(face, proofbound.AbsSumUpper(in.ArcSag[i], in.Delta, in.LevelDelta, in.Axial))
		old := capBlendPatchFacetAllow(mesh.Vertices(), mesh.Triangles(), count, in.ArcSag[i])
		mesh.AddAreaSlack(g.AreaAllow, inscribedBandAllow(mesh.Vertices(), mesh.Triangles(), len(mesh.Triangles())-count, g,
			proofbound.AbsSumUpper(in.Delta, in.LevelDelta), old))
	}

	for i, w := range in.Walks {
		if err := budget.Step(); err != nil {
			return err
		}
		face, g, err := patch(next + i)
		if err != nil {
			return err
		}
		if g.Circular != w.IsCircular() {
			return fmt.Errorf(`%w: patch %d of the chamfer band on loop %d does not state the geometry of the wall it descends from`, decaderr.ErrDegenerate, next+i, in.Loop)
		}
		count := in.Count[i]
		// offset bounds how far a held cell lies from its ruled patch. twist bounds the
		// same distance more widely, and the area charge reads it alone.
		sagitta, offset, twist := 0.0, 0.0, 0.0
		if w.IsCircular() {
			sagitta = math.Max(in.SideSag[i], in.CapSag[i])
			if g.Skew > 0 {
				// A cell whose windows differ by rounding alone is flat to
				// rounding. The start value lets the float test decide it.
				offset = sagitta * 0x1p-30
			}
		}
		first := len(mesh.Triangles())
		for k := range count {
			s0 := in.SideStart[i] + k
			s1 := in.SideStart[i] + k + 1
			c0 := in.CapWallStart[i] + k
			c1 := in.CapWallStart[i] + k + 1
			if k == count-1 {
				s1 = in.SideStart[(i+1)%n]
				c1 = CapBlendNextCapSample(in.CapArcStart, in.CapWallStart, (i+1)%n)
			}
			lo0, lo1, hi0, hi1 := in.CapV[c0], in.CapV[c1], in.SideV[s0], in.SideV[s1]
			if !in.Start {
				lo0, lo1, hi0, hi1 = in.SideV[s0], in.SideV[s1], in.CapV[c0], in.CapV[c1]
			}
			mesh.AddTriangle([3]int{lo0, lo1, hi1}, face)
			mesh.AddTriangle([3]int{lo0, hi1, hi0}, face)
			if g.Circular && g.Skew > 0 {
				verts := mesh.Vertices()
				side0, side1 := verts[in.SideV[s0]], verts[in.SideV[s1]]
				cap0, cap1 := verts[in.CapV[c0]], verts[in.CapV[c1]]
				offset = math.Max(offset, proofbound.CellOffsetUpper(offset, side0, side1, cap0, cap1))
				twist = math.Max(twist, proofbound.CellTwistOffsetUpper(side0, side1, cap0, cap1))
			}
		}
		if proofbound.IsNonFinite(g.Skew) {
			return fmt.Errorf(`%w: a chamfer band patch states no bound on how far its two directrix windows differ`, decaderr.ErrUnsupported)
		}
		locus := 0.0
		radiusRound := 0.0
		if in.Joins != nil {
			locus = math.Max(in.cornerGap(i), in.cornerGap((i+1)%n))
		}
		if w.IsCircular() {
			inside := 1.0
			if w.Th1 < w.Th0 {
				inside = -1
			}
			d := in.D
			if in.Amounts != nil {
				d = in.Amounts[i]
			}
			radiusRound = proofarith.AddRoundError(w.Radius, -inside*d, in.CapRadius[i])
		}
		skewGap := proofbound.ProductUpper(g.CapRadius, g.Skew)
		// slide is what the ruled windows' difference and the corners' straight
		// rulings leave between the patch and the denoted surface.
		slide := proofbound.AbsSumUpper(skewGap, locus)
		if w.IsCircular() && in.MatchedGap != nil {
			gap := math.Max(in.MatchedGap[i], in.MatchedGap[(i+1)%n])
			if !proofbound.IsNonFinite(gap) {
				deficit := skewDeficit(g)
				slide = math.Min(slide, proofbound.AbsSumUpper(gap, deficit, deficit))
			}
		}
		mesh.Bump(face, proofbound.AbsSumUpper(proofbound.AbsSumUpper(math.Min(offset, twist), sagitta, slide, radiusRound),
			in.Delta, in.LevelDelta, in.Axial))
		if in.MiterArea != nil && w.IsCircular() && in.Miter != nil && (in.Miter[i] || in.Miter[(i+1)%n]) {
			*in.MiterArea = proofbound.AbsSumUpper(*in.MiterArea, miterSliceArea(in, i, g, twist, radiusRound))
		}
		patchDelta := proofbound.AbsSumUpper(twist, sagitta, skewGap, locus, radiusRound)
		allow := capBlendFacetAllow(mesh.Vertices(), mesh.Triangles(), first, patchDelta)
		// Each cell's corners lie near an inscribed trapezoid at the cap window
		// (inscribedBandAllow): the side corners move by the skew's chord. A
		// miter locus trims the patch along a curve that this does not cover.
		if w.IsCircular() && locus == 0 {
			round := proofbound.AbsSumUpper(radiusRound, in.Delta, in.LevelDelta,
				proofbound.ProductUpper(g.SideRadius, g.Skew))
			allow = inscribedBandAllow(mesh.Vertices(), mesh.Triangles(), first, g, round, allow)
		}
		mesh.AddAreaSlack(g.AreaAllow, allow)
	}
	return nil
}

// inscribedBandAllow is the area allowance of one circular patch whose cells,
// tris[first:], lie within round of trapezoids joining two coaxial arcs over one
// angular window: the smaller of old and the whole patch's area deficit, plus
// that displacement, plus g.SkewArea, the ruled patch's distance in area from
// the cone sector over that window.
//
// Such a cell is a trapezoid with parallel chords, or a triangle at a cone's
// apex, inscribed in the cone. Mapping each chord onto its arc at equal
// fractions and each rule onto the generator never shrinks area: a chord is
// shorter than its arc and the trapezoid's height is at most the slant. So
// every part of the patch is at least as large as the facets under it, and the
// difference on any part a Boolean keeps is at most that of the whole patch
// (agent-docs/tessellation-reach-design.md §7, "Area of an inscribed band").
func inscribedBandAllow(verts []r3.Vec, tris [][3]int, first int, g CapBlendBandPatch, round, old float64) float64 {
	if first < 0 || first >= len(tris) {
		return old
	}
	// The corners' rounding counts twice: once off the inscribed cells for the
	// whole patch's deficit, and once for the part that is kept.
	moved := capBlendFacetAllow(verts, tris, first, round)
	deficit := FilletMeshAreaDeficit(verts, tris[first:], g.Area, g.AreaBound)
	return math.Min(old, proofbound.AbsSumUpper(deficit, moved, moved, g.SkewArea))
}

func capBlendFacetAllow(verts []r3.Vec, tris [][3]int, first int, delta float64) float64 {
	if delta <= 0 {
		return 0
	}
	total := 0.0
	for _, tri := range tris[first:] {
		a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
		total = proofbound.AbsSumUpper(total, proofbound.PerturbedTriangleAreaAllow(a, b, c, delta))
	}
	return total
}

func capBlendPatchFacetAllow(verts []r3.Vec, tris [][3]int, count int, delta float64) float64 {
	if count <= 0 || count > len(tris) {
		return 0
	}
	return capBlendFacetAllow(verts, tris, len(tris)-count, delta)
}

// cornerGap is corner i's ruling-versus-locus gap: the smaller of the ellipse
// bound and the level-matched one.
func (in CapBlendBandInput) cornerGap(i int) float64 {
	if in.MatchedGap == nil {
		return in.LocusGap[i]
	}
	return math.Min(in.LocusGap[i], in.MatchedGap[i])
}

// skewDeficit bounds how far inside its circle a level of the surface ruled
// between two arcs sits, when their windows differ by at most g.Skew at matched
// fractions: ((1−s)R + sR′)² − |(1−s)R·u + sR′·v|² = 2s(1−s)RR′(1−cos σ), so
// the deficit is at most max(R, R′)·σ²/4.
func skewDeficit(g CapBlendBandPatch) float64 {
	radius := math.Max(g.SideRadius, g.CapRadius)
	return proofbound.ProductUpper(0.25, proofbound.ProductUpper(radius, proofbound.ProductUpper(g.Skew, g.Skew)))
}

// miterSliceArea bounds, at every level of the band, the area between the
// section of the ideal polyhedron and the denoted section along circular walk i,
// one of whose ends is a genuine miter (agent-docs/tessellation-reach-design.md
// §7.2). Each of the n cells cuts the level in two segments through its
// diagonal, which lie within twist of the one chord joining the cell's rulings;
// that chord spans at most the side step plus the skew, and its ends lie within
// eta of the level's circle.
func miterSliceArea(in CapBlendBandInput, i int, g CapBlendBandPatch, twist, radiusRound float64) float64 {
	n := len(in.Walks)
	gapStart, gapEnd := in.MatchedGap[i], in.MatchedGap[(i+1)%n]
	if proofbound.IsNonFinite(proofbound.AbsSumUpper(gapStart, gapEnd)) {
		return math.Inf(1)
	}
	w := in.Walks[i]
	count := in.Count[i]
	station := 0.0
	for k := range count {
		station = math.Max(station, proofbound.WalkEndBoundAllow(in.CapBound[in.CapWallStart[i]+k]))
	}
	eta := proofbound.AbsSumUpper(skewDeficit(g), station, in.DDelta, in.Delta, radiusRound)
	radius := math.Max(g.SideRadius, g.CapRadius)
	step := proofbound.AbsSumUpper(proofbound.UpRound(proofbound.UpRound(math.Abs(w.Th1-w.Th0))/float64(count)), g.Skew)
	chord := proofbound.AbsSumUpper(proofbound.ProductUpper(radius, step), eta, eta)
	length := proofbound.ProductUpper(float64(count), chord)
	// The diagonal, then the chord against its arc: eta off it, and its segment.
	near := proofbound.ProductUpper(length, proofbound.AbsSumUpper(twist, in.Motion, in.Motion, eta))
	segment := proofbound.ProductUpper(float64(count),
		proofbound.ProductUpper(proofbound.ProductUpper(radius, radius), proofbound.ProductUpper(step, proofbound.ProductUpper(step, step))))
	area := proofbound.AbsSumUpper(near, proofbound.UpRound(segment/12))
	// The corner's sliver between the ruling, the locus and the circle.
	for _, c := range []struct {
		miter bool
		gap   float64
	}{{in.Miter[i], gapStart}, {in.Miter[(i+1)%n], gapEnd}} {
		if !c.miter {
			continue
		}
		side := proofbound.AbsSumUpper(c.gap, eta, eta)
		area = proofbound.AbsSumUpper(area, proofbound.ProductUpper(side, side))
	}
	return area
}
