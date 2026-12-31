package facetedrecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// planeReach is where one plane cuts the rays of a point loft. A ray from the apex to the point p of the far section
// meets it at the share D/den(p) of its length, with den the plane's Denominator.
type planeReach struct {
	// lo and hi enclose the share over each wall cell, the true curve of the cell included.
	lo, hi []float64
	// off bounds how far the squares of the shares at a curve point and at the held chord's point of one parameter
	// differ, over each cell.
	off []float64
	// least and most enclose it over the whole section.
	least, most float64
	// scale is at least the growth of an area under the map from the far plane to this one along the rays.
	scale float64
}

// constantReach is a cap that cuts every ray at one share: one for the far section, zero for the apex.
func constantReach(n int, share float64) planeReach {
	r := planeReach{lo: make([]float64, n), hi: make([]float64, n), off: make([]float64, n), least: share, most: share, scale: share}
	for j := range n {
		r.lo[j], r.hi[j] = share, share
	}
	return r
}

// newPlaneReach reads plane against the rays of base. den is affine, so over a chord it lies between its values at the
// two ends, and a point within bound of the chord changes it by at most bound times the length of the normal.
func newPlaneReach(base Payload, plane *PointPlaneLimit) (planeReach, bool) {
	n := len(base.Verts) - 1
	r := planeReach{lo: make([]float64, n), hi: make([]float64, n), off: make([]float64, n), least: math.Inf(1)}
	normal := proofbound.Radius2D(proofbound.RatFloatUp(pointPlaneAbs(plane.Nx)),
		proofbound.RatFloatUp(pointPlaneAbs(plane.Ny)))
	low, high := make([]float64, n), make([]float64, n)
	for j, far := range base.Verts[1:] {
		den := plane.Denominator(base.PointSection.Apex, far)
		low[j], high[j] = proofbound.RatFloatDown(den), proofbound.RatFloatUp(den)
	}
	dUp, dDown := proofbound.RatFloatUp(plane.D), proofbound.RatFloatDown(plane.D)
	for j := range n {
		next := (j + 1) % n
		slack := proofbound.ProductUpper(normal,
			min(base.MeshBound, proofbound.AbsSumUpper(base.PointSection.SourceMatched[j], base.PointSection.Gaps.Lift)))
		near := math.Nextafter(min(low[j], low[next])-slack, math.Inf(-1))
		if !(near > 0) {
			return planeReach{}, false
		}
		r.lo[j] = max(0, math.Nextafter(dDown/proofbound.AbsSumUpper(max(high[j], high[next]), slack), 0))
		r.hi[j] = min(1, proofbound.DivUpper(dUp, near))
		// The two denominators differ by at most slack, so one share is within the factor 1 + slack/near of the other.
		grow := proofbound.AbsSumUpper(1, proofbound.DivUpper(slack, near))
		r.off[j] = proofbound.ProductUpper(proofbound.ProductUpper(r.hi[j], r.hi[j]),
			shellShareUpper(proofbound.ProductUpper(grow, grow), 1))
		r.least, r.most = min(r.least, r.lo[j]), max(r.most, r.hi[j])
	}
	// A patch at the far point p and its image at the share a subtend one solid angle. The planes lie Height and D/|n|
	// from the apex, so the image has a³·Height/(D/|n|) times the area of the patch.
	r.scale = proofbound.DivUpper(proofbound.ProductUpper(cubeUpper(r.most),
		proofbound.ProductUpper(base.PointSection.Gaps.Height, normal)), dDown)
	return r, dDown > 0
}

func cubeUpper(x float64) float64 {
	return proofbound.ProductUpper(x, proofbound.ProductUpper(x, x))
}

// slabGaps bounds, for the slab of base between two planes, how far its volume and its area lie from those of the
// slab's held mesh before the rounding of its vertices. A nil lower is the apex and a nil upper the far section.
//
// The true wall over a chord is the set of points A + s·(c(t) − A) with s between the two planes' shares at c(t), so
// its area is ½∫(hi² − lo²)·|(c − A) × c'| dt. The bracket lies between least and most over the cell, so the area lies
// between least and most times that of the whole cone over the cell, and so does the held wall's against the whole held
// triangle. The two whole areas differ by at most Gaps.Wall. That is the first bound of a cell.
//
// The second serves a cell over which the bracket w varies. With F for the true cross product and H for the held one,
// w·|F| − w'·|H| = least·(|F| − |H|) + (w − least)·(|F| − |H|) + (w − w')·|H|. The first term gives at most least times
// Gaps.Wall, the second (most − least) times Gaps.Lean, and the third off times the held triangle.
//
// The volumes differ inside the cone over Gaps.Region, between the same shares, and by what the lift sweeps.
func slabGaps(base Payload, lower, upper *PointPlaneLimit) (float64, float64, bool) {
	n := len(base.Verts) - 1
	gaps := base.PointSection.Gaps
	if len(gaps.Wall) != n || len(gaps.Lean) != n || len(base.PointSection.SourceMatched) != n {
		return 0, 0, false
	}
	bottom, top := constantReach(n, 0), constantReach(n, 1)
	var ok bool
	if lower != nil {
		if bottom, ok = newPlaneReach(base, lower); !ok {
			return 0, 0, false
		}
	}
	if upper != nil {
		if top, ok = newPlaneReach(base, upper); !ok {
			return 0, 0, false
		}
	}
	area := proofbound.ProductUpper(gaps.Region, proofbound.AbsSumUpper(bottom.scale, top.scale))
	for j := range n {
		most := shellShareUpper(proofbound.ProductUpper(top.hi[j], top.hi[j]), bottom.lo[j]*bottom.lo[j])
		least := max(0, math.Nextafter(math.Nextafter(top.lo[j]*top.lo[j], 0)-
			proofbound.ProductUpper(bottom.hi[j], bottom.hi[j]), math.Inf(-1)))
		held := proofbound.PerturbedTriangleAreaUpper(base.PointSection.Apex, base.Verts[j+1], base.Verts[(j+1)%n+1], 0)
		vary := shellShareUpper(most, least)
		area = proofbound.AbsSumUpper(area, proofbound.ProductUpper(most, gaps.Wall[j]),
			min(proofbound.ProductUpper(vary, held), proofbound.AbsSumUpper(proofbound.ProductUpper(vary, gaps.Lean[j]),
				proofbound.ProductUpper(proofbound.AbsSumUpper(bottom.off[j], top.off[j]), held))))
	}
	inner := bottom.least * bottom.least * bottom.least * (1 - 0x1p-50)
	volume := proofbound.AbsSumUpper(gaps.Swept,
		proofbound.ProductUpper(gaps.Cone, shellShareUpper(cubeUpper(top.most), inner)))
	return volume, area, !proofbound.IsNonFinite(area) && !proofbound.IsNonFinite(volume)
}

// shellShareUpper is at least outer − inner for an inner of at most one that is rounded to the nearest float.
func shellShareUpper(outer, inner float64) float64 {
	return max(0, proofbound.UpRound(outer-math.Nextafter(inner, math.Inf(-1))))
}
