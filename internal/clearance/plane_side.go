package clearance

import (
	"github.com/lestrrat-3d/r3"
)

// A plane face and another plane face, or a straight edge, whose tilt is only rounding are neither exactly parallel nor
// provably crossing through their trims. Where one of the two lies strictly on one side of the face's plane they do not
// meet, and the distance between their trims is least on a boundary: it is affine over the part that lies wholly on one
// side, so the edge and vertex tiers hold the minimum and the pair itself contributes nothing.

// SegmentBesidePlane reports that the segment from a to b lies strictly on one side of the plane face f, farther from it
// than tol. The heights are exact.
func SegmentBesidePlane(f *CFace, a, b r3.Vec, tol float64) bool {
	return oneSide(tol, Height(a, f.O, f.N), Height(b, f.O, f.N))
}

// FaceBesidePlane reports that the whole trim of the plane face g lies strictly on one side of the plane of f, farther
// from it than tol. It reads the four corners of the square of g's plane coordinates that holds the trim; the height is
// affine there, so its ends lie at those corners.
func FaceBesidePlane(f, g *CFace, tol float64) bool {
	s := g.Region.Scale
	var heights []Dist
	for _, c := range [4][2]float64{{-s, -s}, {s, -s}, {-s, s}, {s, s}} {
		heights = append(heights, Height(g.O.Add(g.U.Scale(c[0])).Add(g.V.Scale(c[1])), f.O, f.N))
	}
	return oneSide(tol, heights...)
}

func oneSide(tol float64, heights ...Dist) bool {
	above, below := true, true
	for _, h := range heights {
		above = above && h.Lo > tol
		below = below && h.Hi < -tol
	}
	return above || below
}
