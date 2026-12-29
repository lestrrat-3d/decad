package box

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// CardinalBasis reports whether the three frame directions are distinct signed axes.
func CardinalBasis(u, v, n r3.Vec) bool {
	return prismplacement.CardinalBasis(u, v, n)
}

// SignedAxisTransform reports whether t is valid, has a finite translation and
// maps the three basis axes to distinct signed axes.
func SignedAxisTransform(t r3.Transform) bool {
	if !t.IsValid() || !proofbound.FiniteVec(t.Translation()) {
		return false
	}
	b := t.Basis()
	return CardinalBasis(b.EX, b.EY, b.EZ)
}

// RectangularProfile admits one complete axis-aligned recorded rectangle.
func RectangularProfile(profile momentinput.Profile) bool {
	if len(profile.Holes) != 0 || len(profile.Outer.Segments) != 4 {
		return false
	}
	var corners [4]sectionrecord.Point2
	var ends [4]sectionrecord.Point2
	for i, segment := range profile.Outer.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return false
		}
		switch {
		case line.TStart == 0 && line.TEnd == 1:
			corners[i], ends[i] = line.Start, line.End
		case line.TStart == 1 && line.TEnd == 0:
			corners[i], ends[i] = line.End, line.Start
		default:
			return false
		}
		if corners[i].U == ends[i].U && corners[i].V == ends[i].V {
			return false
		}
		if corners[i].U != ends[i].U && corners[i].V != ends[i].V {
			return false
		}
	}
	minU, maxU := corners[0].U, corners[0].U
	minV, maxV := corners[0].V, corners[0].V
	for _, p := range corners[1:] {
		minU, maxU = math.Min(minU, p.U), math.Max(maxU, p.U)
		minV, maxV = math.Min(minV, p.V), math.Max(maxV, p.V)
	}
	if minU == maxU || minV == maxV {
		return false
	}
	var seen [4]bool
	for i, p := range corners {
		if ends[i] != corners[(i+1)%4] {
			return false
		}
		if (p.U != minU && p.U != maxU) || (p.V != minV && p.V != maxV) {
			return false
		}
		corner := 0
		if p.U == maxU {
			corner += 1
		}
		if p.V == maxV {
			corner += 2
		}
		if seen[corner] {
			return false
		}
		seen[corner] = true
	}
	return true
}
