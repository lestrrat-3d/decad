package facetedrecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

// chargedWall reports whether g is a retained Cylinder group that states a
// nonzero wall charge (AxialDelta) beside its tag. NaN is nonzero, so such a
// group takes chargedWallTerm, which declines it.
func chargedWall(g Group) bool {
	if _, cyl := g.Surface.(surfacegeom.Cylinder); !cyl {
		return false
	}
	return g.HasAxialDelta && g.AxialDelta != 0
}

// chargedWallTerm returns the normal bound a charged Cylinder tag adds for
// facets within delta of the true patch, and whether the tag is admitted. A
// held point lies within delta_f + delta of the tag's radial line, where
// delta_f is the facets' own displacement and delta the wall charge, and the
// true radius is at least R - delta, so the true normal moves by at most
// 2(delta_f + delta)/(R - delta). That is at most 4(delta_f + delta)/R while the
// term stays below 1, which HeldNormalTerm enforces. The argument is
// 2(delta_f + delta), rounded up (agent-docs/modify-design.md Part E
// §6.1, "Publishing a charged wall").
func chargedWallTerm(surface surfacegeom.Surface, delta, axial float64) (float64, bool) {
	// A negative or non-finite charge bounds nothing: the tag is declined.
	if !(axial >= 0) || math.IsInf(axial, 0) {
		return 0, false
	}
	return HeldNormalTerm(surface, proofbound.ProductUpper(2, proofbound.AbsSumUpper(delta, axial)), 0)
}

// heldGroupTerm is the held normal term of a retained group: HeldNormalTerm at
// the facets' displacement, or chargedWallTerm for a charged Cylinder. A Cone
// that already states the trivial normal bound 2 keeps it: no displacement can
// turn a unit normal further.
func heldGroupTerm(g Group, delta, rhoLower float64) (float64, bool) {
	if chargedWall(g) {
		return chargedWallTerm(g.Surface, delta, g.AxialDelta)
	}
	if _, cone := g.Surface.(surfacegeom.Cone); cone && g.NormalBound >= 2 {
		return 2, true
	}
	return HeldNormalTerm(g.Surface, delta, rhoLower)
}

// KeepLevelCharges takes the cap record off each group that states a level
// displacement above zero, so that ScaleImage scales the displacement with the
// body instead of dropping it with the record.
func KeepLevelCharges(groups []Group) {
	for i := range groups {
		if groups[i].HasAxialDelta && groups[i].AxialDelta != 0 {
			groups[i].CapRecord = nil
		}
	}
}

// scaleDisplacement carries a retained group's stated displacement through a
// similarity of scale s whose tag ScaleTag moved. A displacement stated with no
// record (a Cylinder, or a Plane with no CapRecord) scales by |s|, rounded up;
// one stated against a record drops with the record.
func scaleDisplacement(g *Group, s float64) {
	// An extent bound is relative to the tag over the face's own extent, which
	// the scale does not keep as stated: it drops and the departed tag stays.
	g.ExtentDelta = 0
	if g.HasAxialDelta && g.CapRecord == nil {
		g.AxialDelta = proofbound.ProductUpper(math.Abs(s), g.AxialDelta)
		return
	}
	g.CapRecord, g.AxialDelta, g.HasAxialDelta, g.ViewCharge = nil, 0, false, false
}

// Publishes reports whether AssembleBody gives a face of g the surface g holds, where the face's facets lie within
// delta of it. A Cone is read with no radius to spare, so it may report false for one AssembleBody does publish.
func Publishes(g Group, delta float64) bool {
	if g.Surface == nil {
		return false
	}
	if g.Retained {
		if _, ok := heldGroupTerm(g, delta, 0); ok {
			return true
		}
	}
	return g.Structural
}
