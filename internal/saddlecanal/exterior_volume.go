package saddlecanal

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ExteriorVolumeAllowance is the occupied-volume error of a collar mesh. It
// adds the reference base mesh's error, a capsule sweep allowance, and the
// full volume of the box that contains the two local replacements.
type ExteriorVolumeAllowance struct {
	Base, Arm, Local, Total float64
}

// VolumeAllowance composes the occupied-volume error after the caller binds
// the true and held assemblies to their respective base/arm unions outside
// [lo, hi]. baseError encloses the base operand's symmetric difference.
// sectionError encloses the corresponding boundaries of both the source arm
// section and the held arm polygon against the nominal capsule. Both sweeps
// have the same exact levels at a distance bounded above by depth. All
// lengths are millimetres.
func (s ExteriorCollar) VolumeAllowance(lo, hi r3.Vec, depth, sectionError, baseError float64) (ExteriorVolumeAllowance, error) {
	if !proofbound.FiniteVec(lo) || !proofbound.FiniteVec(hi) ||
		!(lo.X < hi.X && lo.Y < hi.Y && lo.Z < hi.Z && depth > 0) ||
		!(baseError >= 0 && sectionError >= 0 && sectionError < s.CapsuleRadius) ||
		proofbound.IsNonFinite(depth) || proofbound.IsNonFinite(baseError) ||
		proofbound.IsNonFinite(s.CapsuleRadius) {
		return ExteriorVolumeAllowance{}, exteriorVolumeRefusal()
	}
	dx := intervaljet.Point(s.SpineEnd.X).Sub(intervaljet.Point(s.SpineStart.X))
	dz := intervaljet.Point(s.SpineEnd.Z).Sub(intervaljet.Point(s.SpineStart.Z))
	length, ok := dx.Sq().Add(dz.Sq()).Sqrt()
	if !ok || !length.FiniteOrdered() || length.Lo <= 0 {
		return ExteriorVolumeAllowance{}, exteriorVolumeRefusal()
	}
	perimeter := proofbound.ProductUpper(2, proofbound.AbsSumUpper(length.Hi,
		proofbound.ProductUpper(proofbound.RatFloatUp(proofbound.PiUpper), s.CapsuleRadius)))
	// The difference of the capsules with radii R+δ and R−δ is 2Pδ.
	section := proofbound.ProductUpper(proofbound.ProductUpper(2, perimeter), sectionError)
	arm := proofbound.ProductUpper(section, depth)
	x := intervaljet.Point(hi.X).Sub(intervaljet.Point(lo.X)).Hi
	y := intervaljet.Point(hi.Y).Sub(intervaljet.Point(lo.Y)).Hi
	z := intervaljet.Point(hi.Z).Sub(intervaljet.Point(lo.Z)).Hi
	local := proofbound.ProductUpper(proofbound.ProductUpper(x, y), z)
	total := proofbound.AbsSumUpper(baseError, arm, local)
	if proofbound.IsNonFinite(total) {
		return ExteriorVolumeAllowance{}, exteriorVolumeRefusal()
	}
	return ExteriorVolumeAllowance{Base: baseError, Arm: arm, Local: local, Total: total}, nil
}

func exteriorVolumeRefusal() error {
	return fmt.Errorf("%w: exterior collar volumes have no finite enclosure", decaderr.ErrUnsupported)
}
