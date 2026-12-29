package topo

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
)

// TruePlane states where the plane a face really has lies, for a retained Plane tag whose own frame may be rounded
// (agent-docs/faceted-source-retention-design.md §3.7). The face's true piece lies in the tag's plane exactly, or in the
// plane through one point of each of three balls: the recorded corners of the operand face and their bounds. Either way it
// is one plane. NoTruePlane is the third answer: nothing proves that the parts of the face share one.
//
// A plane it states belongs to the tag it was stated for and says nothing about any other surface. No method changes it, so any number of
// groups and faces may hold one TruePlane.
type TruePlane struct {
	tag surfacegeom.Plane
	// through is nil when the tag's plane is the true one.
	through *[3]TrueCorner
	// drawn is the exact plane beside through, nil where no record gives it.
	drawn *DrawnPlane
}

// TrueCorner is a held point and the distance within which a point of the true plane lies.
type TrueCorner struct {
	At    r3.Vec
	Bound float64
}

// ExactTruePlane states that the plane of tag is the true one.
func ExactTruePlane(tag surfacegeom.Plane) *TruePlane { return &TruePlane{tag: tag} }

// TruePlaneThrough states that the true plane tag stands for passes through a point of each corner's ball.
func TruePlaneThrough(tag surfacegeom.Plane, corners [3]TrueCorner) *TruePlane {
	return &TruePlane{tag: tag, through: &corners}
}

// nowhere holds the corners of a true plane nothing is known of. It is never written.
var nowhere = [3]TrueCorner{{Bound: math.Inf(1)}, {Bound: math.Inf(1)}, {Bound: math.Inf(1)}}

// NoTruePlane states that the parts of the face are not proven to share one true plane, so that neither tag nor the face's own
// corners speak for it: the face is merged from several, or its boundary follows another surface beside a seated
// Revolve. Its corners have infinite bounds, so every reader refuses it. No move, scale or lost tag changes that, so it holds for
// the face whatever tag the face has: readers ask Unproven before Names.
func NoTruePlane(tag surfacegeom.Plane) *TruePlane { return &TruePlane{tag: tag, through: &nowhere} }

// Names reports whether p was stated for the surface s. A nil p names nothing.
func (p *TruePlane) Names(s surfacegeom.Surface) bool {
	tag, ok := s.(surfacegeom.Plane)
	return ok && p != nil && p.tag == tag
}

// Exact reports whether p states that its tag's plane is the true one.
func (p *TruePlane) Exact() bool { return p != nil && p.through == nil }

// Unproven reports whether p is a NoTruePlane.
func (p *TruePlane) Unproven() bool { return p != nil && p.through == &nowhere }

// Untagged is what is left of p for a face that lost the tag p was stated for: p itself when it is a NoTruePlane, and nothing
// otherwise.
func (p *TruePlane) Untagged() *TruePlane {
	if p.Unproven() {
		return p
	}
	return nil
}

// Corners returns the three corners the true plane passes by, and false for a nil or exact p.
func (p *TruePlane) Corners() ([3]TrueCorner, bool) {
	if p == nil || p.through == nil {
		return [3]TrueCorner{}, false
	}
	return *p.through, true
}
