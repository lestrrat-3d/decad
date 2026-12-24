package topo

import (
	"math"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// MeshPlaneSlab bounds the normal distance of an exact mesh face and its
// Boolean fragments to Frame. It does not identify an analytic surface.
type MeshPlaneSlab struct {
	frame r3.Frame
	// span holds the two other corners of the triangle whose first corner is
	// the frame's origin, and diameter reaches across the mesh.
	span     [2]r3.Vec
	diameter float64
	// memo follows from the fields above alone, so the body digest leaves it
	// out.
	memo meshPlaneMemo
}

type meshPlaneMemo struct {
	once     sync.Once
	distance float64
}

// NewMeshPlaneSlab is the slab of the plane through a, b and c, for a mesh no
// wider than diameter, or nil when the corners span no frame or the bound is
// not finite. The exact sine is left to the first Distance call: a Boolean asks
// only for the facets near its contacts. The corners MUST NOT lie on one line.
func NewMeshPlaneSlab(a, b, c r3.Vec, diameter float64) *MeshPlaneSlab {
	frame, err := r3.NewFrame(a, b.Sub(a), c.Sub(a))
	if err != nil {
		return nil
	}
	slab := &MeshPlaneSlab{frame: frame, span: [2]r3.Vec{b, c}, diameter: diameter}
	// The sine is at most 1, so only a diameter near the largest float can
	// give a bound that is not finite.
	if !(diameter >= 0 && diameter <= 0x1p1000) && proofbound.IsNonFinite(slab.Distance()) {
		return nil
	}
	return slab
}

// Frame is the plane the slab lies about.
func (s *MeshPlaneSlab) Frame() r3.Frame { return s.frame }

// Distance bounds the normal distance to Frame, worked out on the first call:
// the diameter times the sine of the angle between the triangle's plane and
// the frame, rounded up. It is +Inf when nothing is proven.
func (s *MeshPlaneSlab) Distance() float64 {
	s.memo.once.Do(func() { s.memo.distance = s.prove() })
	return s.memo.distance
}

func (s *MeshPlaneSlab) prove() float64 {
	origin := proof.DyVec(s.frame.Origin())
	source := proof.DvCross(proof.DvSub(proof.DyVec(s.span[0]), origin), proof.DvSub(proof.DyVec(s.span[1]), origin))
	tag := proof.DvCross(proof.DyVec(s.frame.U()), proof.DyVec(s.frame.V()))
	den := proof.DyMul(proof.DvDot(source, source), proof.DvDot(tag, tag))
	if den.IsZero() {
		return math.Inf(1)
	}
	cross := proof.DvCross(source, tag)
	sine := proofbound.RatSqrtUp(new(big.Rat).Quo(proof.DvDot(cross, cross).Rat(), den.Rat()))
	distance := proofbound.ProductUpper(s.diameter, sine)
	if !(distance >= 0) {
		return math.Inf(1)
	}
	return distance
}

// SetMeshPlaneSlab binds a finite positional proof to this particular face.
// A builder copying a Face by value cannot accidentally claim its source plane.
func (f *Face) SetMeshPlaneSlab(slab *MeshPlaneSlab) {
	f.meshSlab = slab
	if slab != nil {
		f.meshSlabOwner = f
	} else {
		f.meshSlabOwner = nil
	}
}

// MeshPlaneSlab returns only a proof bound to this face at construction.
func (f *Face) MeshPlaneSlab() *MeshPlaneSlab {
	if f == nil || f.meshSlabOwner != f {
		return nil
	}
	return f.meshSlab
}
