package revolvebore

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/r3"
)

// MapTool maps an undisplaced prism into an exact frame on the Revolve axis.
// Both tool caps must coincide with the meridian's ends.
func MapTool(ctx context.Context, rp revolveplan.Payload, mer Meridian, tool prismrecord.Payload) (prismrecord.Payload, bool, error) {
	mapped, ok, err := MapAxial(ctx, rp, mer.Low, mer.High, tool)
	if err != nil || !ok || mapped.Z0 != mer.Low || mapped.Z1 != mer.High {
		return prismrecord.Payload{}, false, err
	}
	return mapped.Payload, true, nil
}

// AxialPrism is a prism in a Revolve's axial frame. The walls of a prism are named by the order of its own outer loop, and
// the mapped loop may run the other way: SourceSegment leads back to that order.
type AxialPrism struct {
	prismrecord.Payload
	// reversed says that the prism's normal runs against the axis, so that its outer loop was walked backwards.
	reversed bool
}

// SourceSegment returns the index, in the outer loop of the prism before the map, of segment i of the mapped outer loop.
func (p AxialPrism) SourceSegment(i int) int {
	if p.reversed {
		return len(p.Profile.Outer.Segments) - 1 - i
	}
	return i
}

// MapAxial maps an undisplaced prism into the exact frame whose origin is the Revolve's axis point and whose normal
// is its axis direction, so a mapped section point's distance from the origin is its distance from the axis and a
// mapped level is an axis coordinate. The frame is proven against the Revolve at the axis coordinates low and high,
// which must be distinct and exact. ok is false when the prism's normal is not the axis or a mapped value rounds.
func MapAxial(ctx context.Context, rp revolveplan.Payload, low, high float64, tool prismrecord.Payload) (AxialPrism, bool, error) {
	target, _, ok := axialFrame(rp, low, high)
	if !ok || rp.Lift().BasisRound(rp.Basis())[0] != 0 {
		return AxialPrism{}, false, nil
	}
	pa, pb := target.PlacementOperand(), tool.PlacementOperand()
	composeA, composeB := pa, pb
	if pa.Xform == pb.Xform {
		composeA.Xform, composeB.Xform = r3.Identity(), r3.Identity()
	}
	relative, err := prismplacement.Compose(composeA, composeB)
	if err != nil {
		return AxialPrism{}, false, err
	}
	if !exactRelative(pa, pb, relative) {
		return AxialPrism{}, false, nil
	}
	loop, z0, z1, ok, err := classbgeom.ReexpressAxialBoreTool(ctx, tool.Profile.Outer, relative,
		pa, pb)
	if err != nil || !ok {
		return AxialPrism{}, false, err
	}
	tool.Profile.Outer = loop
	tool.Frame, tool.Xform, tool.Z0, tool.Z1 = target.Frame, rp.Xform, z0, z1
	tool.Z0Denoted, tool.Z1Denoted = prismplacement.LevelDenotation{}, prismplacement.LevelDenotation{}
	// An exact map between two right-handed frames whose normals share a line turns the section over exactly when the normals
	// oppose, and ReexpressAxialBoreTool then walks the loop backwards.
	return AxialPrism{Payload: tool, reversed: !relative.Identity && relative.Map.Basis().EZ.Z < 0}, true, nil
}

// AxialSpan is a prism read along a Revolve's axis.
type AxialSpan struct {
	// Centre is where the axis meets the prism's section plane, exactly, in the section's own coordinates.
	Centre [2]*big.Rat
	// Z0 and Z1 are the floats nearest the axis coordinates of the prism's caps, Z0 the lower one, and Low and High are those
	// coordinates themselves. Reversed says that the prism's normal runs against the axis, so that its start cap lies at Z1.
	Z0, Z1    float64
	Low, High *big.Rat
	Reversed  bool
}

// Rounded says that a cap's axis coordinate is no float.
func (s AxialSpan) Rounded() bool {
	return proofarith.RationalFloatError(s.Low, s.Z0) != 0 || proofarith.RationalFloatError(s.High, s.Z1) != 0
}

// SpanOf reads the prism tool, whose normal must run along the Revolve's axis or against it, as MapAxial maps it. The
// section stays where it is, so a corner whose distance from the axis is no float is no miss, and neither is a cap whose axis
// coordinate rounds: the caller asks AxialSpan.Rounded. ok is false when the section's axes are not the axial frame's up to order and sign, or when a check of MapAxial fails.
func SpanOf(rp revolveplan.Payload, low, high float64, tool prismrecord.Payload) (AxialSpan, bool) {
	target, anchor, ok := axialFrame(rp, low, high)
	if !ok {
		return AxialSpan{}, false
	}
	m, ok := prismplacement.AxisMapAt(tool.PlacementOperand(), target.PlacementOperand(), anchor)
	if !ok {
		return AxialSpan{}, false
	}
	// The axis point at coordinate s lies at At[2] + s in the prism's levels, or at At[2] - s where the two directions oppose.
	level := func(z float64) *big.Rat {
		s := proofarith.FloatRat(z)
		if s == nil {
			return nil
		}
		if s.Sub(s, m.At[2]); m.Flip {
			s.Neg(s)
		}
		return s
	}
	out := AxialSpan{Centre: [2]*big.Rat{m.At[0], m.At[1]}, Low: level(tool.Z0), High: level(tool.Z1), Reversed: m.Flip}
	if m.Flip {
		out.Low, out.High = out.High, out.Low
	}
	if out.Low == nil || out.High == nil {
		return AxialSpan{}, false
	}
	out.Z0, _ = out.Low.Float64()
	out.Z1, _ = out.High.Float64()
	return out, out.Z0 < out.Z1 && proofarith.FloatRat(out.Z0) != nil && proofarith.FloatRat(out.Z1) != nil
}

// axialFrame is a prism from low to high in the frame whose origin is the float nearest the Revolve's axis point and whose
// normal is its axis direction, exactly. The directions are proven against the Revolve at both levels. The vector returned
// is the true axis point, before the placement; it is the frame's own origin where BasisRound's first number is zero.
func axialFrame(rp revolveplan.Payload, low, high float64) (prismrecord.Payload, proofarith.DyV3, bool) {
	if !(low < high) {
		return prismrecord.Payload{}, proofarith.DyV3{}, false
	}
	b := rp.Basis()
	round := rp.Lift().BasisRound(b)
	anchor, ok := rp.Lift().ExactAnchor()
	if !ok || [3]float64(round[1:]) != ([3]float64{}) {
		return prismrecord.Payload{}, proofarith.DyV3{}, false
	}
	frame, err := r3.NewFrame(b.A3, b.E0, b.E1)
	if err != nil || frame.U() != b.E0 || frame.V() != b.E1 || frame.N() != b.W {
		return prismrecord.Payload{}, proofarith.DyV3{}, false
	}
	target := prismrecord.Payload{Frame: frame, Xform: rp.Xform, Z0: low, Z1: high}
	return target, anchor, sameAxisLevels(rp, target.PlacementOperand(), low, high)
}

// sameRevolveCaps compares both cap axis points and planes denoted by the
// Revolve and target axial frame, without treating a rounded normal as exact.
func sameRevolveCaps(rp revolveplan.Payload, target prismplacement.Operand, mer Meridian) bool {
	return sameAxisLevels(rp, target, mer.Low, mer.High)
}

// sameAxisLevels is sameRevolveCaps at the axis coordinates low and high.
func sameAxisLevels(rp revolveplan.Payload, target prismplacement.Operand, low, high float64) bool {
	b := rp.Basis()
	origin, axes := exactFrame(target)
	normal := proofarith.DvCross(axes[0], axes[1])
	if proofarith.DvIsZero(normal) {
		return false
	}
	for _, level := range []float64{low, high} {
		if proofarith.FloatRat(level) == nil {
			return false
		}
		s := proofarith.MustDyOf(level)
		hostPoint := proofarith.DvTransform(rp.Xform,
			proofarith.DvAdd(proofarith.DyVec(b.A3), proofarith.DvScale(proofarith.DyVec(b.W), s)))
		targetPoint := proofarith.DvAdd(origin, proofarith.DvScale(axes[2], s))
		if !proofarith.DvEqual(hostPoint, targetPoint) {
			return false
		}
	}
	return true
}

// exactRelative checks the relative map against the two exact frame lifts.
// Four affine points establish equality over every section point and level.
func exactRelative(target, tool prismplacement.Operand, relative prismplacement.Relative) bool {
	var origin, ex, ey, ez r3.Vec
	if relative.Identity {
		shift := prismplacement.ZShift(target, tool)
		z, _ := shift.Float64()
		if proofarith.RationalFloatError(shift, z) != 0 {
			return false
		}
		origin, ex, ey, ez = r3.Vec{Z: z}, r3.Vec{X: 1}, r3.Vec{Y: 1}, r3.Vec{Z: 1}
	} else {
		origin = relative.Map.Translation()
		basis := relative.Map.Basis()
		ex, ey, ez = basis.EX, basis.EY, basis.EZ
	}
	if origin.X != 0 || origin.Y != 0 {
		return false
	}
	for _, v := range []r3.Vec{origin, ex, ey, ez} {
		if proofarith.FloatRat(v.X) == nil || proofarith.FloatRat(v.Y) == nil || proofarith.FloatRat(v.Z) == nil {
			return false
		}
	}
	toolOrigin, toolAxes := exactFrame(tool)
	targetOrigin, targetAxes := exactFrame(target)
	lift := func(p r3.Vec) proofarith.DyV3 {
		out := targetOrigin
		for i, v := range []float64{p.X, p.Y, p.Z} {
			out = proofarith.DvAdd(out, proofarith.DvScale(targetAxes[i], proofarith.MustDyOf(v)))
		}
		return out
	}
	if !proofarith.DvEqual(toolOrigin, lift(origin)) {
		return false
	}
	for i, col := range []r3.Vec{ex, ey, ez} {
		mapped := proofarith.DvSub(lift(col), targetOrigin)
		if !proofarith.DvEqual(toolAxes[i], mapped) {
			return false
		}
	}
	return true
}

func exactFrame(op prismplacement.Operand) (proofarith.DyV3, [3]proofarith.DyV3) {
	u, v := proofarith.DyVec(op.Frame.U()), proofarith.DyVec(op.Frame.V())
	axes := [3]proofarith.DyV3{u, v, proofarith.DvCross(u, v)}
	origin := proofarith.DvTransform(op.Xform, proofarith.DyVec(op.Frame.Origin()))
	translation := proofarith.DyVec(op.Xform.Translation())
	for i := range axes {
		axes[i] = proofarith.DvSub(proofarith.DvTransform(op.Xform, axes[i]), translation)
	}
	return origin, axes
}
