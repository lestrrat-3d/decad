package revolvebore

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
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
	// Centre is where the axis meets the section plane of the prism before the map, exactly.
	Centre sectionrecord.Point2
}

// Reversed reports that the prism's normal runs against the axis, so that its start cap lies at the higher level.
func (p AxialPrism) Reversed() bool { return p.reversed }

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
	return mapAxial(ctx, rp, low, high, tool, false)
}

// MapAxialSection is MapAxial for a prism whose section origin may lie off the axis: the map then moves the section
// across the axis by an exact amount too. It maps the section's holes as well.
func MapAxialSection(ctx context.Context, rp revolveplan.Payload, low, high float64, tool prismrecord.Payload) (AxialPrism, bool, error) {
	return mapAxial(ctx, rp, low, high, tool, true)
}

func mapAxial(ctx context.Context, rp revolveplan.Payload, low, high float64, tool prismrecord.Payload, offAxis bool) (AxialPrism, bool, error) {
	if !(low < high) {
		return AxialPrism{}, false, nil
	}
	b := rp.Basis()
	if rp.Lift().BasisRound(b) != ([4]float64{}) {
		return AxialPrism{}, false, nil
	}
	frame, err := r3.NewFrame(b.A3, b.E0, b.E1)
	if err != nil {
		//nolint:nilerr // An unrepresentable frame is an admission miss.
		return AxialPrism{}, false, nil
	}
	if frame.U() != b.E0 || frame.V() != b.E1 || frame.N() != b.W {
		return AxialPrism{}, false, nil
	}
	target := prismrecord.Payload{Frame: frame, Xform: rp.Xform, Z0: low, Z1: high}
	pa, pb := target.PlacementOperand(), tool.PlacementOperand()
	if !sameAxisLevels(rp, pa, low, high) {
		return AxialPrism{}, false, nil
	}
	composeA, composeB := pa, pb
	if pa.Xform == pb.Xform {
		composeA.Xform, composeB.Xform = r3.Identity(), r3.Identity()
	}
	relative, err := prismplacement.Compose(composeA, composeB)
	if err != nil {
		return AxialPrism{}, false, err
	}
	if !exactRelative(pa, pb, relative, offAxis) {
		return AxialPrism{}, false, nil
	}
	loop, z0, z1, ok, err := classbgeom.ReexpressAxialBoreTool(ctx, tool.Profile.Outer, relative,
		pa, pb)
	if err != nil || !ok {
		return AxialPrism{}, false, err
	}
	tool.Profile.Outer = loop
	if offAxis {
		// The holes follow the outer loop under the same map; a hole that does not map exactly is a miss.
		holes := make([]sectionrecord.LoopRecord, len(tool.Profile.Holes))
		for i, hole := range tool.Profile.Holes {
			if holes[i], _, _, ok, err = classbgeom.ReexpressAxialBoreTool(ctx, hole, relative, pa, pb); err != nil || !ok {
				return AxialPrism{}, false, err
			}
		}
		tool.Profile.Holes = holes
	}
	tool.Frame, tool.Xform, tool.Z0, tool.Z1 = frame, rp.Xform, z0, z1
	tool.Z0Denoted, tool.Z1Denoted = prismplacement.LevelDenotation{}, prismplacement.LevelDenotation{}
	// An exact map between two right-handed frames whose normals share a line turns the section over exactly when the normals
	// oppose, and ReexpressAxialBoreTool then walks the loop backwards.
	reversed := !relative.Identity && relative.Map.Basis().EZ.Z < 0
	centre := sectionrecord.Point2{}
	if !relative.Identity {
		// The map's section axes are signed unit axes, so each sum here has one term that is not zero.
		t, m := relative.Map.Translation(), relative.Map.Basis()
		centre = sectionrecord.Point2{U: -(m.EX.X*t.X + m.EX.Y*t.Y), V: -(m.EY.X*t.X + m.EY.Y*t.Y)}
	}
	return AxialPrism{Payload: tool, reversed: reversed, Centre: centre}, true, nil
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
func exactRelative(target, tool prismplacement.Operand, relative prismplacement.Relative, offAxis bool) bool {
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
	if !offAxis && (origin.X != 0 || origin.Y != 0) {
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
