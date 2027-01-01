package contactround

import (
	pairbox "github.com/lestrrat-3d/decad/internal/pair/box"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// AxisPoints are the points of a turned solid that its record states exactly: the ends of the meridian's whole lines
// that lie on the axis. A turn leaves such a point where it is, so it belongs to the solid whatever the sweep is. It is
// empty where the frame, the axis or the placement is not exact.
func AxisPoints(b *topo.Body) []proofarith.DyV3 {
	rp, ok := b.Payload.(revolveplan.Payload)
	if !ok || !b.Solid || b.Kind != topo.BodySolid || rp.SurfaceResult ||
		rp.OutlineDelta() != 0 || rp.SectionDelta != 0 || rp.BlendDelta != 0 || rp.ArcShift != 0 ||
		!proofbound.FiniteVec(rp.Frame.Origin()) || !proofbound.FiniteVec(rp.OriginRest) ||
		!pairbox.CardinalBasis(rp.Frame.U(), rp.Frame.V(), rp.Frame.N()) || !pairbox.SignedAxisTransform(rp.Xform) {
		return nil
	}
	_, across, ok := rp.Ax.Recorded()
	if !ok {
		return nil
	}
	level := across(sectionrecord.Point2{U: rp.Ax.AU, V: rp.Ax.AV})
	origin := proofarith.DvAdd(proofarith.DyVec(rp.Frame.Origin()), proofarith.DyVec(rp.OriginRest))
	var points []proofarith.DyV3
	add := func(p sectionrecord.Point2) {
		u, okU := proofarith.DyOf(p.U)
		v, okV := proofarith.DyOf(p.V)
		if !okU || !okV || across(p) != level {
			return
		}
		local := proofarith.DvAdd(origin, proofarith.DvAdd(proofarith.DvScale(proofarith.DyVec(rp.Frame.U()), u),
			proofarith.DvScale(proofarith.DyVec(rp.Frame.V()), v)))
		points = append(points, proofarith.DvTransform(rp.Xform, local))
	}
	for _, segment := range rp.Profile.Outer.Segments {
		if line, ok := segment.(sectionrecord.LineSeg); ok && line.TStart == 0 && line.TEnd == 1 {
			add(line.Start)
			add(line.End)
		}
	}
	return points
}
