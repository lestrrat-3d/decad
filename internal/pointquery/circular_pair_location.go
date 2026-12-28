package pointquery

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// LocateCircularPrismPair tries the two exact rods of a rounded prism before
// reading its displaced outline. A common seam can still need the outline,
// so an undecided answer leaves the usual reading to the caller.
func LocateCircularPrismPair(ctx context.Context, p r3.Vec, n *topo.Body, src History) (Location, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	kind, parts, ok, err := boolchain.RecordedOperands(budget, src, n)
	if err != nil || !ok || len(parts) != 2 || (kind != meshbool.OpUnion && kind != meshbool.OpIntersect) {
		return Undecided, false, err
	}
	var locations [2]Location
	for i, part := range parts {
		pp, ok := part.ReadPayload().(prismrecord.Payload)
		if !ok || pp.SectionDelta != 0 || pp.SurfaceResult || pp.Rounded != nil || pp.InsetBlend || pp.BlendKind != "" ||
			len(pp.BlendSegs) != 0 || prismrecord.HasInset(pp) || len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 {
			return Undecided, false, nil
		}
		c, ok := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
		if !ok || !c.CCW || c.TStart != 0 || c.TEnd != 1 {
			return Undecided, false, nil
		}
		locations[i] = uprightCircleLocation(pp, c, p)
	}
	w := historyWalk{budget: budget, p: pointAt(p), src: src}
	for i, at := range locations {
		if at == Undecided {
			at, err = w.locate(ctx, parts[i])
			if err != nil {
				return Undecided, false, err
			}
			locations[i] = at
		}
		if kind == meshbool.OpUnion && at == Inside || kind == meshbool.OpIntersect && at == Outside {
			return at, true, nil
		}
	}
	at := meet(locations[0], locations[1])
	if kind == meshbool.OpUnion {
		at = join(locations[0], locations[1])
	}
	return at, at != Undecided, nil
}

// uprightCircleLocation reads strict signs before preparing the general prism
// map and region. Places with an uncertain sign use the existing exact reader.
func uprightCircleLocation(pp prismrecord.Payload, c sectionrecord.CircleSeg, p r3.Vec) Location {
	f := pp.Frame
	if pp.Xform != r3.Identity() || f.U() != (r3.Vec{X: 1}) || f.V() != (r3.Vec{Y: 1}) || f.N() != (r3.Vec{Z: 1}) ||
		c.Radius.Unit() != units.Millimeter || c.Radius.Mag() <= 0 {
		return Undecided
	}
	z0, z1 := pp.DenotedZ0(), pp.DenotedZ1()
	if z0 == nil || z1 == nil || z0.Cmp(z1) >= 0 {
		return Undecided
	}
	point := intervaljet.Point
	o := f.Origin()
	x := point(p.X).Sub(point(o.X)).Sub(point(c.Center.U))
	y := point(p.Y).Sub(point(o.Y)).Sub(point(c.Center.V))
	z := point(p.Z).Sub(point(o.Z))
	lower, upper := z.Sub(nearRat(z0)), z.Sub(nearRat(z1))
	side := x.Sq().Add(y.Sq()).Sub(point(c.Radius.Mag()).Sq())
	if !side.FiniteOrdered() || !lower.FiniteOrdered() || !upper.FiniteOrdered() {
		return Undecided
	}
	if lower.Hi < 0 || upper.Lo > 0 || side.Lo > 0 {
		return Outside
	}
	if lower.Lo > 0 && upper.Hi < 0 && side.Hi < 0 {
		return Inside
	}
	return Undecided
}
