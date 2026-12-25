package coilshell

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// endRecord is the topo.NormalRecord of a coil's flat end. The end's tag is a plane through three held corners, which
// their rounding turns away from the half-plane about the axis that the record puts the end in.
type endRecord struct {
	world World
	axis  coil.Axis
	turns *big.Rat // the turn the end stands at
	tilt  *big.Rat // the sense the coil turns in, against the plane's normal
	tag   surfacegeom.Plane
}

// newEndRecord is the record of the end of rec's coil that carries tag: the far one, or the one at the profile.
func newEndRecord(rec Record, tag surfacegeom.Plane, far bool) endRecord {
	turns := new(big.Rat)
	if far {
		turns = rec.Turns
	}
	return endRecord{world: rec.World, axis: rec.Axis, turns: turns, tilt: big.NewRat(int64(rec.Sigma*rec.Axis.Side), 1), tag: tag}
}

// Charge is how far the tag's normal is from that of the recorded end. The end is spanned by the axis and by the radial
// direction at its turn, cos*e_r + tilt*sin*N (RimCircles), and the lift carries both.
func (r endRecord) Charge() topo.NormalCharge {
	zero := coil.Point(new(big.Rat))
	sin, cos := coil.TurnSinCos(r.turns)
	u, v := r.axis.Radial()
	along := r.world.Vector(r.axis.DU, r.axis.DV, zero)
	radial := r.world.Vector(proofbound.IntervalMul(cos, u), proofbound.IntervalMul(cos, v), proofbound.IntervalScale(sin, r.tilt))
	return topobuild.FlatEnd{U: along, V: radial, Tag: r.tag}.Charge()
}
