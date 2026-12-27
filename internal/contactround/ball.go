package contactround

import (
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// BallRadius is the radius of b, where b is one complete ball: a full turn of a half disc about its own diameter, which
// lies along either sketch direction. SphereRecord, which contact and distance read, admits only the side of the axis the
// revolve resolver puts a section on; a ball's mass properties depend on neither.
func BallRadius(b *topo.Body) (proofarith.Dyadic, bool) {
	rp, arc, ok := turnedHalfDisc(b)
	if !ok {
		return proofarith.Dyadic{}, false
	}
	start, middle, end := arc.Start.U, arc.Center.U, arc.End.U
	off := [4]float64{arc.Start.V, arc.Center.V, arc.End.V, rp.Ax.AV}
	along, across := rp.Ax.DU, rp.Ax.DV
	if across != 0 {
		start, middle, end = arc.Start.V, arc.Center.V, arc.End.V
		off = [4]float64{arc.Start.U, arc.Center.U, arc.End.U, rp.Ax.AU}
		along, across = across, along
	}
	if across != 0 || along != 1 && along != -1 || off[0] != off[1] || off[2] != off[1] || off[3] != off[1] || start == middle {
		return proofarith.Dyadic{}, false
	}
	radius := proofarith.DySubScalar(proofarith.MustDyOf(start), proofarith.MustDyOf(middle))
	other := proofarith.DySubScalar(proofarith.MustDyOf(middle), proofarith.MustDyOf(end))
	if proofarith.DyCmp(radius, other) != 0 {
		return proofarith.Dyadic{}, false
	}
	_, ok = oneSphereFace(b)
	return proofarith.DyAbs(radius), ok
}
