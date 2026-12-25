package topobuild

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// FlatEnd is the topo.NormalRecord of a flat end whose tag is a plane through three held corners
// (PlaneFromTriangle). Their rounding turns that plane away from the one the record puts the end in, and far from the
// origin by much more than the tag's own arithmetic. U and V enclose two directions of the recorded plane.
type FlatEnd struct {
	U, V proofbound.IvVec3
	Tag  surfacegeom.Plane
}

// Charge is how far the tag's normal is from that of the recorded plane, taken on the tag's side.
func (e FlatEnd) Charge() topo.NormalCharge {
	normal := proofbound.IvVec3Cross(e.U, e.V)
	held := e.Tag.Frame.N()
	if h, ok := proofbound.IvVec3Of(held); ok && proofbound.IvVec3Dot(normal, h).Hi.Sign() < 0 {
		normal = proofbound.IvVec3Cross(e.V, e.U)
	}
	turn, st := surfacenormal.EnclosedAllow(normal, held)
	own, ownSt := surfacenormal.PlaneAllow(e.Tag.Frame, held)
	if st != surfacenormal.Proven || ownSt != surfacenormal.Proven {
		return topo.NormalCharge{Turn: 2} // no two unit vectors are farther apart
	}
	return topo.NormalCharge{Turn: proofbound.AbsSumUpper(turn, own)}
}

// PlacedFlatEnd is the record of the end with the given tag that lies in the plane of frame under xform, each held number
// read as it stands. It is nil where a number is not finite, and the end is then judged by its tag alone.
func PlacedFlatEnd(frame r3.Frame, xform r3.Transform, tag surfacegeom.Plane) topo.NormalRecord {
	b := xform.Basis()
	var cols [3]proofbound.IvVec3
	for i, c := range [3]r3.Vec{b.EX, b.EY, b.EZ} {
		var ok bool
		if cols[i], ok = proofbound.IvVec3Of(c); !ok {
			return nil
		}
	}
	var dirs [2]proofbound.IvVec3
	for i, d := range [2]r3.Vec{frame.U(), frame.V()} {
		at, ok := proofbound.IvVec3Of(d)
		if !ok {
			return nil
		}
		dirs[i] = proofbound.IvVec3Add3(proofbound.IvVec3Mul(cols[0], at[0]), proofbound.IvVec3Mul(cols[1], at[1]), proofbound.IvVec3Mul(cols[2], at[2]))
	}
	return FlatEnd{U: dirs[0], V: dirs[1], Tag: tag}
}
