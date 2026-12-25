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
// origin by much more than the tag's own arithmetic. U and V enclose two directions of the recorded plane, and Out a
// direction that leaves the solid through it. Out need not be the normal: it only says which of the plane's two
// normals is the outward one, so the held corners never choose it.
type FlatEnd struct {
	U, V, Out proofbound.IvVec3
	Tag       surfacegeom.Plane
}

// Charge is how far the tag's normal is from the recorded plane's outward normal. Where Out does not tell the two
// normals apart it is 2, since no two unit vectors are farther apart.
func (e FlatEnd) Charge() topo.NormalCharge {
	normal := proofbound.IvVec3Cross(e.U, e.V)
	switch side := proofbound.IvVec3Dot(normal, e.Out); {
	case side.Lo.Sign() > 0:
	case side.Hi.Sign() < 0:
		normal = proofbound.IvVec3Cross(e.V, e.U)
	default:
		return topo.NormalCharge{Turn: 2}
	}
	held := e.Tag.Frame.N()
	turn, st := surfacenormal.EnclosedAllow(normal, held)
	own, ownSt := surfacenormal.PlaneAllow(e.Tag.Frame, held)
	if st != surfacenormal.Proven || ownSt != surfacenormal.Proven {
		return topo.NormalCharge{Turn: 2}
	}
	return topo.NormalCharge{Turn: min(2, proofbound.AbsSumUpper(turn, own))}
}

// FrameLift encloses the point of frame's plane at (u, v), each held number read as it stands. It reports false where one
// is not finite.
func FrameLift(frame r3.Frame, u, v float64) (proofbound.IvVec3, bool) {
	o, okO := proofbound.IvVec3Of(frame.Origin())
	du, okU := proofbound.IvVec3Of(frame.U())
	dv, okV := proofbound.IvVec3Of(frame.V())
	at, ok := proofbound.IvVec3Of(r3.NewVec(u, v, 0))
	if !okO || !okU || !okV || !ok {
		return proofbound.IvVec3{}, false
	}
	return proofbound.IvVec3Add3(o, proofbound.IvVec3Mul(du, at[0]), proofbound.IvVec3Mul(dv, at[1])), true
}

// PlacedFlatEnd is the record of the end with the given tag that lies in the plane of frame under xform, each held number
// read as it stands. out encloses a direction that leaves the solid through the end, before xform. It is nil where a
// number is not finite, and the end is then judged by its tag alone.
func PlacedFlatEnd(frame r3.Frame, xform r3.Transform, out proofbound.IvVec3, tag surfacegeom.Plane) topo.NormalRecord {
	b := xform.Basis()
	var in [5]proofbound.IvVec3 // the three columns and the frame's two directions
	for i, v := range [5]r3.Vec{b.EX, b.EY, b.EZ, frame.U(), frame.V()} {
		var ok bool
		if in[i], ok = proofbound.IvVec3Of(v); !ok {
			return nil
		}
	}
	placed := func(d proofbound.IvVec3) proofbound.IvVec3 {
		return proofbound.IvVec3Add3(proofbound.IvVec3Mul(in[0], d[0]), proofbound.IvVec3Mul(in[1], d[1]), proofbound.IvVec3Mul(in[2], d[2]))
	}
	return FlatEnd{U: placed(in[3]), V: placed(in[4]), Out: placed(out), Tag: tag}
}
