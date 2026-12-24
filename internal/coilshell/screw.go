package coilshell

import (
	"math/big"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// coilCaps is how many cap faces come before a coil's walls (buildCoilTopology).
const coilCaps = 2

// WallScrews lists the exact surface of each wall over a straight profile line, by its place among the body's faces. Its Delta
// covers the frame's departure from orthonormal and the axis reading's width, each over the coil's whole extent, and the
// rounding of the floats that name the surface.
func (cp Payload) WallScrews() (map[int]surfacegeom.Screw, error) {
	rec, err := cp.Record()
	if err != nil {
		return nil, err
	}
	return rec.wallScrews()
}

// WallsByRole is WallScrews by the role each wall was built under. A body that is no coil has none.
func WallsByRole(body *topo.Body) (map[provenance.Ref]surfacegeom.Screw, error) {
	cp, ok := body.Payload.(Payload)
	if !ok {
		return map[provenance.Ref]surfacegeom.Screw{}, nil
	}
	screws, err := cp.WallScrews()
	if err != nil {
		return nil, err
	}
	faces := topobuild.Faces(body)
	walls := make(map[provenance.Ref]surfacegeom.Screw, len(screws))
	for i, s := range screws {
		walls[faces[i].Origins[0]] = s
	}
	return walls, nil
}

func (rec Record) wallScrews() (map[int]surfacegeom.Screw, error) {
	mid := func(x coil.Iv) *big.Rat {
		return new(big.Rat).Mul(new(big.Rat).Add(x.Lo, x.Hi), big.NewRat(1, 2))
	}
	width := new(big.Rat)
	for _, x := range []coil.Iv{rec.Axis.AU, rec.Axis.AV, rec.Axis.DU, rec.Axis.DV} {
		width.Add(width, new(big.Rat).Sub(x.Hi, x.Lo))
	}
	point := func(x, y, z *big.Rat, origin bool) r3.Vec {
		var c [3]float64
		for k := range 3 {
			s := new(big.Rat).Mul(x, rec.World.u[k])
			s.Add(s, new(big.Rat).Mul(y, rec.World.v[k]))
			s.Add(s, new(big.Rat).Mul(z, rec.World.n[k]))
			if origin {
				s.Add(s, rec.World.o[k])
			}
			c[k], _ = s.Float64()
		}
		return r3.Vec{X: c[0], Y: c[1], Z: c[2]}
	}
	zero := new(big.Rat)
	pu, pv := rec.Axis.Radial()
	origin := point(mid(rec.Axis.AU), mid(rec.Axis.AV), zero, true)
	axis, ok1 := point(mid(rec.Axis.DU), mid(rec.Axis.DV), zero, false).Normalize()
	radial, ok2 := point(mid(pu), mid(pv), zero, false).Normalize()
	turn, ok3 := point(zero, zero, big.NewRat(int64(rec.Sigma*rec.Axis.Side), 1), false).Normalize()
	if !ok1 || !ok2 || !ok3 {
		return nil, decaderr.ErrUnsupported
	}
	pitch, _ := rec.Pitch.Float64()
	slide := new(big.Rat).Mul(rec.Pitch, rec.Turns)
	out := map[int]surfacegeom.Screw{}
	for i, seg := range rec.Profile.Segments {
		v, w := seg.First, rec.Profile.Segments[rec.Profile.Next(i)].First
		if seg.IsArc() || seg.Closed {
			continue
		}
		s := surfacegeom.Screw{Origin: origin, Axis: axis, Radial: radial, Turn: turn, Pitch: pitch}
		s.Rho1, _ = mid(rec.Rho[v]).Float64()
		s.Z1, _ = mid(rec.Zeta[v]).Float64()
		s.Rho2, _ = mid(rec.Rho[w]).Float64()
		s.Z2, _ = mid(rec.Zeta[w]).Float64()
		// No point of the wall is farther than size from the axis point the readings turn about.
		size := new(big.Rat).Abs(slide)
		loose := new(big.Rat)
		for _, k := range [2]int{v, w} {
			size.Add(size, rec.Rho[k].Hi)
			size.Add(size, new(big.Rat).Abs(mid(rec.Zeta[k])))
			loose.Add(loose, new(big.Rat).Sub(rec.Rho[k].Hi, rec.Rho[k].Lo))
			loose.Add(loose, new(big.Rat).Sub(rec.Zeta[k].Hi, rec.Zeta[k].Lo))
		}
		far := new(big.Rat).Add(size, proof.FloatRat(origin.Len()))
		rel := new(big.Rat).Add(rec.Defect, width)
		rel.Add(rel, big.NewRat(1, 1<<46))
		loose.Add(loose, width)
		loose.Add(loose, rel.Mul(rel, far.Mul(far, big.NewRat(4, 1))))
		s.Delta = proofbound.RatFloatUp(loose)
		out[coilCaps+i] = s
	}
	return out, nil
}
