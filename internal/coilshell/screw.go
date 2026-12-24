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

// wallReadWork is the work charged for one wall's exact readings.
const wallReadWork = 16

// WallScrews lists the exact surface of each wall over a straight profile line, by its place among the body's faces. Its Delta
// covers the frame's departure from orthonormal and the axis reading's width, each over the coil's whole extent, and the
// rounding of the floats that name the surface. step meters the read before each part of it, and its error ends the read.
func (cp Payload) WallScrews(step func(int) error) (map[int]surfacegeom.Screw, error) {
	n := len(cp.Profile.Outer.Segments)
	for _, h := range cp.Profile.Holes {
		n += len(h.Segments)
	}
	if err := step(n); err != nil {
		return nil, err
	}
	prof, err := cp.Loops()
	if err != nil {
		return nil, err
	}
	if err := step(len(prof.Pts)); err != nil {
		return nil, err
	}
	axis, err := axisOf(cp.input().Axis)
	if err != nil {
		return nil, err
	}
	return wallScrews(cp, prof, axis, step)
}

// WallsByRole is WallScrews by the role each wall was built under. A body that is no coil has none.
func WallsByRole(body *topo.Body, step func(int) error) (map[provenance.Ref]surfacegeom.Screw, error) {
	cp, ok := body.Payload.(Payload)
	if !ok {
		return map[provenance.Ref]surfacegeom.Screw{}, nil
	}
	screws, err := cp.WallScrews(step)
	if err != nil {
		return nil, err
	}
	faces := topobuild.Faces(body)
	if err := step(len(faces)); err != nil {
		return nil, err
	}
	walls := make(map[provenance.Ref]surfacegeom.Screw, len(screws))
	for i, s := range screws {
		walls[faces[i].Origins[0]] = s
	}
	return walls, nil
}

func wallScrews(cp Payload, prof coil.Profile, ax coil.Axis, step func(int) error) (map[int]surfacegeom.Screw, error) {
	mid := func(x coil.Iv) *big.Rat {
		return new(big.Rat).Mul(new(big.Rat).Add(x.Lo, x.Hi), big.NewRat(1, 2))
	}
	world := worldOf(cp.Frame, cp.Xform)
	_, defect := world.affine()
	sigma := 1
	if cp.LeftHand {
		sigma = -1
	}
	turns, pitchRat := proof.FloatRat(cp.Turns), proof.FloatRat(cp.Pitch)
	// vertex is station vertex i's axis coordinates, widened as readLoops widens them.
	vertex := func(i int) (coil.Iv, coil.Iv) {
		rho, zeta := ax.Coords(proof.FloatRat(prof.Pts[i].U), proof.FloatRat(prof.Pts[i].V))
		if r := prof.Round[i]; r > 0 {
			w := proof.FloatRat(r)
			rho, zeta = proofbound.IntervalWiden(rho, w), proofbound.IntervalWiden(zeta, w)
		}
		return rho, zeta
	}
	width := new(big.Rat)
	for _, x := range []coil.Iv{ax.AU, ax.AV, ax.DU, ax.DV} {
		width.Add(width, new(big.Rat).Sub(x.Hi, x.Lo))
	}
	point := func(x, y, z *big.Rat, origin bool) r3.Vec {
		var c [3]float64
		for k := range 3 {
			s := new(big.Rat).Mul(x, world.u[k])
			s.Add(s, new(big.Rat).Mul(y, world.v[k]))
			s.Add(s, new(big.Rat).Mul(z, world.n[k]))
			if origin {
				s.Add(s, world.o[k])
			}
			c[k], _ = s.Float64()
		}
		return r3.Vec{X: c[0], Y: c[1], Z: c[2]}
	}
	zero := new(big.Rat)
	pu, pv := ax.Radial()
	origin := point(mid(ax.AU), mid(ax.AV), zero, true)
	axis, ok1 := point(mid(ax.DU), mid(ax.DV), zero, false).Normalize()
	radial, ok2 := point(mid(pu), mid(pv), zero, false).Normalize()
	turn, ok3 := point(zero, zero, big.NewRat(int64(sigma*ax.Side), 1), false).Normalize()
	if !ok1 || !ok2 || !ok3 {
		return nil, decaderr.ErrUnsupported
	}
	pitch, _ := pitchRat.Float64()
	slide := new(big.Rat).Mul(pitchRat, turns)
	out := map[int]surfacegeom.Screw{}
	for i, seg := range prof.Segments {
		v, w := seg.First, prof.Segments[prof.Next(i)].First
		if seg.IsArc() || seg.Closed {
			continue
		}
		if err := step(wallReadWork); err != nil {
			return nil, err
		}
		rhoV, zetaV := vertex(v)
		rhoW, zetaW := vertex(w)
		rhos, zetas := [2]coil.Iv{rhoV, rhoW}, [2]coil.Iv{zetaV, zetaW}
		s := surfacegeom.Screw{Origin: origin, Axis: axis, Radial: radial, Turn: turn, Pitch: pitch}
		s.Rho1, _ = mid(rhoV).Float64()
		s.Z1, _ = mid(zetaV).Float64()
		s.Rho2, _ = mid(rhoW).Float64()
		s.Z2, _ = mid(zetaW).Float64()
		// No point of the wall is farther than size from the axis point the readings turn about.
		size := new(big.Rat).Abs(slide)
		loose := new(big.Rat)
		for k := range 2 {
			size.Add(size, rhos[k].Hi)
			size.Add(size, new(big.Rat).Abs(mid(zetas[k])))
			loose.Add(loose, new(big.Rat).Sub(rhos[k].Hi, rhos[k].Lo))
			loose.Add(loose, new(big.Rat).Sub(zetas[k].Hi, zetas[k].Lo))
		}
		far := new(big.Rat).Add(size, proof.FloatRat(origin.Len()))
		rel := new(big.Rat).Add(defect, width)
		rel.Add(rel, big.NewRat(1, 1<<46))
		loose.Add(loose, width)
		loose.Add(loose, rel.Mul(rel, far.Mul(far, big.NewRat(4, 1))))
		s.Delta = proofbound.RatFloatUp(loose)
		out[coilCaps+i] = s
	}
	return out, nil
}
