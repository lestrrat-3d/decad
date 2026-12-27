package pointquery

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

type capTouchPrism struct {
	partMap
	matrix [3][3]*big.Rat
	rings  regionReading
	z      [2]*big.Rat
	radius *big.Rat
}

func readCapTouchPrism(budget *proofbound.WorkBudget, p prismrecord.Payload) (capTouchPrism, bool, error) {
	if p.SectionDelta != 0 || p.SurfaceResult || p.Rounded != nil || prismrecord.HasInset(p) {
		return capTouchPrism{}, false, nil
	}
	reading, err := readPrism(budget, p)
	r, ok := reading.(*prismReading)
	if err != nil || !ok || !r.profile.ok || r.profile.rings.outer.circle == nil {
		return capTouchPrism{}, false, err
	}
	circle := r.profile.rings.outer.circle
	if circle.radiusSquared == nil {
		return capTouchPrism{}, false, nil
	}
	radius, ok := proof.RatSqrtExact(circle.radiusSquared)
	if !ok || radius.Sign() <= 0 {
		return capTouchPrism{}, false, nil
	}
	matrix, err := massmoment.PrismRotation(p.Frame, p.Xform)
	return capTouchPrism{partMap: r.into, matrix: matrix, rings: r.profile, z: [2]*big.Rat{r.z0.z, r.z1.z}, radius: radius}, err == nil, err
}

func (p *capTouchPrism) world(local ratVec) ratVec {
	var world ratVec
	for i, row := range p.matrix {
		world[i] = new(big.Rat).Add(p.offset[i], dot(row, local))
	}
	return world
}

func (p *capTouchPrism) capHeight(world ratVec) *big.Rat {
	height := dot(p.adjugate[2], subtract(world, p.offset))
	return height.Quo(height, p.det)
}

func (p *capTouchPrism) capContains(budget *proofbound.WorkBudget, world ratVec, level *big.Rat) (bool, error) {
	local := p.exact(&queryPoint{known: world})
	if local[2].Cmp(level) != 0 {
		return false, nil
	}
	found, err := p.rings.locate(budget, planePoint{u: local[0], v: local[1]})
	return found == regionInside, err
}

// PrismCapTouchWidth bounds the contact of two exact prisms with parallel
// circular-profile caps. The cap supports enclose the whole prisms. A pair
// of points on the facing finite caps authenticates their distance.
func PrismCapTouchWidth(ctx context.Context, a, b prismrecord.Payload, limit float64) (float64, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	pa, ok, err := readCapTouchPrism(budget, a)
	if err != nil || !ok {
		return 0, false, err
	}
	pb, ok, err := readCapTouchPrism(budget, b)
	if err != nil || !ok {
		return 0, false, err
	}
	for _, term := range cross(pa.adjugate[2], pb.adjugate[2]) {
		if term.Sign() != 0 {
			return 0, false, nil
		}
	}

	zero := new(big.Rat)
	bZ0 := pa.capHeight(pb.world(ratVec{zero, zero, pb.z[0]}))
	bZ1 := pa.capHeight(pb.world(ratVec{zero, zero, pb.z[1]}))
	if bZ0.Cmp(bZ1) > 0 {
		bZ0, bZ1 = bZ1, bZ0
		pb.z[0], pb.z[1] = pb.z[1], pb.z[0]
	}
	var ai, bi int
	var dz *big.Rat
	switch {
	case pa.z[0].Cmp(bZ0) < 0 && pa.z[1].Cmp(bZ1) < 0:
		ai, bi = 1, 0
		dz = new(big.Rat).Sub(bZ0, pa.z[1])
	case bZ0.Cmp(pa.z[0]) < 0 && bZ1.Cmp(pa.z[1]) < 0:
		ai, bi = 0, 1
		dz = new(big.Rat).Sub(bZ1, pa.z[0])
	default:
		return 0, false, nil
	}
	direction := pa.adjugate[2]
	norm2 := dot(direction, direction)
	if norm2.Sign() <= 0 {
		return 0, false, nil
	}
	project := new(big.Rat).Quo(new(big.Rat).Mul(dz, pa.det), norm2)
	width := proofbound.RatSqrtUp(new(big.Rat).Mul(new(big.Rat).Mul(project, project), norm2))
	if !(width <= limit) {
		return 0, false, nil
	}

	for _, sample := range []struct {
		source, other   *capTouchPrism
		level, opposite *big.Rat
		step            *big.Rat
	}{{&pa, &pb, pa.z[ai], pb.z[bi], project}, {&pb, &pa, pb.z[bi], pa.z[ai], new(big.Rat).Neg(project)}} {
		c := sample.source.rings.rings.outer.circle.center
		for _, frac := range []*big.Rat{big.NewRat(3, 4), big.NewRat(7, 8), big.NewRat(1, 2), zero} {
			step := new(big.Rat).Mul(frac, sample.source.radius)
			for _, sign := range [][2]int64{{1, 0}, {0, 1}, {-1, 0}, {0, -1}} {
				u := new(big.Rat).Add(c.u, new(big.Rat).Mul(step, big.NewRat(sign[0], 1)))
				v := new(big.Rat).Add(c.v, new(big.Rat).Mul(step, big.NewRat(sign[1], 1)))
				class, err := sample.source.rings.locate(budget, planePoint{u: u, v: v})
				if err != nil {
					return 0, false, err
				}
				if class != regionInside {
					continue
				}
				witness := sample.source.world(ratVec{u, v, sample.level})
				for i, g := range direction {
					witness[i].Add(witness[i], new(big.Rat).Mul(sample.step, g))
				}
				hit, err := sample.other.capContains(budget, witness, sample.opposite)
				if err != nil || hit {
					return width, hit, err
				}
			}
		}
	}
	return 0, false, budget.Err()
}
