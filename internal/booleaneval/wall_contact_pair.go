package booleaneval

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

type wallStock struct {
	owner   *topo.Body
	prism   prismrecord.Payload
	chamfer bool
}

func readWallStock(owner *topo.Body) (wallStock, bool) {
	stock := wallStock{owner: owner}
	switch p := owner.Payload.(type) {
	case prismrecord.Payload:
		stock.prism = p
	case capblend.Payload:
		if p.Draft || p.Fillet || p.LoftSource != nil ||
			!inwardWallChamfer(p.Start, p.StartLoops) || !inwardWallChamfer(p.End, p.EndLoops) {
			return wallStock{}, false
		}
		stock.prism = p.PrismLike(p.Z0, p.Z1)
		stock.prism.Profile = p.Profile
		stock.chamfer = true
	default:
		return wallStock{}, false
	}
	p := stock.prism
	return stock, !p.SurfaceResult && p.SectionDelta == 0 && p.Z0Delta == 0 && p.Z1Delta == 0
}

func inwardWallChamfer(s capblend.Setback, loops map[int]bool) bool {
	return len(loops) == 0 || s.Dc > 0 && s.DcDelta == 0 && s.Ds > 0 && s.DsDelta == 0
}

// opposedWallSides finds planes supported by both solids, using only the
// record of an unchamfered prism to propose planes (coplanar contact §19.2).
func opposedWallSides(ctx context.Context, a, b *topo.Body,
	budget *proofbound.WorkBudget,
) ([]meshbool.CapSide, []meshbool.CapSide, error) {
	stockA, okA := readWallStock(a)
	stockB, okB := readWallStock(b)
	if !okA || !okB || stockA.chamfer && stockB.chamfer {
		return nil, nil, nil
	}
	first, second := stockA, stockB
	if stockA.chamfer {
		first, second = stockB, stockA
	}
	var sidesFirst, sidesSecond []meshbool.CapSide
	for _, seg := range first.prism.Profile.Outer.Segments {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			continue
		}
		plane, ok := wallCandidatePlane(first.prism, line)
		if !ok {
			continue
		}
		for _, normal := range [2][3]*big.Rat{plane.N, oppositeWallNormal(plane.N)} {
			plane.N = normal
			other := meshbool.CapSide{O: plane.O, N: oppositeWallNormal(normal)}
			x, y, err := wallPairOnPlane(ctx, first, second, plane, other, budget)
			if err != nil {
				return nil, nil, err
			}
			if len(x) != 0 && len(y) != 0 {
				sidesFirst = append(sidesFirst, x...)
				sidesSecond = append(sidesSecond, y...)
			}
		}
	}
	if stockA.chamfer {
		return sidesSecond, sidesFirst, nil
	}
	return sidesFirst, sidesSecond, nil
}

func wallPairOnPlane(ctx context.Context, a, b wallStock, towardsA, towardsB meshbool.CapSide,
	budget *proofbound.WorkBudget,
) ([]meshbool.CapSide, []meshbool.CapSide, error) {
	x, okA := sectionSupport(a.prism, towardsA)
	y, okB := sectionSupport(b.prism, towardsB)
	if !okA || !okB {
		return nil, nil, nil
	}
	xs, err := supportedSection(a.prism.Profile, x, budget, false)
	if err != nil || len(xs) == 0 {
		return nil, nil, err
	}
	ys, err := supportedSection(b.prism.Profile, y, budget, false)
	if err != nil || len(ys) == 0 {
		return nil, nil, err
	}
	sidesA, err := a.sides(ctx, towardsB, xs, budget)
	if err != nil || len(sidesA) == 0 {
		return nil, nil, err
	}
	sidesB, err := b.sides(ctx, towardsA, ys, budget)
	return sidesA, sidesB, err
}

func (s wallStock) sides(ctx context.Context, plane meshbool.CapSide, indexes []int,
	budget *proofbound.WorkBudget,
) ([]meshbool.CapSide, error) {
	roles, err := prismrecord.SideOrigins(ctx, s.owner.Origin.Producer, 0, indexes)
	if err != nil {
		return nil, err
	}
	faces := topobuild.Faces(s.owner)
	walls := make([]*topo.Face, 0, len(indexes))
	for i, role := range roles {
		for _, f := range faces {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			if len(f.Origins) != 1 || f.Origins[0] != role || f.Body != s.owner {
				continue
			}
			if _, planar := f.Surface.(surfacegeom.Plane); !planar {
				continue
			}
			if !s.chamfer {
				token, ok := f.PrismConstruction()
				if !ok || !token.Matches(f, s.owner, role.Producer, topo.PrismFaceWall, 0, indexes[i]) {
					continue
				}
			}
			walls = append(walls, f)
			break
		}
	}
	if len(walls) != len(indexes) {
		return nil, nil
	}
	sides := make([]meshbool.CapSide, 0, len(walls))
	for i, f := range walls {
		side := meshbool.CapSide{Face: f, O: plane.O, N: plane.N, SweptWall: true}
		side.Peers = append(slices.Clone(walls[:i]), walls[i+1:]...)
		sides = append(sides, side)
	}
	return sides, nil
}

func wallCandidatePlane(p prismrecord.Payload, line sectionrecord.LineSeg) (meshbool.CapSide, bool) {
	a, b, whole := wholeLineEnds(line)
	f, t := p.Frame, p.Xform
	basis := t.Basis()
	if !whole || a == b {
		return meshbool.CapSide{}, false
	}
	for _, v := range []r3.Vec{f.Origin(), f.U(), f.V(), f.N(), basis.EX, basis.EY, basis.EZ, t.Translation(),
		{X: a.U, Y: a.V}, {X: b.U, Y: b.V}} {
		if !proofbound.FiniteVec(v) {
			return meshbool.CapSide{}, false
		}
	}
	origin, u, v := proof.DyVec(f.Origin()), proof.DyVec(f.U()), proof.DyVec(f.V())
	point := func(p sectionrecord.Point2) proof.DyV3 {
		return proof.DvTransform(t, proof.DvAdd(origin, proof.DvAdd(
			proof.DvScale(u, proof.DyOfFinite(p.U)), proof.DvScale(v, proof.DyOfFinite(p.V)))))
	}
	o := point(a)
	sweep := proof.DvSub(proof.DvTransform(t, proof.DyVec(f.N())), proof.DyVec(t.Translation()))
	n := proof.DvCross(proof.DvSub(point(b), o), sweep)
	return meshbool.CapSide{O: wallRatVector(o), N: wallRatVector(n)}, !proof.DvIsZero(n)
}

func wallRatVector(v proof.DyV3) [3]*big.Rat { return [3]*big.Rat{v[0].Rat(), v[1].Rat(), v[2].Rat()} }

func oppositeWallNormal(n [3]*big.Rat) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).Neg(n[0]), new(big.Rat).Neg(n[1]), new(big.Rat).Neg(n[2])}
}
