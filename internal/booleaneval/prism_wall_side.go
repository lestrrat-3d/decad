package booleaneval

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

type wallContactObserverKey struct{}

// WithWallContactObserver reports entry to swept-wall and retained-side contact proofs.
func WithWallContactObserver(ctx context.Context, observe func()) context.Context {
	return context.WithValue(ctx, wallContactObserverKey{}, observe)
}

func notifyWallContact(ctx context.Context) {
	if observe, ok := ctx.Value(wallContactObserverKey{}).(func()); ok {
		observe()
	}
}

// separatedUnmoved reports whether the operands' cap sides, sidesA and sidesB, separate them
// (meshbool.SeparatedOperands). A pair that needed a local side (agent-docs/coplanar-contact-design.md §20.2) charges the
// weakest corner of the whole held face, and the result carries no side from it. So a side an earlier Union retained
// (§28) is tried as well for a Union, and it decides the pair where it charges no more.
func separatedUnmoved(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, ma, mb *meshbool.BoolMesh,
	sidesA, sidesB []meshbool.CapSide,
) (bool, error) {
	if separated, err := meshbool.SeparatedOperands(ma, mb); err != nil || !separated {
		return false, err
	}
	reach, local := meshbool.SeparationReach(ma)
	if !local || op != meshbool.OpUnion {
		return true, nil
	}
	observe := func() { notifyWallContact(ctx) }
	localA, localB := retainedCapSides(a, observe), retainedCapSides(b, observe)
	if len(localA)+len(localB) == 0 {
		return true, nil
	}
	meshbool.AttachCapSides(ma, mb, slices.Concat(sidesA, localA), slices.Concat(sidesB, localB))
	separated, err := meshbool.SeparatedOperands(ma, mb)
	if err != nil {
		return false, err
	}
	if separated {
		if retained, _ := meshbool.SeparationReach(ma); retained <= reach {
			return true, nil
		}
	}
	meshbool.AttachCapSides(ma, mb, sidesA, sidesB)
	return meshbool.SeparatedOperands(ma, mb)
}

// separatedPrismWallContact adds retained and swept-wall sides after the proximity
// pass has classified a held contact. The operands' existing cap sides keep
// their order.
func separatedPrismWallContact(ctx context.Context, a, b *topo.Body, ma, mb *meshbool.BoolMesh,
	sidesA, sidesB []meshbool.CapSide,
) (bool, error) {
	notifyWallContact(ctx)
	observe := func() { notifyWallContact(ctx) }
	localA, localB := retainedCapSides(a, observe), retainedCapSides(b, observe)
	if len(localA)+len(localB) != 0 {
		sidesA, sidesB = append(sidesA, localA...), append(sidesB, localB...)
		meshbool.AttachCapSides(ma, mb, sidesA, sidesB)
		if separated, err := meshbool.SeparatedOperands(ma, mb); err != nil || separated {
			return separated, err
		}
	}
	budget := proofbound.NewWorkBudget(ctx)
	withWallsA, err := prismWallSides(a, sidesA, sidesB, budget)
	if err != nil {
		return false, err
	}
	withWallsB, err := prismWallSides(b, sidesB, sidesA, budget)
	if err != nil {
		return false, err
	}
	if len(withWallsA) != len(sidesA) || len(withWallsB) != len(sidesB) {
		meshbool.AttachCapSides(ma, mb, withWallsA, withWallsB)
		if separated, err := meshbool.SeparatedOperands(ma, mb); err != nil || separated {
			return separated, err
		}
	}
	wallsA, wallsB, err := opposedWallSides(ctx, a, b, budget)
	if err != nil {
		return false, err
	}
	if len(wallsA) != 0 {
		meshbool.AttachCapSides(ma, mb, append(sidesA, wallsA...), append(sidesB, wallsB...))
		if separated, err := meshbool.SeparatedOperands(ma, mb); err != nil || separated {
			return separated, err
		}
	}
	wallsA, err = retainedWallPartners(ctx, a, sidesB, budget)
	if err != nil {
		return false, err
	}
	wallsB, err = retainedWallPartners(ctx, b, sidesA, budget)
	if err != nil || len(wallsA)+len(wallsB) == 0 {
		return false, err
	}
	meshbool.AttachCapSides(ma, mb, append(sidesA, wallsA...), append(sidesB, wallsB...))
	return meshbool.SeparatedOperands(ma, mb)
}

func retainedWallPartners(ctx context.Context, owner *topo.Body, opposite []meshbool.CapSide,
	budget *proofbound.WorkBudget,
) ([]meshbool.CapSide, error) {
	stock, ok := readWallStock(owner)
	if !ok {
		return nil, nil
	}
	var walls []meshbool.CapSide
	for _, side := range opposite {
		if len(side.Excluded) == 0 {
			continue
		}
		support, ok := sectionSupport(stock.prism, side)
		if !ok {
			continue
		}
		indexes, err := supportedSection(stock.prism.Profile, support, budget, false)
		if err != nil {
			return nil, err
		}
		if len(indexes) == 0 {
			continue
		}
		plane := meshbool.CapSide{O: side.O, N: oppositeWallNormal(side.N)}
		partners, err := stock.sides(ctx, plane, indexes, budget)
		if err != nil {
			return nil, err
		}
		walls = append(walls, partners...)
	}
	return walls, nil
}

// prismWallSides adds global sides that a straight prism's section proves on
// the planes of the other operand's recorded caps (coplanar contact §19.2).
func prismWallSides(owner *topo.Body, sides, opposite []meshbool.CapSide,
	budget *proofbound.WorkBudget,
) ([]meshbool.CapSide, error) {
	pp, ok := owner.Payload.(prismrecord.Payload)
	if !ok || pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		len(pp.Profile.Holes) != 0 || len(opposite) == 0 {
		return sides, nil
	}
	faces := topobuild.Faces(owner)
	for _, other := range opposite {
		if other.Region != nil {
			continue
		}
		support, ok := sectionSupport(pp, other)
		if !ok {
			continue
		}
		index, err := supportingLine(pp.Profile.Outer.Segments, support, budget)
		if err != nil {
			return nil, err
		}
		if index < 0 {
			continue
		}
		for _, face := range faces {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			token, ok := face.PrismConstruction()
			if !ok || !token.Matches(face, owner, owner.Origin.Producer, topo.PrismFaceWall, 0, index) {
				continue
			}
			side := meshbool.CapSide{Face: face, O: other.O}
			for i, n := range other.N {
				side.N[i] = new(big.Rat).Neg(n)
			}
			sides = append(sides, side)
			break
		}
	}
	return sides, nil
}

// wallSupport gives the exact affine value u*x + v*y + d on the section.
// Its positive side is the inside of the candidate prism wall.
type wallSupport struct{ u, v, d *big.Rat }

func sectionSupport(pp prismrecord.Payload, other meshbool.CapSide) (wallSupport, bool) {
	f, t := pp.Frame, pp.Xform
	b := t.Basis()
	for _, v := range []r3.Vec{f.Origin(), f.U(), f.V(), f.N(), b.EX, b.EY, b.EZ, t.Translation()} {
		if !proofbound.FiniteVec(v) {
			return wallSupport{}, false
		}
	}
	coordinate := func(v proof.DyV3) *big.Rat {
		return capplane.Dot(other.N, [3]*big.Rat{v[0].Rat(), v[1].Rat(), v[2].Rat()})
	}
	translation := proof.DyVec(t.Translation())
	direction := func(v r3.Vec) *big.Rat {
		return coordinate(proof.DvSub(proof.DvTransform(t, proof.DyVec(v)), translation))
	}
	if direction(f.N()).Sign() != 0 {
		return wallSupport{}, false
	}
	u, v := direction(f.U()), direction(f.V())
	d := proof.SubRat(new(big.Rat),
		coordinate(proof.DvTransform(t, proof.DyVec(f.Origin()))), capplane.Dot(other.N, other.O))
	return wallSupport{u: u, v: v, d: d}, u.Sign() != 0 || v.Sign() != 0
}

func (s wallSupport) at(p sectionrecord.Point2) *big.Rat {
	x, y := proof.FloatRat(p.U), proof.FloatRat(p.V)
	if x == nil || y == nil {
		return nil
	}
	return proofbound.RatAdd(s.d, proofbound.RatAdd(proofbound.RatMul(s.u, x), proofbound.RatMul(s.v, y)))
}

// supportingLine proves that a whole line segment is the only intersection
// of this simple section with the support line, counting its shared ends.
func supportingLine(segs []sectionrecord.CurveSegment, support wallSupport, budget *proofbound.WorkBudget) (int, error) {
	index := -1
	on := 0
	for i, seg := range segs {
		if err := budget.Step(); err != nil {
			return -1, err
		}
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			a, b, ok := wholeLineEnds(s)
			if !ok {
				return -1, nil
			}
			if next, ok := segs[(i+1)%len(segs)].(sectionrecord.LineSeg); ok {
				start, _, whole := wholeLineEnds(next)
				if !whole || b != start {
					return -1, nil
				}
			}
			p, q := support.at(a), support.at(b)
			if p == nil || q == nil || p.Sign() < 0 || q.Sign() < 0 {
				return -1, nil
			}
			if p.Sign() == 0 {
				on++
			}
			if q.Sign() == 0 {
				on++
			}
			if p.Sign() == 0 && q.Sign() == 0 {
				if index >= 0 || a == b {
					return -1, nil
				}
				index = i
			}
		case sectionrecord.ArcSeg:
			if !wholeRange(s.TStart, s.TEnd) || !support.clearsArc(s) {
				return -1, nil
			}
		default:
			return -1, nil
		}
	}
	if index < 0 || on != 4 {
		return -1, nil
	}
	prev := (index + len(segs) - 1) % len(segs)
	_, prevLine := segs[prev].(sectionrecord.LineSeg)
	_, nextLine := segs[(index+1)%len(segs)].(sectionrecord.LineSeg)
	if !prevLine || !nextLine {
		return -1, nil
	}
	return index, nil
}

func wholeRange(start, end float64) bool {
	return start == 0 && end == 1 || start == 1 && end == 0
}

func wholeLineEnds(s sectionrecord.LineSeg) (sectionrecord.Point2, sectionrecord.Point2, bool) {
	if s.TStart == 1 {
		return s.End, s.Start, wholeRange(s.TStart, s.TEnd)
	}
	return s.Start, s.End, wholeRange(s.TStart, s.TEnd)
}

// clearsArc checks d² > r²(u² + v²) at the circle center, with d positive.
// The larger of the two pinned radii encloses the entire denoted arc.
func (s wallSupport) clearsArc(arc sectionrecord.ArcSeg) bool {
	d := s.at(arc.Center)
	if d == nil || d.Sign() <= 0 {
		return false
	}
	uu, vv := proofbound.RatMul(s.u, s.u), proofbound.RatMul(s.v, s.v)
	norm2 := proofbound.RatAdd(uu, vv)
	d2 := proofbound.RatMul(d, d)
	for _, end := range [2]sectionrecord.Point2{arc.Start, arc.End} {
		x, okX := proof.DyOf(end.U)
		y, okY := proof.DyOf(end.V)
		if !okX || !okY {
			return false
		}
		dx := proof.DySubScalar(x, proof.DyOfFinite(arc.Center.U))
		dy := proof.DySubScalar(y, proof.DyOfFinite(arc.Center.V))
		r2 := proof.DyAdd(proof.DyMul(dx, dx), proof.DyMul(dy, dy))
		if proof.CmpRat(d2, proofbound.RatMul(norm2, r2.Rat())) <= 0 {
			return false
		}
	}
	return true
}
