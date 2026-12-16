package booleaneval

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

const (
	// lostPointWork ends the search of one Cut. The Cut's own answer stands then.
	lostPointWork = 1 << 22
	// lostPointReach is how many chord tolerances of the pair a tip may lie past the flat side and still be asked. It is a
	// search filter and proves nothing: a higher tip keeps the Cut's own answer.
	lostPointReach = 8
	// exactLostPointWork is the charge of one exact distance to a facet, one side's exact plane, one exact tip and one
	// height of it.
	exactLostPointWork = 64
)

// LostCutPoint refuses a Cut of a by b whose result has lost a point of the true boundary
// (agent-docs/evaluator-design.md §9.1). result is the finished body's record, or nil where the Cut kept no facet. The
// caller asks only for an attempt that moved no operand. A nil error claims nothing: the search reads the tips of round
// prism walls beside a flat side of the other operand, and leaves every open question to the Cut's own answer.
func LostCutPoint(ctx context.Context, a, b *topo.Body, result *facetedrecord.Payload) error {
	budget := proofbound.NewWallWorkBudgetWithOperation(lostPointWork, proofbound.NewWorkBudget(ctx))
	err := lostCutPoint(ctx, a, b, result, budget)
	if err == nil || errors.Is(err, proofbound.ErrWallWorkBudget) {
		return ctx.Err()
	}
	return err
}

func lostCutPoint(ctx context.Context, a, b *topo.Body, result *facetedrecord.Payload, budget *proofbound.WorkBudget) error {
	round, ok, err := readRoundPrism(a, budget)
	if err != nil || !ok {
		return err
	}
	// The operands' floors are left out: they only widen the window, and a revolve's is work of its own.
	tolerance, _, ok := meshbool.PairChordFrom(booloperand.Extent(a), booloperand.Extent(b))
	if !ok {
		return nil
	}
	search := lostPointSearch{ctx: ctx, round: round, reach: lostPointReach * tolerance, result: result, budget: budget}
	caps, err := globalCapSides(b, budget)
	if err != nil {
		return err
	}
	for _, side := range caps {
		if err := search.beyond(side.O, side.N, nil); err != nil {
			return err
		}
	}
	flat, ok := straightPrism(b)
	if !ok {
		return nil
	}
	walls := flat.walls()
	for i := range flat.profile.Outer.Segments {
		if err := budget.SpendWork(exactLostPointWork); err != nil {
			return err
		}
		wall, ok := walls.side(i)
		if !ok {
			continue
		}
		proven := func(proofbound.IvVec3) (bool, error) { return flat.owns(wall, budget) }
		if err := search.beyond(wall.o, wall.n, proven); err != nil {
			return err
		}
	}
	return nil
}

// globalCapSides reads the cap sides of owner that speak of its whole solid, from a straight prism, a plain loft or a mesh
// result that carries some (capSides). Every face and every facet of every record is charged as it is visited.
func globalCapSides(owner *topo.Body, budget *proofbound.WorkBudget) ([]meshbool.CapSide, error) {
	var records []facetedrecord.CapSideRecord
	mesh, meshed := owner.Payload.(facetedrecord.Payload)
	if meshed {
		records = globalCapRecords(mesh)
	}
	if len(records) == 0 && !isSlab(owner.Payload) {
		return nil, nil
	}
	faces, err := chargedFaces(owner, budget)
	if err != nil {
		return nil, err
	}
	if !meshed {
		var caps []*topo.Face
		for _, f := range faces {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			if f.CapRecord != nil {
				caps = append(caps, f)
			}
		}
		if err := budget.SpendWork(exactLostPointWork); err != nil {
			return nil, err
		}
		return meshbool.SlabCapSides(caps), nil
	}
	var out []meshbool.CapSide
	for _, r := range records {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		side, ok, err := carriedSide(mesh, faces, r, budget.Step)
		if err != nil {
			return nil, err
		}
		if ok {
			out = append(out, side)
		}
	}
	return out, nil
}

// chargedFaces lists owner's faces in topobuild.Faces' order, and charges each shell and each face.
func chargedFaces(owner *topo.Body, budget *proofbound.WorkBudget) ([]*topo.Face, error) {
	var out []*topo.Face
	for _, lump := range owner.Lumps {
		for _, shell := range lump.Shells {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			for _, face := range shell.Faces {
				if err := budget.Step(); err != nil {
					return nil, err
				}
				out = append(out, face)
			}
		}
	}
	return out, nil
}

// lostPointSearch looks for a tip of round's walls that the true result holds on its boundary and the held one nowhere near.
type lostPointSearch struct {
	ctx    context.Context //nolint:containedctx // The search runs within one LostCutPoint call.
	round  roundPrism
	reach  float64
	result *facetedrecord.Payload
	budget *proofbound.WorkBudget
}

// beyond asks every arc whose tip lies a little outside the half-space n·(x − o) <= 0 that holds the other operand. Outside
// that operand the Cut leaves round's wall as it is, so the tip is on the true boundary. proven, where given, proves for
// the tip's place in the world what the caller has not proven yet; it is asked only before a refusal.
func (s *lostPointSearch) beyond(o, n [3]*big.Rat, proven func(proofbound.IvVec3) (bool, error)) error {
	if err := s.budget.SpendWork(exactLostPointWork); err != nil {
		return err
	}
	support, ok := sectionSupport(s.round.prism, meshbool.CapSide{O: o, N: n})
	if !ok {
		return nil
	}
	near := support.window(s.reach, n)
	for i := range s.round.arcs {
		if err := s.budget.Step(); err != nil {
			return err
		}
		arc := &s.round.arcs[i]
		if !near.holds(arc) {
			continue
		}
		if err := s.budget.SpendWork(exactLostPointWork); err != nil {
			return err
		}
		p, ok := arc.tip(support)
		if !ok || support.over(p).Lo.Sign() <= 0 {
			continue
		}
		if err := s.ask(arc, p, proven); err != nil {
			return err
		}
	}
	return nil
}

// ask refuses when the tip p of arc, at one of three heights, is proven to be on the true boundary and far from every
// facet.
func (s *lostPointSearch) ask(arc *roundArc, p [2]proofbound.RatInterval,
	proven func(proofbound.IvVec3) (bool, error)) error {
	alone, err := s.round.alone(arc, p, s.budget)
	if err != nil || !alone {
		return err
	}
	misses, err := s.round.missesJunctions(p, s.budget)
	if err != nil || !misses {
		return err
	}
	for _, quarter := range [3]int64{2, 1, 3} {
		if err := s.budget.SpendWork(exactLostPointWork); err != nil {
			return err
		}
		at := s.round.lift(p, quarter)
		point, radius, ok := heldPoint(at)
		if !ok {
			continue
		}
		far, err := s.far(point, radius)
		if err != nil {
			return err
		}
		if !far {
			continue
		}
		if proven != nil {
			ok, err := proven(at)
			if err != nil {
				return err
			}
			if !ok {
				continue
			}
		}
		if err := s.ctx.Err(); err != nil {
			return err
		}
		what := "the cut result is empty"
		if s.result != nil {
			what = fmt.Sprintf("no facet of the cut result lies within its bound of %g mm of it", s.result.MeshBound)
		}
		return meshbool.ExpectedBoolean(meshbool.BooleanExpectedContact, fmt.Errorf(
			"%w: the first operand's round wall keeps its tip near %v past a flat side of the second, but %s", decaderr.ErrUnsupported, point, what))
	}
	return nil
}

// far reports whether every facet of the result is proven farther from the points within radius of p than the result's
// bound allows. A result without facets is far from every point. A facet that cannot be read is not.
func (s *lostPointSearch) far(p r3.Vec, radius float64) (bool, error) {
	if s.result == nil {
		return true, nil
	}
	limit := proofbound.AbsSumUpper(s.result.MeshBound, radius)
	if !(s.result.MeshBound >= 0) || proofbound.IsNonFinite(limit) || len(s.result.Tris) == 0 {
		return false, nil
	}
	square := new(big.Rat)
	if exact := proof.FloatRat(limit); exact != nil {
		square.Mul(exact, exact)
	}
	for _, tri := range s.result.Tris {
		if err := s.budget.Step(); err != nil {
			return false, err
		}
		var corners [3]r3.Vec
		for k, v := range tri {
			if v < 0 || v >= len(s.result.Verts) || !proofbound.FiniteVec(s.result.Verts[v]) {
				return false, nil
			}
			corners[k] = s.result.Verts[v]
		}
		if axisGap(p, corners) > limit {
			continue
		}
		if err := s.budget.SpendWork(exactLostPointWork); err != nil {
			return false, err
		}
		distance, err := pointquery.MeshDistanceSquared(s.ctx, p, corners[:], [][3]int{{0, 1, 2}})
		if err != nil {
			if cancelled := s.ctx.Err(); cancelled != nil {
				return false, cancelled
			}
			return false, nil
		}
		if distance.Cmp(square) <= 0 {
			return false, nil
		}
	}
	return true, nil
}

// axisGap is a lower bound of the distance from p to the triangle: the largest gap to its box along one axis, rounded down.
func axisGap(p r3.Vec, corners [3]r3.Vec) float64 {
	gap := func(x, a, b, c float64) float64 {
		return max(0, proof.NextDown(min(a, b, c)-x), proof.NextDown(x-max(a, b, c)))
	}
	return max(gap(p.X, corners[0].X, corners[1].X, corners[2].X), gap(p.Y, corners[0].Y, corners[1].Y, corners[2].Y),
		gap(p.Z, corners[0].Z, corners[1].Z, corners[2].Z))
}

// heldPoint is the float middle of the box and an upper bound on its distance from every point of it. The middle is rounded,
// so on each axis the distance is taken to the farther end, not as half the width.
func heldPoint(box proofbound.IvVec3) (r3.Vec, float64, bool) {
	var middle [3]float64
	sum := new(big.Rat)
	for i, iv := range box {
		mid := proofbound.RatAdd(iv.Lo, iv.Hi)
		middle[i], _ = mid.Quo(mid, big.NewRat(2, 1)).Float64()
		at := proof.FloatRat(middle[i])
		if at == nil {
			return r3.Vec{}, 0, false
		}
		off := proofbound.IntervalAbsUpper(proofbound.IntervalSub(iv, proofbound.PointInterval(at)))
		sum.Add(sum, proofbound.RatMul(off, off))
	}
	radius := proofbound.RatSqrtUp(sum)
	return r3.NewVec(middle[0], middle[1], middle[2]), radius, !proofbound.IsNonFinite(radius)
}

// over encloses the support's value on the place p of the section.
func (s wallSupport) over(p [2]proofbound.RatInterval) proofbound.RatInterval {
	return proofbound.IntervalAdd(proofbound.PointInterval(s.d),
		proofbound.IntervalAdd(proofbound.IntervalScale(p[0], s.u), proofbound.IntervalScale(p[1], s.v)))
}

// floatWindow finds in floats the arcs whose tip lies just past a support line. It is a search filter with slack for the
// rounding of its own steps: what it leaves out keeps the Cut's own answer.
type floatWindow struct{ u, v, d, slope, reach float64 }

// window admits tips up to reach millimetres from the plane, whose world normal n the support's values are scaled by.
func (s wallSupport) window(reach float64, n [3]*big.Rat) floatWindow {
	u, _ := s.u.Float64()
	v, _ := s.v.Float64()
	d, _ := s.d.Float64()
	length, _ := capplane.Dot(n, n).Float64()
	return floatWindow{u: u, v: v, d: d, slope: math.Sqrt(float64(u*u) + float64(v*v)), reach: float64(reach * math.Sqrt(length))}
}

// holds reports whether the tip of arc in the direction (u, v) lies from the line to reach past it.
func (w floatWindow) holds(arc *roundArc) bool {
	x, y := float64(w.u*arc.center.U), float64(w.v*arc.center.V)
	rise := float64(w.slope * arc.reach)
	at := w.d + x + y + rise
	slack := float64(0x1p-40 * (math.Abs(w.d) + math.Abs(x) + math.Abs(y) + rise))
	return at > -slack && at < w.reach+slack
}

// flatPrism is a straight prism whose recorded section is the one it denotes.
type flatPrism struct {
	body    *topo.Body
	prism   prismrecord.Payload
	profile momentinput.Profile
}

func straightPrism(body *topo.Body) (flatPrism, bool) {
	pp, ok := body.Payload.(prismrecord.Payload)
	if !ok || pp.SurfaceResult || pp.SectionDelta != 0 {
		return flatPrism{}, false
	}
	// A line that supports the outer loop supports the section, so the holes have no say.
	return flatPrism{body: body, prism: pp, profile: momentinput.Profile{Outer: pp.Profile.Outer}}, true
}
