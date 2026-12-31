package booleaneval

import (
	"context"
	"math"
	"sync"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolshift"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// This file holds two operands' copies of one cone apart (agent-docs/shared-cone-join-design.md). Two bodies trimmed
// by one cone hold it as different flat triangles, which cross at tiny angles. The join moves the second operand's
// copy off the first's by a very small distance, and charges that distance to every bound of the moved mesh.

const (
	// sharedConeTolerance (mm) selects two cone tags as one cone. It proves nothing: the move is charged in full.
	sharedConeTolerance = 1e-5
	// sharedConeChord is the share of the ordinary chord a fresh operand is meshed at. The finer chord pays for the
	// volume the move sweeps.
	sharedConeChord = 0.8
	// sharedConeMargin is how much farther than the separating distance the copy moves.
	sharedConeMargin = 1.1
	// sharedConeVolumeLimit is the largest share of the two operands' summed volume error that the move may add without a
	// comparison with the ordinary meshes (chargeMoved).
	sharedConeVolumeLimit = 0.02
)

// tagCone is a cone tag read for its signed distance: apex, axis and the half-angle's sine and cosine.
type tagCone struct {
	apex, axis r3.Vec
	sin, cos   float64
}

func tagConeOf(f *topo.Face) (tagCone, bool) {
	tag, ok := f.Surface.(surfacegeom.Cone)
	if !ok {
		return tagCone{}, false
	}
	half, err := tag.HalfAngle.In(units.Radian)
	if err != nil {
		return tagCone{}, false
	}
	radius, err := tag.Radius.In(units.Millimeter)
	if err != nil {
		return tagCone{}, false
	}
	c := tagCone{axis: tag.Axis, sin: math.Sin(half), cos: math.Cos(half)}
	if !(c.sin > 0 && c.cos > 0) {
		return tagCone{}, false
	}
	c.apex = tag.Origin.Sub(c.axis.Scale(radius * c.cos / c.sin))
	return c, proofbound.FiniteVec(c.apex)
}

// near reports whether c and o are one cone to within sharedConeTolerance.
func (c tagCone) near(o tagCone) bool {
	return c.apex.Sub(o.apex).Len() < sharedConeTolerance && c.axis.Sub(o.axis).Len() < sharedConeTolerance &&
		math.Abs(c.sin-o.sin) < sharedConeTolerance && math.Abs(c.cos-o.cos) < sharedConeTolerance
}

// outward is the direction in which v's signed distance from the cone's surface line, taken in v's own half-plane,
// grows. It is a float reading that chooses a move and proves nothing: coneRange proves what the move did.
func (c tagCone) outward(v r3.Vec) r3.Vec {
	w := v.Sub(c.apex)
	h := w.Dot(c.axis)
	radial := w.Sub(c.axis.Scale(h))
	rho := radial.Len()
	if rho == 0 {
		return c.axis.Scale(-c.sin)
	}
	return radial.Scale(c.cos / rho).Sub(c.axis.Scale(c.sin))
}

// sharedConePair is one face of each operand that lie on one cone and face the same way.
type sharedConePair struct {
	a, b *topo.Face
	cone tagCone
}

func sharedConePairs(a, b *topo.Body) []sharedConePair {
	type tagged struct {
		face *topo.Face
		cone tagCone
	}
	var second []tagged
	for _, f := range topobuild.Faces(b) {
		if c, ok := tagConeOf(f); ok {
			second = append(second, tagged{face: f, cone: c})
		}
	}
	if len(second) == 0 {
		return nil
	}
	var pairs []sharedConePair
	for _, f := range topobuild.Faces(a) {
		c, ok := tagConeOf(f)
		if !ok {
			continue
		}
		for _, o := range second {
			if c.near(o.cone) {
				pairs = append(pairs, sharedConePair{a: f, b: o.face, cone: c})
			}
		}
	}
	return pairs
}

// sharedConeMesher hands out the operands with the second one's copy of each shared cone moved. It names what it needs
// to build the meshes again, so the check a result carries holds no mesh. held is set only while the join runs.
type sharedConeMesher struct {
	OperandMesher
	op             meshbool.OperationKind
	a, b           *topo.Body
	chordA, chordB float64
	pairs          []sharedConePair
	held           *sharedConeMove
	// ordinary reads the summed volume error of the two operands' ordinary meshes.
	ordinary func() (float64, error)
}

func (*sharedConeMesher) movesOperand() {}

// sharedConeMove is the second operand with its copies moved. unmoved is its own mesh and distance the longest move of
// a vertex. apart names the face pairs whose facets the move proved apart.
type sharedConeMove struct {
	mesh, unmoved *topo.Mesh
	restating     bool
	distance      float64
	apart         map[[2]*topo.Face]struct{}
}

// TessellateOperand meshes either operand at the join's own chord, unmoved. evaluate reads the moved copy from move.
func (m *sharedConeMesher) TessellateOperand(ctx context.Context, body *topo.Body, _ float64) (*topo.Mesh, bool, error) {
	chord := m.chordA
	if body == m.b {
		chord = m.chordB
	}
	return m.OperandMesher.TessellateOperand(ctx, body, chord)
}

// move returns the moved second operand. It returns errShiftDeclined when nothing needs a move or none is worth its charge.
func (m *sharedConeMesher) move(ctx context.Context, ma *topo.Mesh) (*sharedConeMove, error) {
	if m.held != nil {
		return m.held, nil
	}
	mb, restating, err := m.TessellateOperand(ctx, m.b, m.chordB)
	if err != nil {
		return nil, err
	}
	move, err := separateSharedCones(ctx, m.op, ma, mb, m.pairs, m.ordinary)
	if err != nil {
		return nil, err
	}
	move.restating = restating
	return move, nil
}

// sharedConeJoin evaluates the pair with the copies of its shared cones held apart. ok is false when the operands share
// no cone, or the attempt gives no result: the caller then evaluates the pair as it does any other. It is a modeling
// operation's alone. A pair that Verify reads builds no body, so it keeps its own reading.
func sharedConeJoin(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher,
	chordScale float64) (Evaluation, bool, error) {
	if !leavesGates(ctx, nil, nil) || boolshift.EarlierMoveOf(ctx).Distance > 0 {
		return Evaluation{}, false, nil
	}
	// evaluate knows a mesher that moves or trims an operand by its type, which a wrapper would hide.
	if _, circular := meshes.(*circleWallMesher); circular || movesOperand(meshes) {
		return Evaluation{}, false, nil
	}
	pairs := sharedConePairs(a, b)
	if len(pairs) == 0 {
		return Evaluation{}, false, nil
	}
	outer := ctx
	trialCtx, trial := booloperand.WithMeshTrial(ctx)
	ev, err := func(ctx context.Context) (Evaluation, error) {
		m := &sharedConeMesher{OperandMesher: meshes, op: op, a: a, b: b, pairs: pairs}
		tolMM, dPair, err := booloperand.PairChord(ctx, a, b)
		if err != nil {
			return Evaluation{}, err
		}
		tolMM *= chordScale
		diam := chordDiameter(ctx, op, a, b, dPair)
		cutTarget := op == meshbool.OpCut && spansTarget(a, b)
		if m.chordA, err = sharedConeChordOf(ctx, a, tolMM, diam, chordScale, cutTarget); err != nil {
			return Evaluation{}, err
		}
		if m.chordB, err = sharedConeChordOf(ctx, b, tolMM, diam, chordScale, false); err != nil {
			return Evaluation{}, err
		}
		m.ordinary = sync.OnceValues(func() (float64, error) {
			return ordinaryVolumeError(outer, a, b, meshes, tolMM, diam, chordScale, cutTarget)
		})
		ma, _, err := m.TessellateOperand(ctx, a, m.chordA)
		if err != nil {
			return Evaluation{}, err
		}
		if m.held, err = m.move(ctx, ma); err != nil {
			return Evaluation{}, err
		}
		if m.held == nil {
			return Evaluation{}, errShiftDeclined
		}
		defer func() { m.held = nil }()
		return evaluate(ctx, op, a, b, m, chordScale, nil, nil, &operandTwins{}, nil, nil, nil, nil, 0)
	}(trialCtx)
	ctxErr := ctx.Err()
	trial.End(err == nil && ctxErr == nil)
	if ctxErr != nil {
		return Evaluation{}, false, ctxErr
	}
	return ev, err == nil, nil
}

// ordinaryVolumeError is the summed volume error of the meshes the ordinary evaluation of a and b starts from. It makes
// them in a trial of their own that it drops, so the join's result rests on neither.
func ordinaryVolumeError(ctx context.Context, a, b *topo.Body, meshes OperandMesher, tolMM, diam, scale float64,
	cutTarget bool) (float64, error) {
	ctx, trial := booloperand.WithMeshTrial(ctx)
	defer trial.End(false)
	sum := 0.0
	for k, body := range [2]*topo.Body{a, b} {
		chord, err := evaluationOperandChord(ctx, body, tolMM, diam, scale, cutTarget && k == 0, nil)
		if err != nil {
			return 0, err
		}
		m, _, err := meshes.TessellateOperand(ctx, body, chord)
		if err != nil {
			return 0, err
		}
		sum += m.SummedSymDiff()
	}
	return sum, nil
}

// sharedConeChordOf is the chord the join meshes body at: finer than the pair's own, except for a body that restates a
// held mesh, which no chord refines.
func sharedConeChordOf(ctx context.Context, body *topo.Body, tolMM, diam, scale float64, cutTarget bool) (float64, error) {
	chord, err := evaluationOperandChord(ctx, body, tolMM, diam, scale, cutTarget, nil)
	if err != nil {
		return 0, err
	}
	if _, restating := booloperand.HeldFloor(body); restating {
		return chord, nil
	}
	return max(chord*sharedConeChord, min(chord, booloperand.ChordShare(ctx, body).Floor*scale)), nil
}

// separateSharedCones moves mb's facets of each pair's face off ma's. A Union moves them into the first body, so the
// first body's copy stays on the outside. A Cut moves the tool's out past the target's face, and an Intersect moves
// the second operand's out, so that the first body's copy bounds the result.
//
// It returns errShiftDeclined when no pair needs a move, a move does not part the facets, or chargeMoved finds the move
// not worth its charge.
func separateSharedCones(ctx context.Context, op meshbool.OperationKind, ma, mb *topo.Mesh,
	pairs []sharedConePair, ordinary func() (float64, error)) (*sharedConeMove, error) {
	budget := proofbound.NewWorkBudget(ctx)
	facetsA, err := facetsOfPairs(budget, ma, pairs, func(p sharedConePair) *topo.Face { return p.a })
	if err != nil {
		return nil, err
	}
	facetsB, err := facetsOfPairs(budget, mb, pairs, func(p sharedConePair) *topo.Face { return p.b })
	if err != nil {
		return nil, err
	}
	type meeting struct {
		pair   sharedConePair
		ta, tb []int
		a      coneRange
		pad    float64
		up     bool
	}
	var meetings []meeting
	moves := map[int]r3.Vec{}
	for _, p := range pairs {
		pad := 4 * proofbound.AbsSumUpper(ma.FaceBound[p.a], mb.FaceBound[p.b])
		ta, tb, err := facetsWithin(budget, ma, facetsA[p.a], mb, facetsB[p.b], pad)
		if err != nil {
			return nil, err
		}
		if len(ta) == 0 {
			continue
		}
		sideA, sideB := facing(ma, ta, p.cone), facing(mb, tb, p.cone)
		if sideA == 0 || sideA != sideB {
			continue
		}
		// Moving out compares the first body's upper end with the second one's lower end, and moving in the reverse.
		m := meeting{pair: p, ta: ta, tb: tb, pad: pad, up: (sideA > 0) == (op != meshbool.OpUnion)}
		if m.a, err = coneRangeOf(budget, ma.Vertices, ma.Triangles, ta, p.cone, !m.up); err != nil {
			return nil, err
		}
		b, err := coneRangeOf(budget, mb.Vertices, mb.Triangles, tb, p.cone, m.up)
		if err != nil {
			return nil, err
		}
		gap := b.hi - m.a.lo
		if m.up {
			gap = m.a.hi - b.lo
		}
		meetings = append(meetings, m)
		if gap <= 0 {
			continue
		}
		d := sharedConeMargin * gap
		if !(2*d <= pad) {
			return nil, errShiftDeclined
		}
		if !m.up {
			d = -d
		}
		moved := map[int]struct{}{}
		for _, t := range tb {
			for _, v := range mb.Triangles[t] {
				if _, done := moved[v]; done {
					continue
				}
				moved[v] = struct{}{}
				n := p.cone.outward(mb.Vertices[v])
				moves[v] = moves[v].Add(n.Scale(d))
			}
		}
	}
	if len(moves) == 0 {
		return nil, errShiftDeclined
	}
	out, err := chargeMoved(budget, mb, moves, ma.SummedSymDiff(), ordinary)
	if err != nil {
		return nil, err
	}
	out.apart = make(map[[2]*topo.Face]struct{}, len(meetings))
	for _, m := range meetings {
		// Facets that are not near are pad apart, more than any vertex moved.
		if !(2*out.distance <= m.pad) {
			return nil, errShiftDeclined
		}
		b, err := coneRangeOf(budget, out.mesh.Vertices, mb.Triangles, m.tb, m.pair.cone, m.up)
		if err != nil {
			return nil, err
		}
		if m.up && !(b.lo > m.a.hi) || !m.up && !(b.hi < m.a.lo) {
			return nil, errShiftDeclined
		}
		out.apart[[2]*topo.Face{m.pair.a, m.pair.b}] = struct{}{}
	}
	return out, nil
}

// facetsOfPairs lists m's facets of each face that of names in pairs.
func facetsOfPairs(budget *proofbound.WorkBudget, m *topo.Mesh, pairs []sharedConePair,
	of func(sharedConePair) *topo.Face) (map[*topo.Face][]int, error) {
	out := make(map[*topo.Face][]int, len(pairs))
	for _, p := range pairs {
		out[of(p)] = nil
	}
	for t, f := range m.Source {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if facets, named := out[f]; named {
			out[f] = append(facets, t)
		}
	}
	return out, nil
}

// facetsWithin returns the facets fa of ma and fb of mb whose boxes come within pad of one of the other list's. The
// grown box is rounded outward, so a facet left out is farther than pad from every facet of the other list. Each facet
// asks only whether the other list has such a box, since two copies of one cone can meet in millions of pairs.
func facetsWithin(budget *proofbound.WorkBudget, ma *topo.Mesh, fa []int, mb *topo.Mesh, fb []int,
	pad float64) ([]int, []int, error) {
	boxes := make([][2]r3.Vec, len(fb))
	for k, t := range fb {
		boxes[k] = meshbool.TriBox(mb.Vertices, mb.Triangles[t])
	}
	var ta, tb, stack []int
	var grown [][2]r3.Vec
	tree := meshbool.NewBoxTree(boxes)
	for _, t := range fa {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		box := meshbool.TriBox(ma.Vertices, ma.Triangles[t])
		box = [2]r3.Vec{
			{X: proof.NextDown(box[0].X - pad), Y: proof.NextDown(box[0].Y - pad), Z: proof.NextDown(box[0].Z - pad)},
			{X: proof.NextUp(box[1].X + pad), Y: proof.NextUp(box[1].Y + pad), Z: proof.NextUp(box[1].Z + pad)},
		}
		var near bool
		if near, stack = tree.Overlaps(stack, box); near {
			ta, grown = append(ta, t), append(grown, box)
		}
	}
	tree = meshbool.NewBoxTree(grown)
	for k, t := range fb {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		var near bool
		if near, stack = tree.Overlaps(stack, boxes[k]); near {
			tb = append(tb, t)
		}
	}
	return ta, tb, nil
}

// facing is +1 when facets of m face away from the cone's axis, -1 when they face it, and 0 when they disagree.
func facing(m *topo.Mesh, facets []int, c tagCone) int {
	side := 0
	for _, t := range facets {
		tri := m.Triangles[t]
		a, b, d := m.Vertices[tri[0]], m.Vertices[tri[1]], m.Vertices[tri[2]]
		n := c.outward(a.Add(b).Add(d).Scale(1.0 / 3))
		s := 1
		if b.Sub(a).Cross(d.Sub(a)).Dot(n) < 0 {
			s = -1
		}
		if side == 0 {
			side = s
		}
		if side != s {
			return 0
		}
	}
	return side
}
