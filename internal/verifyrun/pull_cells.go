package verifyrun

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// This file reads a pull as what its three numbers can state about a body that was moved rigidly
// (agent-docs/mesh-wall-survey-design.md §9). A turn's matrix is rounded, so neither it nor the caller's vector states the
// turned axis exactly.

const (
	// pullRound is how far each number of a pull may lie from the direction it states, relative to the pull's length: the
	// rounding of an angle within one turn, half the step between float64 numbers near 2*pi. A turn by 180 degrees holds
	// 1.2e-16 where the true matrix holds zero, and one by 270 degrees 1.8e-16.
	pullRound = 0x1p-51
	// rigidDefect is the largest orthonormality defect read as the rounding of a rotation. One turn leaves up to about
	// 2^-47, and a chain of turns a little more each.
	rigidDefect = 0x1p-44
	// maxPullTries is how many directions of the record's own are compared with a pull. Only directions within about a
	// twenty-thousandth of a radian of it count, so a part has one or two.
	maxPullTries = 8
)

// movedRecord is an exact record in its own coordinates with the map that places it. The body it states is the record
// turned by the rotation Q that the map rounds, its polar factor, which lies within defect of the map.
type movedRecord struct {
	own    topo.Payload
	m      [3][3]*big.Rat
	walls  []r3.Vec // the directions and normals of its straight walls
	defect float64
}

// rigidlyMoved reads payload so. ok is false for a record with no form in its own coordinates and for a map with a larger
// defect than turns leave. An r3.Transform holds no scale or shear, so a map with a small one is a rounded motion.
func rigidlyMoved(payload topo.Payload) (movedRecord, bool) {
	return movedIn(payload, false)
}

// ownBlend reads a cap blend or a BRep with blend bands as rigidlyMoved reads other records. Its band patches take a
// second build (ownView), so it is read so only where the placed faces leave the answer open.
func ownBlend(payload topo.Payload) (movedRecord, bool) {
	switch pl := payload.(type) {
	case capblend.Payload:
	case breprecord.Payload:
		if len(pl.LoopBands) == 0 {
			return movedRecord{}, false
		}
	default:
		return movedRecord{}, false
	}
	return movedIn(payload, true)
}

func movedIn(payload topo.Payload, blends bool) (movedRecord, bool) {
	own, m, walls, ok := inOwnAxes(payload, blends)
	if !ok {
		return movedRecord{}, false
	}
	charge, err := massmoment.MapChargeOf(m)
	return movedRecord{own: own, m: m, walls: walls, defect: charge.Stretch}, err == nil && charge.Stretch <= rigidDefect
}

// rigidPull answers the pull question for the body moved rigidly. In the record's own coordinates a direction c frees or
// blocks the record exactly as Q*c does that body. So the body is free where one of the directions the pull states is
// proven free there. Otherwise it is judged by the given numbers, taken exactly where the map is exact. Under a rounded map
// the first of those directions stands for them, and a face counts as opposed only where it stays so for every direction
// that near. Rays look for a face the body blocks.
func rigidPull(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body, r movedRecord, pull r3.Vec) (undercutOutcome, error) {
	work := uint64(len(r.walls) + len(topobuild.Faces(b)))
	if _, err := budget.StepN(work); err != nil {
		return undercutOutcome{}, err
	}
	tries := r.stated(pull)
	if len(tries) == 0 {
		return undercutOutcome{}, nil
	}
	view, err := ownView(ctx, b, r.own)
	if err != nil || view.body == nil {
		return undercutOutcome{}, err
	}
	cleared := false
	for _, c := range tries {
		if _, err := budget.StepN(work); err != nil {
			return undercutOutcome{}, err
		}
		out, err := normalRule(ctx, budget, view.body, view.own, c, 0)
		if err != nil {
			return undercutOutcome{}, err
		}
		if !out.clear() {
			continue
		}
		if b.Kind != topo.BodySolid {
			return out, nil
		}
		if free, err := provenFree(ctx, budget, view.body, view.own, c, view.along(pull, c)); err != nil || free {
			return out, err
		}
		cleared = true
	}
	// Three numbers off by pullRound each turn a vector by less than twice that, and so with the defect.
	judged, allow := tries[0], 2*(pullRound+r.defect)
	if r.defect == 0 {
		judged, allow = mapBack(r.m, pull), 0 // such a map only swaps axes and signs
	} else if cleared {
		return blockedByRays(ctx, budget, mesher, b, pull, r.defect, undercutOutcome{})
	}
	if _, err := budget.StepN(work); err != nil {
		return undercutOutcome{}, err
	}
	out, err := normalRule(ctx, budget, view.body, view.own, judged, allow)
	if err != nil {
		return undercutOutcome{}, err
	}
	var matched bool
	if out.faces, matched = view.faces(out.faces); !matched {
		return undercutOutcome{}, nil
	}
	if out.clear() {
		return blockedByRays(ctx, budget, mesher, b, pull, r.defect, undercutOutcome{})
	}
	if _, stacked := b.Payload.(stackedrecord.Payload); stacked && !out.ok {
		return blockedByRays(ctx, budget, mesher, b, pull, r.defect, out)
	}
	return out, nil
}

// ownBody is the body and record the normal rule reads for a record in its own coordinates.
type ownBody struct {
	body *topo.Body
	own  topo.Payload
	of   map[*topo.Face]*topo.Face // body's faces to those of the judged body; nil where they are the same
}

// ownView is b for a record that the normal rule reads from the record alone. A cap blend and a BRep with bands have band
// patches that are read from built faces, so for them it is a throwaway build of the record in its own coordinates.
func ownView(ctx context.Context, b *topo.Body, own topo.Payload) (ownBody, error) {
	env := topo.Env{Doc: &topo.Document{}, Ref: b.Origin.Producer, Alloc: revolveboretess.ScratchAlloc{}}
	var built *topo.Body
	var err error
	switch pl := own.(type) {
	case capblend.Payload:
		built, err = capblend.Build(ctx, env, pl)
	case breprecord.Payload:
		if len(pl.LoopBands) == 0 {
			return ownBody{body: b, own: own}, nil
		}
		if built, err = breprecord.Build(ctx, env, pl); err == nil {
			// The build states the patches of the record it was given.
			own = built.Payload
		}
	default:
		return ownBody{body: b, own: own}, nil
	}
	if err != nil {
		// A build that is refused leaves the record unread here; only a cancelled call fails.
		return ownBody{}, ctx.Err()
	}
	of, ok := matchFaces(topobuild.FacesByRole(built), topobuild.FacesByRole(b))
	// Every face of one body has its own counterpart in the other, or nothing read on the build speaks for the body.
	if n := len(topobuild.Faces(built)); !ok || len(of) != n || len(topobuild.Faces(b)) != n {
		return ownBody{}, nil
	}
	return ownBody{body: built, own: own, of: of}, nil
}

// matchFaces pairs the faces of two bodies by role. ok is false where a role of one has no face in the other, where one
// face's roles name different counterparts, and where two faces name the same one.
func matchFaces(from, to map[string]*topo.Face) (map[*topo.Face]*topo.Face, bool) {
	of, back := map[*topo.Face]*topo.Face{}, map[*topo.Face]*topo.Face{}
	for role, f := range from {
		g := to[role]
		if g == nil || of[f] != nil && of[f] != g || back[g] != nil && back[g] != f {
			return nil, false
		}
		of[f], back[g] = g, f
	}
	return of, true
}

// along is the direction the faces of v.body are read against: the pull in the world for the judged body, and c for a
// build in the record's own coordinates.
func (v ownBody) along(pull, c r3.Vec) r3.Vec {
	if v.of == nil {
		return pull
	}
	return c
}

// faces names the judged body's faces for those of v.body. ok is false where one has no face of the same role.
func (v ownBody) faces(listed []*topo.Face) ([]*topo.Face, bool) {
	if v.of == nil || listed == nil {
		return listed, true
	}
	out := make([]*topo.Face, 0, len(listed))
	for _, f := range listed {
		g := v.of[f]
		if g == nil {
			return nil, false
		}
		out = append(out, g)
	}
	return out, true
}

// stated lists directions c in own coordinates whose Q*c the pull states: the axes of the sketch plane and the straight
// walls and their normals, because a part comes free along one of those or along a whole range of directions, and then
// the pull itself, taken back by the map and rounded. No two of them run the same way, and beyond maxPullTries the
// record's own directions are left out, which loses at most a proof.
func (r movedRecord) stated(pull r3.Vec) []r3.Vec {
	dir, ok := pull.Normalize()
	if !ok {
		return nil
	}
	local := mapBack(r.m, pull) // an unmoved record keeps the caller's own numbers
	unit, ok := local.Normalize()
	if !ok {
		local = mapBack(r.m, dir)
		unit = local
	}
	var seen, out []r3.Vec
	try := func(c r3.Vec) {
		if slices.ContainsFunc(seen, func(x r3.Vec) bool { return sameWay(x, c) }) {
			return
		}
		seen = append(seen, c)
		if states(pull, r.m, c) {
			out = append(out, c)
		}
	}
	for _, c := range append([]r3.Vec{{X: 1}, {Y: 1}, {Z: 1}}, r.walls...) {
		if len(seen) == maxPullTries {
			break
		}
		// c keeps its own length: a unit vector along a slanted wall is seldom exactly along it.
		along, size := c.Dot(unit), c.Len()
		if along < 0 {
			c, along = c.Scale(-1), -along
		}
		// This only skips directions that are far off; states decides.
		if size != 0 && along >= (1-1e-9)*size {
			try(c)
		}
	}
	try(local)
	return out
}

// sameWay reports whether a and b, which run within a right angle of each other, are exactly parallel.
func sameWay(a, b r3.Vec) bool {
	if a == b {
		return true
	}
	p, okP := proofbound.IvVec3Of(a)
	q, okQ := proofbound.IvVec3Of(b)
	return okP && okQ && proofbound.IvVec3NormSq(proofbound.IvVec3Cross(p, q)).Hi.Sign() == 0
}

// inOwnAxes is payload stated in its own coordinates, with no placement; the exact map from those to the world, by rows;
// and the directions of its straight walls and their normals. ok is false for a record whose survey reads the placed
// body.
func inOwnAxes(payload topo.Payload, blends bool) (topo.Payload, [3][3]*big.Rat, []r3.Vec, bool) {
	flat, err := r3.NewFrame(r3.Vec{}, r3.Vec{X: 1}, r3.Vec{Y: 1})
	if err != nil {
		return nil, [3][3]*big.Rat{}, nil, false
	}
	frame, xform := flat, payload.Transform()
	var loops []sectionrecord.LoopRecord
	var own topo.Payload
	switch pl := payload.(type) {
	case prismrecord.Payload:
		frame, loops = pl.Frame, append(loops, pl.Profile.Outer)
		loops = append(loops, pl.Profile.Holes...)
		pl.Frame, pl.Xform = flat, r3.Identity()
		own = pl
	case stackedrecord.Payload:
		frame = pl.Frame
		for _, slab := range pl.Slabs {
			for _, region := range slab.Regions {
				loops = append(append(loops, region.Outer), region.Holes...)
			}
		}
		pl.Frame, pl.Xform = flat, r3.Identity()
		own = pl
	case cupwall.Payload:
		view := pl.View()
		frame, loops = view.Frame, append(loops, view.Outer.Outer)
		pl.Stack.Frame, pl.Stack.Xform = flat, r3.Identity()
		own = pl
	case revolveplan.Payload:
		// A turned body has no straight wall that faces one way but its flats and caps, and those square to its axis.
		frame = pl.Frame
		loops = append(loops, sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
			sectionrecord.LineSeg{End: sectionrecord.Point2{U: pl.Ax.DU, V: pl.Ax.DV}, TEnd: 1}}})
		pl.Frame, pl.Xform = flat, r3.Identity()
		own = pl
	case capblend.Payload:
		if !blends {
			return nil, [3][3]*big.Rat{}, nil, false
		}
		frame, loops = pl.Frame, append(loops, pl.Profile.Outer)
		loops = append(loops, pl.Profile.Holes...)
		pl.Frame, pl.Xform = flat, r3.Identity()
		own = pl
	case breprecord.Payload:
		if len(pl.LoopBands) != 0 && !blends || pl.BossShell != nil || pl.PocketShell != nil {
			return nil, [3][3]*big.Rat{}, nil, false
		}
		pl.Xform = r3.Identity()
		own = pl
	default:
		return nil, [3][3]*big.Rat{}, nil, false
	}
	m, err := massmoment.PlaneMap(frame, xform)
	if err != nil {
		return nil, m, nil, false
	}
	var walls []r3.Vec
	for _, loop := range loops {
		for _, seg := range loop.Segments {
			if line, ok := seg.(sectionrecord.LineSeg); ok {
				u, v := line.End.U-line.Start.U, line.End.V-line.Start.V
				walls = append(walls, r3.Vec{X: u, Y: v}, r3.Vec{X: v, Y: -u})
			}
		}
	}
	return own, m, walls, true
}

// mapBack takes a world direction into own coordinates: the transpose of m, corrected once by what m then misses, which
// leaves the square of the defect, and rounded.
func mapBack(m [3][3]*big.Rat, v r3.Vec) r3.Vec {
	at, ok := massmoment.ExactVec(v)
	if !ok {
		return r3.Vec{}
	}
	back := func(x [3]*big.Rat) (out [3]*big.Rat) {
		for k := range 3 {
			out[k] = new(big.Rat)
			for i := range 3 {
				out[k].Add(out[k], new(big.Rat).Mul(m[i][k], x[i]))
			}
		}
		return out
	}
	c, missed := back(at), at
	for i := range 3 {
		missed[i] = new(big.Rat).Set(at[i])
		for k := range 3 {
			missed[i].Sub(missed[i], new(big.Rat).Mul(m[i][k], c[k]))
		}
	}
	more := back(missed)
	var held [3]float64
	for k := range 3 {
		held[k], _ = c[k].Add(c[k], more[k]).Float64()
	}
	return r3.Vec{X: held[0], Y: held[1], Z: held[2]}
}

// states reports whether pull states the direction Q*c, for the rotation Q that m rounds. It does where some positive
// multiple of m*c lies within pullRound times pull's length of pull in each coordinate, in exact numbers: the same
// multiple of Q*c then lies within that and the distance between Q and m, times its own length.
func states(pull r3.Vec, m [3][3]*big.Rat, c r3.Vec) bool {
	cs, okC := massmoment.ExactVec(c)
	ps, okP := massmoment.ExactVec(pull)
	if !okC || !okP {
		return false
	}
	square := new(big.Rat)
	for _, x := range ps {
		square.Add(square, new(big.Rat).Mul(x, x))
	}
	length, ok := proofbound.RatOf(proofbound.RatSqrtDown(square))
	if !ok {
		return false
	}
	reach := length.Mul(length, new(big.Rat).SetFloat64(pullRound))
	lo, hi := new(big.Rat), (*big.Rat)(nil)
	for i, given := range ps {
		at := new(big.Rat)
		for k, x := range cs {
			at.Add(at, new(big.Rat).Mul(m[i][k], x))
		}
		from, to := new(big.Rat).Sub(given, reach), new(big.Rat).Add(given, reach)
		if at.Sign() == 0 {
			if from.Sign() > 0 || to.Sign() < 0 {
				return false
			}
			continue
		}
		from.Quo(from, at)
		to.Quo(to, at)
		if at.Sign() < 0 {
			from, to = to, from
		}
		if from.Cmp(lo) > 0 {
			lo = from
		}
		if hi == nil || to.Cmp(hi) < 0 {
			hi = to
		}
	}
	return hi != nil && hi.Sign() > 0 && lo.Cmp(hi) <= 0
}
