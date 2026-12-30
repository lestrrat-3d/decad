package booleaneval

import (
	"cmp"
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// wideCornersKey holds the corners an earlier run looked so far around that it may have met an unread surface patch, a
// []meshbool.CornerReach. evaluate then reads the patches near them too, and all of them where the list is nil.
type wideCornersKey struct{}

// nearWideCorners is ctx for the next run.
func nearWideCorners(ctx context.Context, wide []meshbool.CornerReach) context.Context {
	if ctx.Value(wideCornersKey{}) != nil {
		wide = nil
	}
	return context.WithValue(ctx, wideCornersKey{}, wide)
}

// lateCornersKey makes a run test its rim corners only once its result is built.
type lateCornersKey struct{}

// rerunDoneError ends a mesh pass with what the run made again from inside it answered.
type rerunDoneError struct {
	ev  Evaluation
	err error
}

func (*rerunDoneError) Error() string { return "the run was made again from its mesh pass" }

// atNearCorner is ctx under which the mesh pass calls rerun once a corner of bmA is near a patch s left unread. evaluate
// makes the same test on the finished result; this one only saves building a result that the test then discards. rerun
// returns nil where the pass is to go on. A run that carries a work budget or draws on one several runs share keeps the
// later test alone, since the order of its steps changes what is left for each, as does one whose wide corners are read
// already.
func atNearCorner(ctx context.Context, s operandSurfaces, bmA *meshbool.BoolMesh, meshes OperandMesher,
	rerun func(wide []meshbool.CornerReach) error) context.Context {
	_, inset := meshes.(*radialInsetMesher)
	if inset || len(s.left) == 0 || ctx.Value(wideCornersKey{}) != nil || ctx.Value(lateCornersKey{}) != nil ||
		ctx.Value(torusSlabTrialKey{}) != nil || proofbound.CarriedWork(ctx) != nil {
		return ctx
	}
	return meshbool.WithCornerCheck(ctx, func() error {
		_, wide, apart, err := bmA.Corners.Clear(ctx, s.left, s.margin)
		if err != nil || apart {
			return err
		}
		return rerun(wide)
	})
}

// nearSurfaceShare of the largest coordinate is the least such distance: near rounding a patch bound is many times the
// facet bounds.
const nearSurfaceShare = 1e-6

// nearSurface times an edge's radius, or times the coarsest facet bound of the pair, is how close the other operand must
// come for an operation to read the operand's patches.
const nearSurface = 32

// surfacePoll is how many items a scan of a whole operand reads between two looks at its context.
const surfacePoll = 4096

// operandSurfaces is what one attempt did with its operands' surface patches.
type operandSurfaces struct {
	checks [2][]*topo.HeldCheck
	move   float64
	// left lists the edges whose patches the attempt did not read, and margin is how far the other operand stays from them
	// at least, past their radius.
	left   []topo.SurfacePatch
	margin float64
	// leftOf names, for each of left, its operand and its place among that operand's patches.
	leftOf [][2]int
	// refused says that a patch it did read has no bound, or that an operand does not list all its edges. The body of a result says so itself.
	refused bool
	// loose says that a patch it did read has a loose bound only, which the attempt left out of the facets' bounds.
	loose bool
	// whole says that the attempt read all the patches of an operand, and that they refuse. The pair's volume errors
	// then keep no places (evaluate). It says so for this attempt's own read, never for what someone read before.
	whole bool
}

// loosePatchesKey marks an attempt that takes loose patch bounds into the facets' bounds. An operation works on them
// only to prove a result empty: no body is left to say that the result rests on them.
type loosePatchesKey struct{}

// withLoosePatches is ctx for such an attempt.
func withLoosePatches(ctx context.Context) context.Context {
	return context.WithValue(ctx, loosePatchesKey{}, true)
}

func movedPatches(patches []topo.SurfacePatch, by float64) []topo.SurfacePatch {
	out := slices.Clone(patches)
	for i := range out {
		out[i].Radius, out[i].Bound = proofbound.AbsSumUpper(out[i].Radius, 2*by), proofbound.AbsSumUpper(out[i].Bound, by)
	}
	return out
}

// readNearSurfaces reads each surface patch of an operand that the other operand comes near, on its first use, and
// raises the bounds of the facets beside it. Whether it reads one depends on the held meshes only, and never on
// whether someone has read it before. b is moved by move.
func readNearSurfaces(ctx context.Context, a, b *topo.Body, bmA, bmB *meshbool.BoolMesh, move float64) (operandSurfaces, error) {
	s := operandSurfaces{move: move, checks: [2][]*topo.HeldCheck{a.SurfaceChecks(), b.SurfaceChecks()}}
	bms := [2]*meshbool.BoolMesh{bmA, bmB}
	// The scans below read whole operands and every edge, so they look at ctx as they go.
	for _, bm := range bms {
		for t, beta := range bm.FacetBound {
			if t%surfacePoll == 0 && ctx.Err() != nil {
				return s, ctx.Err()
			}
			s.margin = max(s.margin, nearSurface*beta)
		}
		for i, v := range bm.Verts {
			if i%surfacePoll == 0 && ctx.Err() != nil {
				return s, ctx.Err()
			}
			s.margin = max(s.margin, nearSurfaceShare*max(math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z)))
		}
	}
	wide, again := ctx.Value(wideCornersKey{}).([]meshbool.CornerReach)
	var edges [2][]topo.SurfacePatch
	for k, checks := range s.checks {
		edges[k] = movedPatches(topo.SurfaceEdges(checks), float64(k)*move)
		for _, e := range edges[k] {
			s.margin = max(s.margin, nearSurface*e.Radius)
		}
	}
	for k, body := range [2]*topo.Body{a, b} {
		checks := s.checks[k]
		if len(checks) == 0 {
			continue
		}
		s.refused = s.refused || topo.PartialSurface(checks)
		fp, _ := body.Payload.(facetedrecord.Payload)
		// A payload that does not place the patches itself says nothing about where on the body they lie.
		placed := !slices.ContainsFunc(checks, func(c *topo.HeldCheck) bool { return !slices.Contains(fp.HeldChecks, c) })
		var patches []topo.SurfacePatch
		var err error
		if placed && (!again || wide != nil) {
			near, nearErr := bms[1-k].NearEdges(ctx, edges[k], s.margin)
			if nearErr != nil {
				return s, nearErr
			}
			for i, e := range edges[k] {
				if err := ctx.Err(); err != nil && len(wide) > 0 {
					return s, err // Each edge is read against every wide corner.
				}
				near[i] = near[i] || slices.ContainsFunc(wide, func(w meshbool.CornerReach) bool { return w.Near(e, 5, s.margin) })
				if !near[i] {
					s.left, s.leftOf = append(s.left, e), append(s.leftOf, [2]int{k, i})
				}
			}
			read := ctx
			if ctx.Value(loosePatchesKey{}) == nil {
				read = topo.WithoutLoose(ctx)
			}
			patches, _, err = topo.SurfacePatchesOf(read, checks, near)
		} else if patches, err = topo.SurfacePatches(ctx, checks); err != nil {
			patches, _ = topo.StatedPatches(ctx, checks)
			s.whole = true
		}
		if err != nil {
			if ctx.Err() != nil {
				return s, ctx.Err()
			}
			// Without a bound the body is unproven, and the result says so. A loose bound is left out as well, and the
			// result says that too, unless this attempt is the one that proves a result empty.
			// A read that ended at a loose patch has not looked at the others, of which one may have no bound. Only an empty
			// result makes a difference between the two, and that one is decided again with the loose bounds taken in.
			if errors.Is(err, topo.ErrLoosePatch) {
				s.loose = true
				continue
			}
			if patches == nil {
				s.refused = true
				continue
			}
			if ctx.Value(loosePatchesKey{}) == nil {
				s.loose = true
				continue
			}
		}
		patches = movedPatches(patches, float64(k)*move)
		if placed {
			if err := bms[k].ApplyPatches(ctx, patches); err != nil {
				return s, err
			}
			continue
		}
		most := 0.0
		for _, p := range patches {
			most = max(most, p.Bound)
		}
		bms[k].RaiseFacets(func(int) float64 { return most })
	}
	return s, ctx.Err()
}

// rimsSettled reports that the bound of every rim corner of the operand body reaches its true corner. The corners of an
// analytic body are points of its record.
func rimsSettled(body *topo.Body) bool {
	fp, ok := body.Payload.(facetedrecord.Payload)
	return !ok || fp.RimsSettled()
}

// markUnplaced gives bm the marks of body's payload where mesh is its held one, and the reach the body states for them.
// A moved operand states no reach: growth moves the far end of a crease more than the held vertex.
func markUnplaced(body *topo.Body, mesh *topo.Mesh, bm *meshbool.BoolMesh, moved bool) {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok || !slices.Equal(mesh.Vertices, fp.Verts) {
		return
	}
	bm.Unplaced = fp.UnplacedVertices()
	if !moved {
		bm.UnplacedReach = fp.UnplacedReaches()
	}
}

// bindSurface gives payload the one check that states its surface patches, those of its operands and the ones of the
// operation's own edges, and marks the corners whose place nothing proves. quick asks for a check that Verify can answer
// without the patches' bounds (quickUnion).
func bindSurface(ctx context.Context, payload *facetedrecord.Payload, a, b *topo.Body, s operandSurfaces, window float64,
	wide []meshbool.CornerReach, round float64, bmA, bmB *meshbool.BoolMesh, dPair float64, quick bool) error {
	own := bmA.Along
	if own != nil {
		// This is the first step that asks for the creases, and only an attempt that got this far pays for them.
		if err := own.Follow(ctx); err != nil {
			return err
		}
	}
	if err := bindUnplaced(ctx, payload, own, round, bmA, bmB); err != nil {
		return err
	}
	if own == nil && len(s.checks[0])+len(s.checks[1]) == 0 {
		return nil
	}
	var edges []topo.SurfacePatch
	partial := topo.PartialSurface(s.checks[0]) || topo.PartialSurface(s.checks[1])
	for k, checks := range s.checks {
		edges = append(edges, movedPatches(topo.SurfaceEdges(checks), proofbound.AbsSumUpper(round, float64(k)*s.move))...)
	}
	if own != nil {
		found, all := own.Edges()
		partial = partial || !all
		edges = append(edges, movedPatches(found, round)...)
	}
	// kept are the operands as the attempt read them, for the patches it left unread.
	var kept [2]*meshbool.BoolMesh
	if len(s.left) > 0 {
		kept = [2]*meshbool.BoolMesh{bmA.Kept(), bmB.Kept()}
	}
	read := func(ctx context.Context, want []bool) ([]topo.SurfacePatch, error) {
		var operands [2][]topo.SurfacePatch
		var out []topo.SurfacePatch
		var most [2]float64
		// loose keeps the refusal of an operand whose patches all have a bound, one of them a loose one. The result states
		// them, and refuses as the operand does.
		var loose error
		for k, checks := range s.checks {
			patches, err := topo.SurfacePatches(ctx, checks)
			if err != nil {
				stated, ok := topo.StatedPatches(ctx, checks)
				if ctx.Err() != nil || !ok {
					return nil, err
				}
				patches, loose = stated, err
			}
			operands[k] = movedPatches(patches, float64(k)*s.move)
			for _, p := range operands[k] {
				most[k] = max(most[k], p.Bound)
			}
			out = append(out, movedPatches(operands[k], round)...)
		}
		// The operation left patches unread because the other operand stays clear of them. That has to hold for the true
		// solids too, and for every window it read.
		if apart, err := s.leftClear(ctx, kept, operands, most, window, wide); err != nil {
			return nil, err
		} else if !apart {
			return nil, meshbool.ErrUnprovenCorner()
		}
		if own != nil {
			patches, ok, err := own.Patches(ctx, operands, ownWant(want, len(out)))
			if err != nil {
				return nil, err
			}
			if !ok {
				return nil, meshbool.ErrUnprovenCorner()
			}
			asked := ownWant(want, len(out))
			out = append(out, movedPatches(patches, round)...)
			for i, p := range patches {
				if p.Loose && (asked == nil || asked[i]) {
					// A bound, but none an operation may work on: the check refuses and states its patches.
					return out, meshbool.ErrUnprovenCorner()
				}
			}
		}
		return out, loose
	}
	check := topo.NewSurfaceCheck(edges, read, slices.Concat(s.checks[0], s.checks[1]))
	check.Partial = partial
	if quick {
		// No patch enters the box of the Union, and its other readers need no more than that no patch refuses.
		check.SetQuick(own.Settle)
		payload.BindOperands([2]measurement.Box{a.Bounds, b.Bounds})
	}
	payload.HeldChecks = append(payload.HeldChecks, check)
	if wide := topo.PairWideBound(dPair, a, b); wide != nil {
		payload.BindLateWide(wide)
	} else {
		payload.BindLateWide(&topo.WideBound{Reach: math.MaxFloat64, Area: math.MaxFloat64})
	}
	return nil
}

// quickUnion reports whether the result is the Union of a and b where they stand, and neither has a surface patch or a
// corner without a place. Its true box is then the hull of theirs, and its patches are its own edges alone.
func quickUnion(op meshbool.OperationKind, moved bool, a, b *topo.Body, bmA *meshbool.BoolMesh) bool {
	if op != meshbool.OpUnion || moved || bmA.Along == nil || bmA.UnprovenCorner {
		return false
	}
	for _, body := range [2]*topo.Body{a, b} {
		if body.Wide != nil || body.LateWide != nil || body.AssumesCorner() || len(body.SurfaceChecks()) > 0 {
			return false
		}
	}
	return true
}

// leftClear reports whether every patch the attempt left unread stays clear of the other operand's true boundary, and of
// every window the attempt read. Near such a patch the operand's true boundary lies within the patch's own bound of the
// held one. The other operand's lies within a facet's bound of that facet, or within the largest bound of that operand's
// patches, most, since any of them may lie there. Where the margin the attempt kept does not hold both, the patch is read
// against the other operand again, as far as both reach, and against each wide window: kept holds the operands with the
// facet bounds the attempt read, wide the windows too large to count into window.
// Its only error is that of ctx.
func (s operandSurfaces) leftClear(ctx context.Context, kept [2]*meshbool.BoolMesh, operands [2][]topo.SurfacePatch, most [2]float64, window float64,
	wide []meshbool.CornerReach) (bool, error) {
	// far are the patches of each operand to read again, each with its reach added to its radius, so that one rebuild of the
	// other operand and one work total serve them all.
	var far [2][]topo.SurfacePatch
	for n, e := range s.left {
		k, i := s.leftOf[n][0], s.leftOf[n][1]
		if i >= len(operands[k]) {
			return false, ctx.Err()
		}
		reach := proofbound.AbsSumUpper(operands[k][i].Bound, most[1-k], 2*window)
		if reach < s.margin {
			continue
		}
		// A wide window was held margin and 4 times its reach away from e (CornerSurface.Clear). It must stay as far beyond
		// the longer reach.
		for from := 0; from < len(wide); from += surfacePoll {
			if err := ctx.Err(); err != nil {
				return false, err
			}
			part := wide[from:min(len(wide), from+surfacePoll)]
			if slices.ContainsFunc(part, func(w meshbool.CornerReach) bool { return w.Near(e, 4, reach) }) {
				return false, nil
			}
		}
		e.Radius = proofbound.AbsSumUpper(e.Radius, reach)
		far[k] = append(far[k], e)
	}
	for k, edges := range far {
		if len(edges) == 0 {
			continue
		}
		near, err := kept[1-k].KeptNearEdges(ctx, edges, 0)
		if err != nil || slices.Contains(near, true) {
			return false, ctx.Err()
		}
	}
	return true, ctx.Err()
}

// clear reports whether the patches the attempt left unread are too small to matter to a result that states no body, which
// no later read of a check could correct. It reads them.
func (s operandSurfaces) clear(ctx context.Context) (bool, error) {
	if len(s.left) == 0 {
		return true, nil
	}
	most := 0.0
	for k, checks := range s.checks {
		// A loose bound is a bound: it says how far the true surface lies from the patch the attempt stayed clear of.
		patches, ok := topo.StatedPatches(ctx, checks)
		if !ok {
			return false, ctx.Err()
		}
		for _, p := range movedPatches(patches, float64(k)*s.move) {
			most = max(most, p.Bound)
		}
	}
	return 2*most < s.margin, nil
}

// ownWant is want past the first n patches, those of the operands, which are always read.
func ownWant(want []bool, n int) []bool {
	if want == nil {
		return nil
	}
	return want[n:]
}

// bindUnplaced marks the vertices of payload at the corners whose place nothing proves, and states their reach. Its only
// error is that of ctx.
func bindUnplaced(ctx context.Context, payload *facetedrecord.Payload, own *meshbool.AlongRead, round float64, bmA, bmB *meshbool.BoolMesh) error {
	// What is stated of a position is how far its true corner lies from it at most, +Inf for no statement. Two statements
	// of one position may be of two corners, so the larger holds.
	at := map[r3.Vec]float64{}
	if own != nil {
		for i, p := range own.Points {
			if p.Rests {
				continue
			}
			reach := math.Inf(1)
			if len(own.Reach) == len(own.Points) {
				reach = own.Reach[i]
			}
			at[p.At] = max(at[p.At], reach)
		}
	}
	for _, bm := range [2]*meshbool.BoolMesh{bmA, bmB} {
		for v, marked := range bm.Unplaced {
			if v%surfacePoll == 0 && ctx.Err() != nil {
				return ctx.Err()
			}
			if marked {
				// The crease the corner slides on lies within the operand's reach of the vertex, and so does whatever
				// this operation leaves of it.
				far := math.Inf(1)
				if len(bm.UnplacedReach) == len(bm.Unplaced) && bm.UnplacedReach[v] > 0 {
					far = bm.UnplacedReach[v]
				}
				at[bm.Verts[v]] = max(at[bm.Verts[v]], far)
			}
		}
	}
	if len(at) == 0 {
		return ctx.Err()
	}
	// The corners in order of X, so that a vertex is read against those within 4·round of it along X only.
	type corner struct {
		at  r3.Vec
		far float64
	}
	var corners []corner
	if round > 0 {
		corners = make([]corner, 0, len(at))
		for q, far := range at {
			corners = append(corners, corner{q, far})
		}
		slices.SortFunc(corners, func(x, y corner) int {
			return cmp.Or(cmp.Compare(x.at.X, y.at.X), cmp.Compare(x.at.Y, y.at.Y), cmp.Compare(x.at.Z, y.at.Z))
		})
	}
	// A corner farther than this along X is farther than 4·round away, whatever the rounding of the two.
	span := 4 * round * (1 + 0x1p-40)
	marks, reach := make([]bool, len(payload.Verts)), make([]float64, len(payload.Verts))
	read := 0
	for v, p := range payload.Verts {
		if v%surfacePoll == 0 && ctx.Err() != nil {
			return ctx.Err()
		}
		if far, ok := at[p]; ok {
			marks[v], reach[v] = true, far
		}
		first, _ := slices.BinarySearchFunc(corners, p.X-span, func(c corner, x float64) int { return cmp.Compare(c.at.X, x) })
		for _, c := range corners[first:] {
			if c.at.X > p.X+span {
				break
			}
			if read++; read%surfacePoll == 0 && ctx.Err() != nil {
				return ctx.Err()
			}
			if c.at != p && p.Sub(c.at).Len() <= 4*round {
				// The vertex stands for every corner this near, and lies that much farther from each.
				marks[v], reach[v] = true, max(reach[v], proofbound.AbsSumUpper(c.far, 4*round*(1+0x1p-40)))
			}
		}
	}
	for v := range reach {
		if math.IsInf(reach[v], 1) {
			reach[v] = 0
		}
	}
	payload.BindUnplaced(marks)
	payload.BindUnplacedReach(reach)
	return ctx.Err()
}
