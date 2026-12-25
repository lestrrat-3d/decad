package booleaneval

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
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

// nearSurfaceShare of the largest coordinate is the least such distance: near rounding a patch bound is many times the
// facet bounds.
const nearSurfaceShare = 1e-6

// nearSurface times an edge's radius, or times the coarsest facet bound of the pair, is how close the other operand must
// come for an operation to read the operand's patches.
const nearSurface = 32

// operandSurfaces is what one attempt did with its operands' surface patches.
type operandSurfaces struct {
	checks [2][]*topo.HeldCheck
	move   float64
	// left lists the edges whose patches the attempt did not read, and margin is how far the other operand stays from them
	// at least, past their radius.
	left   []topo.SurfacePatch
	margin float64
	// refused says that a patch it did read has no bound, or that an operand does not list all its edges. The body of a result says so itself.
	refused bool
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
	for _, bm := range bms {
		for _, beta := range bm.FacetBound {
			s.margin = max(s.margin, nearSurface*beta)
		}
		for _, v := range bm.Verts {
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
				near[i] = near[i] || slices.ContainsFunc(wide, func(w meshbool.CornerReach) bool { return w.Near(e, 5, s.margin) })
				if !near[i] {
					s.left = append(s.left, e)
				}
			}
			patches, err = topo.SurfacePatchesOf(ctx, checks, near)
		} else {
			patches, err = topo.SurfacePatches(ctx, checks)
		}
		if err != nil {
			if ctx.Err() != nil {
				return s, ctx.Err()
			}
			s.refused = true
			continue // The body is unproven, and the result says so.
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
		raised := slices.Clone(bms[k].FacetBound)
		for t := range raised {
			raised[t] = max(raised[t], most)
		}
		bms[k].FacetBound = raised
	}
	return s, ctx.Err()
}

// markUnplaced gives bm the marks of body's payload where mesh is its held one.
func markUnplaced(body *topo.Body, mesh *topo.Mesh, bm *meshbool.BoolMesh) {
	if fp, ok := body.Payload.(facetedrecord.Payload); ok && slices.Equal(mesh.Vertices, fp.Verts) {
		bm.Unplaced = fp.UnplacedVertices()
	}
}

// bindSurface gives payload the one check that states its surface patches, those of its operands and the ones of the
// operation's own edges, and marks the corners whose place nothing proves.
func bindSurface(payload *facetedrecord.Payload, a, b *topo.Body, s operandSurfaces, window, round float64,
	bmA, bmB *meshbool.BoolMesh, dPair float64) {
	own := bmA.Along
	bindUnplaced(payload, own, round, bmA, bmB)
	if own == nil && len(s.checks[0])+len(s.checks[1]) == 0 {
		return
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
	read := func(ctx context.Context, want []bool) ([]topo.SurfacePatch, error) {
		var operands [2][]topo.SurfacePatch
		var out []topo.SurfacePatch
		most := 0.0
		for k, checks := range s.checks {
			patches, err := topo.SurfacePatches(ctx, checks)
			if err != nil {
				return nil, err
			}
			operands[k] = movedPatches(patches, float64(k)*s.move)
			for _, p := range operands[k] {
				most = max(most, p.Bound)
			}
			out = append(out, movedPatches(operands[k], round)...)
		}
		// The operation left patches unread because the other operand stays clear of them. That has to hold for the true
		// solids too, and for every window it read.
		if len(s.left) > 0 && !(proofbound.AbsSumUpper(2*most, 2*window) < s.margin) {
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
		return out, nil
	}
	check := topo.NewSurfaceCheck(edges, read, slices.Concat(s.checks[0], s.checks[1]))
	check.Partial = partial
	payload.HeldChecks = append(payload.HeldChecks, check)
	if wide := topo.PairWideBound(dPair, a, b); wide != nil {
		payload.BindLateWide(wide)
	} else {
		payload.BindLateWide(&topo.WideBound{Reach: math.MaxFloat64, Area: math.MaxFloat64})
	}
}

// clear reports whether the patches the attempt left unread are too small to matter to a result that states no body, which
// no later read of a check could correct. It reads them.
func (s operandSurfaces) clear(ctx context.Context) (bool, error) {
	if len(s.left) == 0 {
		return true, nil
	}
	most := 0.0
	for k, checks := range s.checks {
		patches, err := topo.SurfacePatches(ctx, checks)
		if err != nil {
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

func bindUnplaced(payload *facetedrecord.Payload, own *meshbool.AlongRead, round float64, bmA, bmB *meshbool.BoolMesh) {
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
			if marked {
				at[bm.Verts[v]] = math.Inf(1)
			}
		}
	}
	if len(at) == 0 {
		return
	}
	marks, reach := make([]bool, len(payload.Verts)), make([]float64, len(payload.Verts))
	for v, p := range payload.Verts {
		if far, ok := at[p]; ok {
			marks[v], reach[v] = true, far
		}
		for q, far := range at {
			if round > 0 && q != p && p.Sub(q).Len() <= 4*round {
				// The vertex stands for every corner this near, and lies that much farther from each.
				marks[v], reach[v] = true, max(reach[v], proofbound.AbsSumUpper(far, 4*round*(1+0x1p-40)))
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
}
