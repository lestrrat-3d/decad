package stepbrep

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// errNotPatch marks a loop that is not a sphere patch the reader admits. It wraps
// decaderr.ErrUnsupported, and sphereFace reads the loop as a cap when it sees it.
var errNotPatch = fmt.Errorf("%w: not a sphere patch", decaderr.ErrUnsupported)

// greatCircleLoop reports whether a loop is of two or more edges that are all
// great circles of the sphere: circles about the sphere's own centre of its own
// radius.
func greatCircleLoop(edges []walkedEdge, centre r3.Vec, radius float64) bool {
	if len(edges) < 2 {
		return false
	}
	eps := 1e-7 * math.Max(1, radius)
	for _, e := range edges {
		if e.circle == nil || e.circle.f.o.Sub(centre).Len() > eps || math.Abs(e.circle.radius-radius) > eps {
			return false
		}
	}
	return true
}

// spherePatchPole proves one turn of strict azimuth about a pole. A short
// great-circle arc is a positive combination of its endpoint directions.
// Its azimuth moves in the sign of the determinant with the pole throughout.
// An exact crossing count over one meridian proves the loop winds once.
func spherePatchPole(edges []walkedEdge, centre r3.Vec, radius, outward float64) (r3.Vec, bool, bool, bool) {
	var sum r3.Vec
	for i, e := range edges {
		from, to := e.points[0], e.points[len(e.points)-1]
		u, ok := from.Sub(centre).Normalize()
		if !ok || !(math.Abs(e.sweep) < math.Pi) || to != edges[(i+1)%len(edges)].points[0] {
			return r3.Vec{}, false, false, false
		}
		sum = sum.Add(u)
	}
	pole, ok := sum.Normalize()
	if !ok {
		return r3.Vec{}, false, false, false
	}
	across, ok := perpendicular(pole)
	if !ok {
		return r3.Vec{}, false, false, false
	}
	axis := proof.DyVec(pole)
	meridian := proof.DvCross(axis, proof.DyVec(across))
	dir, turns := 0, 0
	front := true
	for _, e := range edges {
		a := proofbound.HeldDelta(e.points[0], centre)
		b := proofbound.HeldDelta(e.points[len(e.points)-1], centre)
		u, _ := e.points[0].Sub(centre).Normalize()
		front = front && u.Dot(pole) > 1e-9
		sign := proof.DvDot(axis, proof.DvCross(a, b)).Sign()
		if sign == 0 || dir != 0 && sign != dir {
			return r3.Vec{}, false, false, false
		}
		dir = sign
		y0, y1 := proof.DvDot(meridian, a).Sign(), proof.DvDot(meridian, b).Sign()
		if dir > 0 && y0 <= 0 && y1 > 0 || dir < 0 && y0 > 0 && y1 <= 0 {
			turns++
		}
	}
	complement := float64(dir)*outward < 0
	dense := complement || !front
	if dense {
		for _, e := range edges {
			normal := proof.DyVec(e.circle.f.z)
			a := proofbound.HeldDelta(e.points[0], centre)
			b := proofbound.HeldDelta(e.points[len(e.points)-1], centre)
			if e.circle.f.o != centre || e.circle.radius != radius ||
				proof.DvDot(normal, a).Sign() != 0 || proof.DvDot(normal, b).Sign() != 0 {
				return r3.Vec{}, false, false, false
			}
		}
	}
	if complement {
		pole = pole.Scale(-1)
	}
	return pole, complement, dense, turns == 1
}

// spherePatch keeps shared rim samples and fans rings to the pole selected by
// the loop's direction in the face's sense.
func (r *reader) spherePatch(ctx context.Context, f stepread.Entity, centre r3.Vec, radius float64,
	edges []walkedEdge, ring []r3.Vec, outward float64, flipped bool) error {
	pole, _, dense, ok := spherePatchPole(edges, centre, radius, outward)
	if !ok {
		return fmt.Errorf("%w: face #%d has no certified star centre", errNotPatch, f.ID)
	}
	unitDirs := make([]r3.Vec, len(ring))
	reach := make([]float64, len(ring))
	widest := 0.0
	for i, p := range ring {
		u, ok := p.Sub(centre).Normalize()
		if !ok {
			return fmt.Errorf("%w: a boundary point of face #%d lies at its sphere centre", ErrMalformed, f.ID)
		}
		if !dense && u.Dot(pole) <= 0 {
			return fmt.Errorf("%w: face #%d has no certified star centre", errNotPatch, f.ID)
		}
		unitDirs[i] = u
		reach[i] = math.Acos(math.Max(-1, math.Min(1, u.Dot(pole))))
		widest = math.Max(widest, reach[i])
	}
	if dense {
		return r.denseSpherePatch(ctx, pole, centre, radius, unitDirs, ring, outward, flipped)
	}
	levels := math.Max(1, math.Ceil(widest/angularStep(r.chord, radius)))
	if 2*levels*float64(len(ring)) > float64(r.limit-len(r.tris)) {
		return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
	}
	rows := int(levels)
	if err := r.charge((rows - 1) * len(ring)); err != nil {
		return err
	}
	rings := make([][]r3.Vec, rows)
	rings[0] = ring
	for k := 1; k < rows; k++ {
		t := float64(rows-k) / float64(rows)
		rings[k] = make([]r3.Vec, len(ring))
		for i, u := range unitDirs {
			w, _ := u.Sub(pole.Scale(u.Dot(pole))).Normalize()
			psi := t * reach[i]
			dir := pole.Scale(math.Cos(psi)).Add(w.Scale(math.Sin(psi)))
			rings[k][i] = centre.Add(dir.Scale(radius))
		}
	}
	apex := centre.Add(pole.Scale(radius))
	triangles := make([][3]r3.Vec, 0, 2*rows*len(ring))
	for k := range rows {
		for i := range ring {
			j := (i + 1) % len(ring)
			if k+1 < rows {
				a, b, c, d := rings[k][i], rings[k][j], rings[k+1][j], rings[k+1][i]
				triangles = append(triangles, [3]r3.Vec{a, b, c}, [3]r3.Vec{a, c, d})
			} else {
				triangles = append(triangles, [3]r3.Vec{rings[k][i], rings[k][j], apex})
			}
		}
	}
	return r.addSphereTriangles(centre, triangles, outward, flipped)
}

// denseSpherePatch adds rays on interior rings, keeping every original rim
// chord. A ring can be wider than the rim on the way to the opposite pole.
func (r *reader) denseSpherePatch(ctx context.Context, pole, centre r3.Vec, radius float64,
	dirs, ring []r3.Vec, outward float64, flipped bool) error {
	type ray struct {
		across  r3.Vec
		arc, at float64
	}
	step := angularStep(r.chord, radius)
	apex := centre.Add(pole.Scale(radius))
	for split := 4; ; split *= 2 {
		if err := ctx.Err(); err != nil {
			return err
		}
		levels := math.Ceil(math.Pi * float64(split) / step)
		if !(levels*2*float64(len(ring))*float64(split) <= float64(r.limit-len(r.tris))) {
			return fmt.Errorf("%w: a spherical patch needs more than %d triangles at its chord", ErrTooLarge, r.limit)
		}
		rays := make([]ray, 0, len(ring)*split)
		outer := make([]rowPoint, 0, len(ring)+1)
		for i, a := range dirs {
			outer = append(outer, rowPoint{ring[i], float64(i)})
			b := dirs[(i+1)%len(dirs)]
			for j := range split {
				t := float64(j) / float64(split)
				d, _ := a.Add(b.Sub(a).Scale(t)).Normalize()
				z := d.Dot(pole)
				across, ok := d.Sub(pole.Scale(z)).Normalize()
				if !ok {
					return fmt.Errorf("%w: a spherical patch sample lies on its polar axis", decaderr.ErrUnsupported)
				}
				rays = append(rays, ray{across, math.Acos(max(-1, min(1, z))), float64(i) + t})
			}
		}
		outer = append(outer, rowPoint{ring[0], float64(len(ring))})
		var triangles [][3]r3.Vec
		for i := 1; i < int(levels); i++ {
			if err := ctx.Err(); err != nil {
				return err
			}
			inner := make([]rowPoint, 0, len(rays)+1)
			for _, ray := range rays {
				theta := (1 - float64(i)/levels) * ray.arc
				dir := pole.Scale(math.Cos(theta)).Add(ray.across.Scale(math.Sin(theta)))
				inner = append(inner, rowPoint{centre.Add(dir.Scale(radius)), ray.at})
			}
			inner = append(inner, rowPoint{inner[0].p, float64(len(ring))})
			triangles = append(triangles, ladder(outer, inner)...)
			outer = inner
		}
		triangles = append(triangles, ladder(outer, []rowPoint{{p: apex}})...)
		fits, err := spherePatchChordsFit(ctx, triangles, centre, radius, r.chord, int(outward))
		if err != nil {
			return err
		}
		if fits {
			if err := r.charge((int(levels) - 1) * len(rays)); err != nil {
				return err
			}
			return r.addSphereTriangles(centre, triangles, outward, flipped)
		}
	}
}

// spherePatchChordsFit encloses each triangle's radial square. For weights
// summing to one it equals the weighted vertex squares minus the sum of
// pairwise squares times products of weights. Those products sum to at most 1/3.
func spherePatchChordsFit(ctx context.Context, tris [][3]r3.Vec, centre r3.Vec, radius, chord float64, sense int) (bool, error) {
	r, dc, three := proof.DyOfFinite(radius), proof.DyShift(proof.DyOfFinite(chord), 1), proof.DyInt(3)
	lo, hi := proof.DySubScalar(r, dc), proof.DyAdd(r, dc)
	if lo.Sign() < 0 {
		lo = proof.DyInt(0)
	}
	lo, hi = proof.DyMul(three, proof.DyMul(lo, lo)), proof.DyMul(hi, hi)
	for ti, tri := range tris {
		if ti%1024 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		var u [3]proof.DyV3
		for i, p := range tri {
			if !proofbound.FiniteVec(p) {
				return false, nil
			}
			u[i] = proofbound.HeldDelta(p, centre)
		}
		if proof.DvDot(u[0], proof.DvCross(u[1], u[2])).Sign() != sense {
			return false, nil
		}
		diam := proof.DyInt(0)
		for i, a := range u {
			d := proof.DvSub(a, u[(i+1)%3])
			if q := proof.DvDot(d, d); proof.DyCmp(q, diam) > 0 {
				diam = q
			}
		}
		for _, a := range u {
			q := proof.DvDot(a, a)
			if proof.DyCmp(q, hi) > 0 || proof.DyCmp(proof.DyMul(three, q), proof.DyAdd(lo, diam)) < 0 {
				return false, nil
			}
		}
	}
	return true, nil
}

// readsAsCap reports whether err is the refusal of a loop that is not a patch.
func readsAsCap(err error) bool { return errors.Is(err, errNotPatch) }

// checkSphereRimWalks checks the STEP edge uses before either reader publishes
// a closed spherical patch. ORIENTED_EDGE and FACE_BOUND compose by reversal.
// Reversing the entire shell flips both uses, so the counts do not change.
func (r *reader) checkSphereRimWalks(ctx context.Context, faces stepread.List) error {
	c := classifier{r: r}
	rims := make(map[stepread.Ref][2]int)
	entity := func(v stepread.Value) stepread.Entity {
		id, _ := v.(stepread.Ref)
		return r.m.Entities[int(id)]
	}
	for _, fv := range faces {
		if err := ctx.Err(); err != nil {
			return err
		}
		f := entity(fv)
		surface := entity(f.Params[2])
		bounds, _ := f.Params[1].(stepread.List)
		if surface.Name != "SPHERICAL_SURFACE" || len(bounds) != 1 {
			continue
		}
		loop, edges, err := c.loop(bounds[0])
		if err != nil || len(edges) < 2 {
			continue
		}
		sense, _ := f.Params[3].(stepread.Enum)
		class, err := c.sphere(f, surface, FaceClass{Sense: sense != "F", Loops: []Loop{loop}}, [][]classifyEdge{edges})
		if err == nil && class.Shape == ShapeSpherePatch {
			for _, e := range edges {
				rims[stepread.Ref(e.entity)] = [2]int{}
			}
		}
	}
	if len(rims) == 0 {
		return nil
	}
	for _, fv := range faces {
		if err := ctx.Err(); err != nil {
			return err
		}
		bounds, _ := entity(fv).Params[1].(stepread.List)
		for _, bv := range bounds {
			bound := entity(bv)
			loop := entity(bound.Params[1])
			if loop.Name != entityEdgeLoop {
				continue
			}
			boundSense, _ := bound.Params[2].(stepread.Enum)
			uses, _ := loop.Params[1].(stepread.List)
			for _, use := range uses {
				oe := entity(use)
				id, _ := oe.Params[3].(stepread.Ref)
				if n, ok := rims[id]; ok {
					sense, _ := oe.Params[4].(stepread.Enum)
					if (sense == "F") == (boundSense == "F") {
						n[0]++
					} else {
						n[1]++
					}
					rims[id] = n
				}
			}
		}
	}
	for _, n := range rims {
		if n != [2]int{1, 1} {
			return fmt.Errorf("%w: a spherical rim does not meet an opposing edge walk", ErrMalformed)
		}
	}
	return nil
}
