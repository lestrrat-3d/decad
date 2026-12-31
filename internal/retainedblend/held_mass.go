package retainedblend

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// heldRoute carries the volume, centroid and area a body states through the
// rewrites of one route (agent-docs/modify-design.md Part E §6.3, "Mass from the
// source" and "Area from the source").
//
// Outside the regions K the rewrites change, the held and the true solids keep
// the error they had, but for the slab of each re-triangulated plane face. So the
// true volume changed by what the held volume changed by, within what the
// rewrites added to VolSymDiff and the source's own error inside K and in those
// slabs. The slabs' part is never in a cell of a LocatedError, so Within counts it.
type heldRoute struct {
	source *topo.Body
	boxes  []topo.Box
	// noArea is set where a rewrite did not prove how its AreaSlack grew: the body then keeps the area of its mesh.
	noArea bool
}

// step records one rewrite of cur into next: the region it changed, and where
// next's volume error lies. err is why the rewrite made no body.
func (h *heldRoute) step(ctx context.Context, cur, next *topo.Body, err error) (*topo.Body, error) {
	if err != nil {
		return nil, err
	}
	old, okOld := cur.Payload.(facetedrecord.Payload)
	fp, ok := next.Payload.(facetedrecord.Payload)
	if !okOld || !ok || !(fp.VolSymDiff >= old.VolSymDiff) || proofbound.IsNonFinite(fp.VolSymDiff) {
		return nil, fmt.Errorf("%w: a blend lost its payload or its volume bound", decaderr.ErrBooleanFailed)
	}
	boxes, err := changedBoxes(proofbound.NewWorkBudget(ctx), old, fp)
	if err != nil {
		return nil, err
	}
	h.boxes = append(h.boxes, boxes...)
	h.noArea = h.noArea || !(fp.AreaSlack >= old.AreaSlack)
	fp.Located = old.LocatedVolume().Moved(fp.Verts, fp.Tris, fp.VolSymDiff, proofbound.UpRound(fp.VolSymDiff-old.VolSymDiff))
	if fp.Located != nil {
		held := topo.BoxOf(old.Verts...).With(topo.BoxOf(fp.Verts...)).Grown(proofbound.AbsSumUpper(old.MeshBound, fp.MeshBound))
		if whole, ok := old.LocatedVolume().Enclosure(held); ok {
			// Outside boxes and the slabs of the plane faces, the true body is the old one.
			for _, b := range boxes {
				whole = whole.With(b)
			}
			fp.Located.Enclosing(whole)
		}
	}
	next.Payload = fp
	return next, nil
}

// finish gives out, which the recorded steps made of h.source, the readings the
// source's own imply, where they are tighter than those of out's mesh.
func (h *heldRoute) finish(ctx context.Context, out *topo.Body) (*topo.Body, error) {
	old, okOld := h.source.Payload.(facetedrecord.Payload)
	fp, ok := out.Payload.(facetedrecord.Payload)
	if !okOld || !ok || len(h.boxes) == 0 {
		return out, nil
	}
	if err := h.finishArea(ctx, out, old, fp); err != nil {
		return nil, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	near := old.VolSymDiff
	if located := old.LocatedVolume(); located != nil {
		var err error
		if near, err = located.Within(budget, h.boxes...); err != nil {
			return nil, err
		}
	}
	// Every rewrite's sum was rounded up, so the difference covers what they added.
	slack := proofbound.AbsSumUpper(near, proofbound.UpRound(fp.VolSymDiff-old.VolSymDiff))
	if !(proofbound.AbsSumUpper(slack, h.source.Volume.Bound.Base()) < fp.Summed.Unnarrowed(out.Volume.Bound.Base(), fp.VolSymDiff)) {
		return out, nil
	}
	if err := budget.SpendWork(uint64(len(old.Verts) + len(fp.Verts))); err != nil {
		return nil, err
	}
	all := topo.BoxOf(old.Verts...).With(topo.BoxOf(fp.Verts...)).Grown(proofbound.AbsSumUpper(old.MeshBound, fp.MeshBound))
	reading, ok, err := heldmass.Boolean(ctx,
		[]heldmass.Source{{Reading: heldmass.Of(h.source), Held: heldmass.Held{Verts: old.Verts, Tris: old.Tris}}},
		heldmass.Held{Verts: fp.Verts, Tris: fp.Tris}, slack, 0, all)
	if err != nil {
		return nil, err
	}
	if !ok {
		return out, nil
	}
	if err := heldmass.Tighter(out, reading); err != nil {
		return nil, fmt.Errorf("the blended body's readings: %w", err)
	}
	return out, nil
}

// finishArea gives out the area its source states plus what the held area changed by, where that is tighter than the area of
// out's mesh. Each rewrite adds to AreaSlack at least how far its held change is from the true one, so the source's own
// bound, that growth and the rounding of the sums bound the result. The border terms of the faces enter only through the
// source's bound, and a rewrite does not charge them again.
func (h *heldRoute) finishArea(ctx context.Context, out *topo.Body, old, fp facetedrecord.Payload) error {
	if h.noArea || proofbound.IsNonFinite(old.AreaSlack) || proofbound.IsNonFinite(fp.AreaSlack) {
		return nil
	}
	if err := proofbound.NewWorkBudget(ctx).SpendWork(uint64(len(old.Tris) + len(fp.Tris))); err != nil {
		return err
	}
	was, wasSlop := heldArea(old.Verts, old.Tris)
	is, isSlop := heldArea(fp.Verts, fp.Tris)
	stated := h.source.Area
	value := stated.Value.Base() + (is - was)
	bound := proofbound.AbsSumUpper(stated.Bound.Base(), proofbound.UpRound(fp.AreaSlack-old.AreaSlack), wasSlop, isSlop,
		proofbound.SumSlop(3, proofbound.AbsSumUpper(stated.Value.Base(), was, is)))
	if proofbound.IsNonFinite(value) || proofbound.IsNonFinite(bound) {
		return nil
	}
	if err := heldmass.TighterArea(out, measurement.Measurement{Value: units.SquareMillimeters(value),
		Exactness: measurement.ExactnessOf(bound), Bound: units.SquareMillimeters(bound)}); err != nil {
		return fmt.Errorf("the blended body's area: %w", err)
	}
	return nil
}

// only is step and finish for a route of one rewrite.
func (h *heldRoute) only(ctx context.Context, out *topo.Body, err error) (*topo.Body, error) {
	if out, err = h.step(ctx, h.source, out, err); err != nil {
		return nil, err
	}
	return h.finish(ctx, out)
}

// changedBoxes are boxes that together hold the region a rewrite of old into next changed, held
// and true. The held surfaces that bound the region are the blend's own facets
// and the pieces of the old facets it replaced, whose corners are vertices only
// one of the two meshes has or vertices of the blend's facets; the true ones lie
// within the meshes' bounds of those. The groups a rewrite adds follow the old
// ones. Each vertex and facet read charges budget one step.
func changedBoxes(budget *proofbound.WorkBudget, old, next facetedrecord.Payload) ([]topo.Box, error) {
	const oldOnly = 1
	const kept = 2
	at := make(map[r3.Vec]uint8, len(old.Verts))
	for _, v := range old.Verts {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		at[v] = oldOnly
	}
	var region []r3.Vec
	for _, v := range next.Verts {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if _, ok := at[v]; ok {
			at[v] = kept
		} else {
			region = append(region, v)
		}
	}
	for _, v := range old.Verts {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if at[v] == oldOnly {
			region = append(region, v)
		}
	}
	for t, tri := range next.Tris {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if next.Src[t] >= len(old.Groups) {
			region = append(region, next.Verts[tri[0]], next.Verts[tri[1]], next.Verts[tri[2]])
		}
	}
	if len(region) == 0 {
		return nil, fmt.Errorf("%w: the blend changed no vertex", decaderr.ErrUnsupported)
	}
	if err := budget.SpendWork(uint64(len(region))); err != nil {
		return nil, err
	}
	return coverHull(region, proofbound.AbsSumUpper(old.MeshBound, next.MeshBound)), nil
}

// coverHull covers the convex hull of points, moved out by by, with their box. Where the points run slantwise to the axes, as
// a blend's strip on a turned body does, it takes a row of boxes instead, if they hold at most half of that box: each is the
// box of one slice of a box laid along the run.
func coverHull(points []r3.Vec, by float64) []topo.Box {
	const maxSlices = 64
	whole := topo.BoxOf(points...).Grown(by)
	far := points[0]
	for _, p := range points {
		if p.Sub(points[0]).Len() > far.Sub(points[0]).Len() {
			far = p
		}
	}
	along := far.Sub(points[0])
	side := r3.NewVec(1, 0, 0)
	if x, y, z := math.Abs(along.X), math.Abs(along.Y), math.Abs(along.Z); y <= x && y <= z {
		side = r3.NewVec(0, 1, 0)
	} else if z <= x {
		side = r3.NewVec(0, 0, 1)
	}
	frame, err := r3.NewFrame(points[0], along, side)
	if err != nil {
		return []topo.Box{whole}
	}
	local := topo.BoxOf(r3.Vec{})
	size := 0.0
	for _, p := range points {
		q := frame.ToLocal(p)
		local = local.With(topo.Box{Lo: q, Hi: q})
		size = max(size, math.Abs(p.X)+math.Abs(p.Y)+math.Abs(p.Z))
	}
	run := local.Hi.Sub(local.Lo)
	count := math.Ceil(run.X / max(run.Y, run.Z))
	if !(count >= 2) {
		return []topo.Box{whole}
	}
	count = min(count, maxSlices)
	// The two turns between the frames round by far less than this share of the coordinates.
	by = proofbound.AbsSumUpper(by, 0x1p-40*size)
	boxes := make([]topo.Box, 0, int(count))
	held := 0.0
	for k := range int(count) {
		at := func(k int) float64 { return local.Lo.X + run.X*float64(k)/count }
		corners := make([]r3.Vec, 0, 8)
		for _, x := range [...]float64{at(k), at(k + 1)} {
			for _, y := range [...]float64{local.Lo.Y, local.Hi.Y} {
				for _, z := range [...]float64{local.Lo.Z, local.Hi.Z} {
					corners = append(corners, frame.ToWorld(r3.NewVec(x, y, z)))
				}
			}
		}
		box := topo.BoxOf(corners...).Grown(by)
		held += boxVolume(box)
		boxes = append(boxes, box)
	}
	if !(held <= boxVolume(whole)/2) {
		return []topo.Box{whole}
	}
	return boxes
}

func boxVolume(b topo.Box) float64 {
	d := b.Hi.Sub(b.Lo)
	return d.X * d.Y * d.Z
}
