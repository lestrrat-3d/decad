package stitchbounds

import (
	"fmt"
	"iter"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// lumpBox encloses one component's held vertices under their own bounds.
type lumpBox struct {
	lo, hi r3.Vec
	have   bool
}

// include charges the vertex's bound once on each side of its held position.
func (box *lumpBox) include(p r3.Vec, bound float64) {
	lo := r3.Vec{X: p.X - bound, Y: p.Y - bound, Z: p.Z - bound}
	hi := r3.Vec{X: p.X + bound, Y: p.Y + bound, Z: p.Z + bound}
	if !box.have {
		box.lo, box.hi, box.have = lo, hi, true
		return
	}
	box.lo = r3.Vec{X: math.Min(box.lo.X, lo.X), Y: math.Min(box.lo.Y, lo.Y), Z: math.Min(box.lo.Z, lo.Z)}
	box.hi = r3.Vec{X: math.Max(box.hi.X, hi.X), Y: math.Max(box.hi.Y, hi.Y), Z: math.Max(box.hi.Z, hi.Z)}
}

// lumpBoxFromFaces visits each distinct vertex once, preserving face and use order.
func lumpBoxFromFaces[F any, V comparable](faces []F, walk func(F, func(V)),
	position func(V) (r3.Vec, float64, bool)) lumpBox {
	var box lumpBox
	seen := map[V]struct{}{}
	visit := func(v V) {
		p, bound, ok := position(v)
		if !ok {
			return
		}
		if _, ok := seen[v]; ok {
			return
		}
		seen[v] = struct{}{}
		box.include(p, bound)
	}
	for _, f := range faces {
		walk(f, visit)
	}
	return box
}

// lumpBoxesSeparated requires a strict gap on at least one coordinate axis.
func lumpBoxesSeparated(a, b lumpBox) bool {
	if !a.have || !b.have {
		return false
	}
	return a.hi.X < b.lo.X || b.hi.X < a.lo.X ||
		a.hi.Y < b.lo.Y || b.hi.Y < a.lo.Y ||
		a.hi.Z < b.lo.Z || b.hi.Z < a.lo.Z
}

// LumpsProvenSeparate compares every connected component's bounded vertex box.
// A touching, nested, or overlapping pair has no proven separation.
func LumpsProvenSeparate[F any, V comparable](components [][]F, walk func(F, func(V)),
	position func(V) (r3.Vec, float64, bool)) bool {
	if len(components) < 2 {
		return true
	}
	boxes := make([]lumpBox, len(components))
	for i, c := range components {
		boxes[i] = lumpBoxFromFaces(c, walk, position)
	}
	for i := range boxes {
		for j := i + 1; j < len(boxes); j++ {
			if !lumpBoxesSeparated(boxes[i], boxes[j]) {
				return false
			}
		}
	}
	return true
}

// addOutward is a + w, one float further toward side where rounding left it short of the exact sum on that side, or
// where the rounding error cannot be measured: an intermediate of it overflows at the end of the float range.
func addOutward(a, w, side float64) float64 {
	s := a + w
	part := s - a
	lost := (a - (s - part)) + (w - part)
	if proofbound.IsNonFinite(lost) || lost*side > 0 {
		return math.Nextafter(s, math.Inf(int(side)))
	}
	return s
}

// BoxCorners expands a box before enumerating its corners in stitch order. The expanded ends are rounded outward.
func BoxCorners(boxMin, boxMax r3.Vec, inflate float64) [8]r3.Vec {
	lo := r3.Vec{X: addOutward(boxMin.X, -inflate, -1), Y: addOutward(boxMin.Y, -inflate, -1), Z: addOutward(boxMin.Z, -inflate, -1)}
	hi := r3.Vec{X: addOutward(boxMax.X, inflate, 1), Y: addOutward(boxMax.Y, inflate, 1), Z: addOutward(boxMax.Z, inflate, 1)}
	return [8]r3.Vec{
		{X: lo.X, Y: lo.Y, Z: lo.Z}, {X: hi.X, Y: lo.Y, Z: lo.Z},
		{X: lo.X, Y: hi.Y, Z: lo.Z}, {X: lo.X, Y: lo.Y, Z: hi.Z},
		{X: hi.X, Y: hi.Y, Z: lo.Z}, {X: hi.X, Y: lo.Y, Z: hi.Z},
		{X: lo.X, Y: hi.Y, Z: hi.Z}, {X: hi.X, Y: hi.Y, Z: hi.Z},
	}
}

// TurnedWidening is a box bound carried through xform with the box's ends left where they are: a turned cube of
// half-width w reaches sqrt(3) times as far along an axis, and r3 admits a basis only within 1e-9 of orthonormal, which
// one float32 step covers. Under an identity basis it is w.
func TurnedWidening(w float64, xform r3.Transform) float64 {
	if xform.Basis() == r3.Identity().Basis() {
		return w
	}
	turned := proofbound.Radius3D(w)
	return proofbound.AbsSumUpper(turned, turned*0x1p-23)
}

// ZeroBound reports whether every magnitude in mags is exactly zero. budget
// charges one step per magnitude visited, before the magnitude is read, and
// its error is returned as is. An empty sequence is vacuously zero.
func ZeroBound(budget *proofbound.WorkBudget, mags iter.Seq[float64]) (bool, error) {
	for m := range mags {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if m != 0 {
			return false, nil
		}
	}
	return true, nil
}

// MaxBound returns the largest magnitude in mags, zero for an empty sequence
// or when every magnitude is zero. budget charges one step per magnitude
// visited and its error is returned as is.
func MaxBound(budget *proofbound.WorkBudget, mags iter.Seq[float64]) (float64, error) {
	best := 0.0
	for m := range mags {
		if err := budget.Step(); err != nil {
			return 0, err
		}
		if m > best {
			best = m
		}
	}
	return best, nil
}

// UnstitchBounds publishes one unstitched face's box as the retiring
// receiver's own already-proven Bounds, inflated by its own Bound and then
// carried through xform by its 8 corners (BoxCorners) — the reasoning
// stitchrecord's bounds states for a curved Stitch operand, applied to a single face of
// the body being split rather than a whole operand body. The published Bound
// is exactly delta, on the terms stitchrecord's bounds publishes for a placed stitched
// body. It is also the box PatchEdges reuses for its rebuilt face set.
func UnstitchBounds(srcBounds measurement.Box, xform r3.Transform, delta float64) (measurement.Box, error) {
	inflate := srcBounds.Bound.Base()
	have := false
	var lo, hi r3.Vec
	for _, c := range BoxCorners(srcBounds.Min, srcBounds.Max, inflate) {
		p := xform.Apply(c)
		if !proofbound.FiniteVec(p) {
			return measurement.Box{}, fmt.Errorf(`%w: a placed unstitch bound is not representable`, decaderr.ErrUnsupported)
		}
		if !have {
			lo, hi = p, p
			have = true
			continue
		}
		lo = r3.Vec{X: math.Min(lo.X, p.X), Y: math.Min(lo.Y, p.Y), Z: math.Min(lo.Z, p.Z)}
		hi = r3.Vec{X: math.Max(hi.X, p.X), Y: math.Max(hi.Y, p.Y), Z: math.Max(hi.Z, p.Z)}
	}
	return measurement.Box{Min: lo, Max: hi, Exactness: measurement.ExactnessOf(delta), Bound: units.Millimeters(delta)}, nil
}
