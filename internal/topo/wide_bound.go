package topo

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// WideBound is what a body with an unproven corner can still state about its
// true boundary (agent-docs/faceted-vertex-bounds-design.md §3.2.2). The bounds
// its nodes hold assume a corner proof that nothing gave. Later operations read
// those; every public reading states this one.
type WideBound struct {
	// Reach is at least the distance, in millimetres, between any point of the
	// true body and any point of the held one.
	Reach float64
	// Area is at least the true boundary's area, in square millimetres.
	Area float64
	// Derived marks a body an operation other than a mesh Boolean, a placement
	// or a uniform scale built from an unproven one. The volume and centroid
	// proofs of such an operation read the unproven boundary, so they are no
	// proofs either.
	Derived bool
}

// Placed is the bound of the body's image under a map that stretches a length
// by at most stretch and an area by at most its square, whose held vertices are
// rounded by at most round.
func (w *WideBound) Placed(stretch, round float64) *WideBound {
	if w == nil {
		return nil
	}
	return &WideBound{
		Reach:   proofbound.AbsSumUpper(proofbound.ProductUpper(w.Reach, stretch), round),
		Area:    proofbound.ProductUpper(proofbound.ProductUpper(w.Area, stretch), stretch),
		Derived: w.Derived,
	}
}

// Length is the larger of bound, a held length bound, and Reach.
func (w *WideBound) Length(bound units.Value) units.Value {
	return units.Millimeters(max(bound.Base(), w.Reach))
}

// AreaReading is the area reading of the body or of one of its faces, whose held area and bound are given: neither the
// held area nor the true one passes the larger of the two and Area.
func (w *WideBound) AreaReading(area, bound float64) measurement.Measurement {
	return measurement.Measurement{Value: units.SquareMillimeters(area), Exactness: measurement.Approximate,
		Bound: units.SquareMillimeters(max(bound, area, w.Area))}
}

// SolidReading states a solid's readings from closed forms. A nil field has no such reading. They rest on no held
// mesh, so no surface patch widens them.
type SolidReading struct {
	Volume *measurement.Measurement
	Area   *measurement.Measurement
	Bounds *measurement.Box
}

// solidRead is the SolidReading b publishes from, empty for an unproven body.
func (b *Body) solidRead(ctx context.Context) SolidReading {
	if b.SolidRead == nil || b.StatedWide(ctx) != nil {
		return SolidReading{}
	}
	return *b.SolidRead
}

// PublishedVolume is the volume reading b publishes: the held one, unless b has a SolidReading of it.
func (b *Body) PublishedVolume(ctx context.Context) measurement.Measurement {
	if v := b.solidRead(ctx).Volume; v != nil {
		return *v
	}
	return b.Volume
}

// PublishedBounds is the box b publishes: StatedBounds, unless b has a SolidReading of it.
func (b *Body) PublishedBounds(ctx context.Context) measurement.Box {
	if box := b.solidRead(ctx).Bounds; box != nil {
		return *box
	}
	return b.StatedBounds(ctx)
}

// PublishedArea is the area reading b publishes: StatedArea, read from ReadArea or SolidRead where b has one.
func (b *Body) PublishedArea(ctx context.Context) measurement.Measurement {
	if a := b.solidRead(ctx).Area; a != nil {
		return *a
	}
	if b.ReadArea != nil {
		return b.statedArea(ctx, *b.ReadArea)
	}
	return b.StatedArea(ctx)
}

// StatedArea is the area reading b's own Area gives: its held one, widened by b's surface patches, or on an unproven
// body. A canceled read states the widest bound.
func (b *Body) StatedArea(ctx context.Context) measurement.Measurement {
	return b.statedArea(ctx, b.Area)
}

func (b *Body) statedArea(ctx context.Context, area measurement.Measurement) measurement.Measurement {
	w := b.StatedWide(ctx)
	if w != nil {
		return w.AreaReading(b.Area.Value.Base(), b.Area.Bound.Base())
	}
	more := b.SurfaceArea(ctx)
	if more == 0 {
		return area
	}
	return measurement.Measurement{Value: area.Value, Exactness: measurement.Approximate,
		Bound: units.SquareMillimeters(proofbound.AbsSumUpper(area.Bound.Base(), more))}
}

// StatedBounds is the box b publishes: its held one, widened by b's surface patches, or on an unproven body. A canceled
// read states the widest bound, which proves nothing.
func (b *Body) StatedBounds(ctx context.Context) measurement.Box {
	box, _ := b.ProvenBounds(ctx)
	return box
}

// ProvenBounds is StatedBounds, and whether each surface patch of b gave its bound, so that the box proves where b lies.
// The box of a Union needs no patch where its operands' boxes are known (unionBox).
func (b *Body) ProvenBounds(ctx context.Context) (measurement.Box, bool) {
	if box, ok := b.unionBox(); ok {
		return box, true
	}
	box := b.Bounds
	surface, ok := StatedSurface(ctx, b.SurfaceChecks())
	if ok && surface > box.Bound.Base() {
		box.Bound, box.Exactness = units.Millimeters(surface), measurement.Approximate
	}
	if w := b.StatedWide(ctx); w != nil {
		box.Bound, box.Exactness = w.Length(box.Bound), measurement.Approximate
	}
	return box, ok
}

// NewUnprovenCheck returns the check of a body whose bounds assume a proof that
// nothing gave. It fails with err. Every body that carries it has a WideBound.
func NewUnprovenCheck(err error) *HeldCheck {
	c := NewHeldCheck(func(context.Context) error { return err })
	c.unproven = true
	c.SetRefusal(err)
	return c
}

// AssumesCorner reports whether c is the check of a corner proof that nothing gave (NewUnprovenCheck).
func (c *HeldCheck) AssumesCorner() bool { return c.unproven }

// AssumesCorner reports whether b was built on a corner proof that nothing gave (NewUnprovenCheck).
func (b *Body) AssumesCorner() bool {
	return slices.ContainsFunc(b.UnrunChecks(), func(c *HeldCheck) bool { return c.unproven })
}

// Unproven reports whether b's bounds rest on a proof that nothing gave, as far as its checks have been read. An operation
// must not ask: what it builds would depend on who has read b before.
func (b *Body) Unproven() bool {
	for _, c := range b.UnrunChecks() {
		if c.surface {
			if answered, err := c.Answer(); answered && err != nil {
				return true
			}
		}
		if c.unproven {
			return true
		}
	}
	return false
}

// AreaUpper is at least b's true boundary area.
func (b *Body) AreaUpper() float64 {
	if b.Wide != nil {
		return b.Wide.Area
	}
	held := proofbound.AbsSumUpper(b.Area.Value.Base(), b.Area.Bound.Base())
	if b.LateWide != nil {
		return max(held, b.LateWide.Area) // The patches may be unread, and the late bound holds without them.
	}
	return held
}

// PairWideBound is the WideBound of a mesh Boolean result that is unproven
// itself or has an unproven operand. pair is the diameter of the operands' joint
// box, each grown by its own bound. A true point of an operand lies in that box,
// or within the operand's own Reach of a held point in it. The result's boundary
// is a part of its operands'. It is nil when an unproven operand states no
// bound; widen then derives one.
func PairWideBound(pair float64, operands ...*Body) *WideBound {
	w := &WideBound{Reach: proofbound.ProductUpper(pair, 1+0x1p-50)}
	for _, b := range operands {
		wide, ok := b.wideAtMost()
		if !ok {
			return nil
		}
		if wide != nil {
			w.Reach = min(math.MaxFloat64, proofbound.AbsSumUpper(w.Reach, wide.Reach))
			w.Derived = w.Derived || wide.Derived
		}
		w.Area = min(math.MaxFloat64, proofbound.AbsSumUpper(w.Area, b.AreaUpper()))
	}
	return w
}

// widen gives an unproven body its WideBound when its builder stated none, one that carries patches its late one, and
// hands it to the body's vertices, which hold no link to their body.
func widen(b *Body, sources []*Body) {
	if b.GeometryPending {
		return
	}
	if b.LateWide == nil && len(b.SurfaceChecks()) > 0 {
		b.LateWide = derivedWideBound(b, sources)
	}
	if !b.AssumesCorner() {
		return
	}
	if b.Wide == nil {
		b.Wide = derivedWideBound(b, sources)
	}
	for _, l := range b.Lumps {
		for _, s := range l.Shells {
			for _, f := range s.Faces {
				for _, loop := range f.Loops {
					for _, ce := range loop.CoEdges {
						for _, v := range [2]*Vertex{ce.Edge.Start, ce.Edge.End} {
							if v != nil {
								v.Note = &VertexNote{Level: v.LevelToken(), Wide: b.Wide}
							}
						}
					}
				}
			}
		}
	}
}

// derivedWideBound bounds a body built by an operation that reads its sources'
// boundary, such as a blend. A true point of the result lies near a true point
// of a source: inside the source's hull for a blend, and no farther from it than
// the operation's own size for an offset. The held result repeats that size, so
// its diameter covers it. The new faces of a blend replace strips of the old
// ones that are at least half as large, and the end faces grow by no more than a
// disk of the body's reach each.
func derivedWideBound(b *Body, sources []*Body) *WideBound {
	lo, hi := boxOf(b)
	diam := boxDiameter(lo, hi)
	reach, area, faces, grown := 0.0, 0.0, 0, 1.0
	for _, s := range sources {
		sl, sh := boxOf(s)
		if d := boxDiameter(sl, sh); d > 0 {
			grown = max(grown, proofbound.DivUpper(diam, d))
		}
		lo = r3.Vec{X: min(lo.X, sl.X), Y: min(lo.Y, sl.Y), Z: min(lo.Z, sl.Z)}
		hi = r3.Vec{X: max(hi.X, sh.X), Y: max(hi.Y, sh.Y), Z: max(hi.Z, sh.Z)}
		if wide, _ := s.wideAtMost(); wide != nil {
			reach = proofbound.AbsSumUpper(reach, wide.Reach)
		}
		area = proofbound.AbsSumUpper(area, s.AreaUpper())
	}
	for _, l := range b.Lumps {
		for _, s := range l.Shells {
			faces += len(s.Faces)
		}
	}
	reach = proofbound.AbsSumUpper(proofbound.ProductUpper(reach, grown), 2*boxDiameter(lo, hi), 2*diam)
	return &WideBound{
		Reach: min(math.MaxFloat64, reach),
		Area: min(math.MaxFloat64, proofbound.AbsSumUpper(b.Area.Value.Base(), 2*proofbound.ProductUpper(proofbound.ProductUpper(area, grown), grown),
			proofbound.ProductUpper(float64(faces), 4*proofbound.ProductUpper(reach, reach)))),
		Derived: true,
	}
}

func boxOf(b *Body) (r3.Vec, r3.Vec) {
	by := b.Bounds.Bound.Base()
	grow := r3.Vec{X: by, Y: by, Z: by}
	return b.Bounds.Min.Sub(grow), b.Bounds.Max.Add(grow)
}

func boxDiameter(lo, hi r3.Vec) float64 {
	return proofbound.ProductUpper(hi.Sub(lo).Len(), 1+0x1p-50)
}

// WideLengthBound is the bound of an unproven body's edge length. The true edge
// of a line lies on one line, so neither length passes Reach. An arc's neither
// passes its circle. Any other curve has none.
func (e *Edge) WideLengthBound(w *WideBound) (float64, bool) {
	round := func(radius float64) (float64, bool) {
		return max(e.LengthBound, w.Reach, proofbound.ProductUpper(2*math.Pi*(1+0x1p-50), radius)), true
	}
	switch c := e.Curve.(type) {
	case surfacegeom.Line3, surfacegeom.FacetedCurve:
		return max(e.LengthBound, w.Reach), true
	case surfacegeom.Circle3:
		return round(c.Radius.Base())
	case surfacegeom.Arc3:
		return round(c.Radius.Base())
	}
	return 0, false
}
