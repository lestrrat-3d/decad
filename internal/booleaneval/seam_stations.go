package booleaneval

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Held mesh vertices beyond this count are not read for seam stations.
const maxSeamVertices = 65536

// seamMesher meshes the prism of a Union at a finer chord, so that a circle it
// shares with its held partner takes as many chords as the partner holds.
type seamMesher struct {
	OperandMesher
	prism *topo.Body
	chord float64
}

// The chord is refused below a quarter of the asked one, which about doubles
// the circle's chord count.
func (m seamMesher) TessellateOperand(ctx context.Context, b *topo.Body, chord float64) (*topo.Mesh, bool, error) {
	if b == m.prism && m.chord < chord && m.chord >= chord/4 {
		chord = m.chord
	}
	return m.OperandMesher.TessellateOperand(ctx, b, chord)
}

// orElseBase evaluates with the seam mesher and, where that refuses, with the
// pair's own. The finer chord may leave a displaced section no chording budget,
// or take another circle of the prism past its limit, so a refusal there says
// nothing about the pair.
func orElseBase(ctx context.Context, seam, base OperandMesher,
	pass func(OperandMesher) (Evaluation, error)) (Evaluation, error) {
	result, err := pass(seam)
	if err == nil || ctx.Err() != nil {
		return result, err
	}
	return pass(base)
}

// seamStations is meshes with a finer chord for a, where a is a prism and b a
// held mesh with vertices on one of the prism's full circles at a cap level
// (agent-docs/evaluator-design.md §9 "Seam stations"). Two walls that meet on
// that circle with different chord counts cross in slivers along the whole
// seam. The reading only picks a finer chord, which the mesh charges as any
// other, so it is no proof and admits nothing. ok is false where nothing is
// read. The held mesh first is left alone: there the near-flush search moves the
// prism off the matched seam.
func seamStations(a, b *topo.Body, meshes OperandMesher) (OperandMesher, bool) {
	if a == nil || b == nil {
		return nil, false
	}
	prism, ok := a.Payload.(prismrecord.Payload)
	held, ok2 := b.Payload.(facetedrecord.Payload)
	if !ok || !ok2 || len(held.Verts) > maxSeamVertices {
		return nil, false
	}
	chord := seamChord(prism, held.Verts)
	if !(chord > 0) {
		return nil, false
	}
	return seamMesher{meshes, a, chord}, true
}

// seamChord is the chord tolerance that gives each full circle of pp as many
// chords as verts holds stations on it at one of its cap levels, or zero where
// no circle has stations. One tolerance chords every circle, so the coarsest of
// the circles' own figures is returned: a finer one would add chords to the
// circle it was not read from.
func seamChord(pp prismrecord.Payload, verts []r3.Vec) float64 {
	chord := 0.0
	axis := pp.Dir(0, 0, 1)
	for _, loop := range append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...) {
		if len(loop.Segments) != 1 {
			continue
		}
		c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		if !ok || math.Abs(c.TEnd-c.TStart) != 1 {
			continue
		}
		radius := c.Radius.Base()
		count := 0
		for _, z := range [2]float64{pp.Z0, pp.Z1} {
			centre := pp.Point(c.Center.U, c.Center.V, z)
			near := 1e-9 * max(1, radius, centre.Len())
			seen := map[r3.Vec]bool{}
			for _, v := range verts {
				d := v.Sub(centre)
				if math.Abs(d.Dot(axis)) <= near && math.Abs(d.Len()-radius) <= near {
					seen[v] = true
				}
			}
			count = max(count, len(seen))
		}
		if count >= 3 {
			chord = max(chord, tessellation.ChordSagitta(radius, 2*math.Pi, count))
		}
	}
	return chord
}
