package clearance

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// pairedSeams lists the openings of a paired record's model. A carrier takes an arc's radius from its start, so an arc
// whose recorded end sits off that circle leaves the model open there by the difference of the two radii: along the rim
// of a planar face that reads the arc from its other end, and across the edge its wall shares with the next one. Each
// opening lies within that difference and the pair charge of the rim of a planar face, so a ray cast refuses to pass
// there. It is false where two arcs meet at such an end with no planar wall, which no rim covers.
func pairedSeams(bp breprecord.Payload, faces []*CFace, charge float64) ([]Seam, bool) {
	open, wallArcs := 0.0, map[sectionrecord.ArcSeg]bool{}
	var unevenEnds []sectionrecord.Point2
	read := func(segment sectionrecord.CurveSegment) {
		arc, ok := segment.(sectionrecord.ArcSeg)
		if !ok {
			return
		}
		if gap := arcRadiusGap(arc); gap > 0 {
			open = math.Max(open, gap)
			unevenEnds = append(unevenEnds, arc.Start, arc.End)
		}
	}
	for _, f := range bp.Faces {
		if f.Planar() {
			for _, segment := range f.Region.Outer.Segments {
				read(segment)
			}
			for _, hole := range f.Region.Holes {
				for _, segment := range hole.Segments {
					read(segment)
				}
			}
			continue
		}
		read(f.Wall)
		if arc, ok := f.Wall.(sectionrecord.ArcSeg); ok {
			wallArcs[arc] = true
		}
	}
	if open == 0 {
		return nil, true
	}
	for _, end := range unevenEnds {
		meeting := 0
		for arc := range wallArcs {
			if arc.Start == end || arc.End == end {
				meeting++
			}
		}
		if meeting > 1 {
			return nil, false
		}
	}
	reach := proofbound.AbsSumUpper(open, charge)
	var seams []Seam
	for _, f := range faces {
		if f.Kind == CkPlane {
			seams = append(seams, Seam{Disc: f, Reach: reach})
		}
	}
	return seams, true
}

// arcRadiusGap bounds how far arc's recorded end lies from the circle through its start, zero where it lies on it.
func arcRadiusGap(arc sectionrecord.ArcSeg) float64 {
	squared := func(p sectionrecord.Point2) *big.Rat {
		u := new(big.Rat).Sub(new(big.Rat).SetFloat64(p.U), new(big.Rat).SetFloat64(arc.Center.U))
		v := new(big.Rat).Sub(new(big.Rat).SetFloat64(p.V), new(big.Rat).SetFloat64(arc.Center.V))
		return u.Add(u.Mul(u, u), v.Mul(v, v))
	}
	diff := squared(arc.End)
	diff.Sub(diff, squared(arc.Start))
	if diff.Sign() == 0 {
		return 0
	}
	// |√a − √b| ≤ |a − b| / √b.
	value, _ := diff.Abs(diff).Float64()
	radius := math.Hypot(arc.Start.U-arc.Center.U, arc.Start.V-arc.Center.V)
	return proofbound.UpRound(proofbound.UpRound(value) / math.Nextafter(radius, 0))
}
