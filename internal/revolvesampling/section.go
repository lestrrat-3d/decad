package revolvesampling

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// MeridianMin is the meridian chord minimum: three for a closed circular
// generator, two when both ends lie on the axis, and one otherwise. An
// axis-to-axis circular walk needs an off-axis interior station to sweep a face.
func MeridianMin(w survey2d.SegmentWalk) int {
	if w.Closed {
		return 3
	}
	if w.StartV == 0 && w.EndV == 0 {
		return 2
	}
	return 1
}

// RequireAxisIncidence checks the recorded junctions before sampling. At each
// axis point, a manifold pole has exactly one off-axis walk end and one
// on-axis line end from the same loop. A junction of two on-axis lines that run
// the same way is a point inside the axis stretch: no face stands there, so it
// needs no pole. Two walks stay apart there where their ends round differently,
// such as the axis lines of two joined Revolves. Where corners is true, the sweep is a
// solid's partial turn, and the outer loop may also have two off-axis walk ends
// there. Two junctions at one axis point, or any other pair of walks meeting
// there, refuse the profile.
// Interior chord stations cannot add incidence because ArcStation refuses
// a station on or across the axis.
func RequireAxisIncidence(resolved []revolveaxis.ResolvedWalks, junctions [][]revolvemesh.RevMeridian, corners bool) error {
	seen := map[float64]struct{}{}
	for li, js := range junctions {
		n := len(js)
		for k, s := range js {
			if !s.OnAxis {
				continue
			}
			if _, dup := seen[s.Z]; dup {
				return fmt.Errorf(`%w: two recorded boundary junctions meet the revolve axis at the same point, so the swept solid pinches there`, decaderr.ErrDegenerate)
			}
			seen[s.Z] = struct{}{}
			prev := (k + n - 1) % n
			incoming := resolved[li].Kinds[prev] == revolveaxis.WallAxis
			outgoing := resolved[li].Kinds[k] == revolveaxis.WallAxis
			if incoming && outgoing && sameAxisSense(resolved[li].Walks[prev], resolved[li].Walks[k]) {
				continue
			}
			if incoming == outgoing && (incoming || li != 0 || !corners) {
				return fmt.Errorf(`%w: the recorded boundary meets the revolve axis at a junction with %s, which sweeps no manifold pole`, decaderr.ErrDegenerate, axisIncidenceReason(incoming))
			}
		}
	}
	return nil
}

// sameAxisSense reports that two on-axis walks both run up the axis, or both
// down it.
func sameAxisSense(a, b survey2d.SideWalk) bool {
	up, down := a.EndU-a.StartU, b.EndU-b.StartU
	return up > 0 && down > 0 || up < 0 && down < 0
}

func axisIncidenceReason(bothAxis bool) string {
	if bothAxis {
		return "two on-axis segments"
	}
	return "two off-axis segments"
}

// OffAxisWalk returns the first circular generator whose meridian polyline
// contains no off-axis sample. Such a generator sweeps no face at the current
// chord count, so the caller can refine that walk.
func OffAxisWalk(resolved []revolveaxis.ResolvedWalks, samples [][]revolvemesh.RevMeridian) (int, int, bool) {
	for li, r := range resolved {
		offAxis := map[int]bool{}
		for _, s := range samples[li] {
			if !s.OnAxis {
				offAxis[s.Walk] = true
			}
		}
		for k, w := range r.Walks {
			if w.IsCircular() && r.Kinds[k] != revolveaxis.WallAxis && !offAxis[k] {
				return li, k, true
			}
		}
	}
	return 0, 0, false
}

// SectionPoints flattens the meridian polylines in ring allocation order.
// The third result holds each sample's outgoing chord sagitta for the section
// clearance proof.
func SectionPoints(samples [][]revolvemesh.RevMeridian) ([]sectionrecord.Point2, [][]int, [][]float64) {
	var pts []sectionrecord.Point2
	var loopIdx [][]int
	var loopSag [][]float64
	for _, loop := range samples {
		base := len(pts)
		idx := make([]int, len(loop))
		sag := make([]float64, len(loop))
		for k, s := range loop {
			pts = append(pts, sectionrecord.Point2{U: s.Z, V: s.Rho})
			idx[k] = base + k
			sag[k] = s.Sag
		}
		loopIdx = append(loopIdx, idx)
		loopSag = append(loopSag, sag)
	}
	return pts, loopIdx, loopSag
}

// CapSegmentArea bounds the area between each partial cap's curved walks and
// their chords. Circular walks use their segment areas. A free-form cell's
// curve and chord both lie in the cell's proven sagitta tube, whose area is
// bounded by SectionDisplacementArea. Holes cannot cancel the outer loop.
func CapSegmentArea(resolved []revolveaxis.ResolvedWalks, counts [][]int,
	chains [][]*freeform.FreeformChain) (float64, error) {
	total := 0.0
	for li, r := range resolved {
		for k, w := range r.Walks {
			if w.Kind == survey2d.WalkFreeform {
				if len(chains) <= li || len(chains[li]) <= k || chains[li][k] == nil ||
					len(chains[li][k].CellArcUpper) != counts[li][k] {
					return 0, fmt.Errorf(`%w: a partial revolve cap lacks the free-form walk's certified chord chain`,
						decaderr.ErrUnsupported)
				}
				chain := chains[li][k]
				for _, arcUpper := range chain.CellArcUpper {
					total = proofbound.AbsSumUpper(total,
						proofbound.SectionDisplacementArea(chain.Sagitta, 1, arcUpper))
				}
				continue
			}
			if !w.IsCircular() {
				continue
			}
			total = proofbound.AbsSumUpper(total,
				revolvemesh.ChordSegmentArea(w.Radius, math.Abs(w.Th1-w.Th0), counts[li][k]))
		}
	}
	return total, nil
}
