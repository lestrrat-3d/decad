package gatediameter

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/diameter"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// capOutline is the convex hull of the stations on the outer loop of a cap-loop chamfer whose outer loop is not
// chamfered, counterclockwise. capBlendGatePoints lists each of these stations at both cap levels, so every point over
// the hull between the caps lies in the convex hull of listed points.
//
// No such point p ends the greatest distance between points of the list. Seen from any point q, the distance grows without
// a break along at least one of the two directions of a line through p, and strictly so. Going that way as far as the hull
// reaches, and from there on to a corner, finds a listed point farther from q than p is. So leaving p out leaves the
// greatest distance as it is. This needs no property of the hole p lies on, only its place: a hole that meets the outline
// is part of the outer loop, and a hole near the outline can reach past the chords between the stations. margin keeps the
// points of such a hole.
//
// margin also carries the claim over to the held points and to the lengths the scan compares. Let M be the largest of the
// section's coordinates, the levels, and the coordinates of the frame's origin and of the placement's translation. margin
// is M/2²⁰, and a distance D between listed points is at most 4M. Moving p by margin inside the hull gains at least about
// margin²/2D >= M/2⁴³. Two roundings stand against that gain, each for both distances that compete:
//   - placing a point (Payload.Point) rounds each coordinate at most 12 times, at numbers of size 6M or less. That moves
//     the point by less than M/2⁴⁶, and the two distances, with two ends each, by less than M/2⁴⁴ together.
//   - the scan's float length of a pair is within D/2⁴⁹ of its distance (diameter.skipMargin counts the roundings), which
//     is less than M/2⁴⁶ for the two together.
//
// Their sum is below 3M/2⁴⁵, less than the gain. So no pair with p wins the scan, the winning pair is the same one with p
// and without it, and its length, which is then read exactly and rounded down, is the same bit for bit.
//
// The published diameter subtracts the largest allowance among the points read. Leaving points out can lower that
// allowance and never raises it, so the published value can grow, never shrink, and it stays a proven lower bound: every
// point that is read is a point of the body within the allowance that remains.
type capOutline struct {
	hull   [][2]float64
	margin float64
}

// readOutline is the outline of cbp. It is empty, and holds nothing, where a cap cuts the outer loop back or the loop has
// no stations.
func readOutline(budget *proofbound.WorkBudget, cbp capblend.Payload, memo *diameter.StationMemo) (capOutline, error) {
	if cbp.StartLoops[0] || cbp.EndLoops[0] || len(cbp.Profile.Holes) == 0 {
		return capOutline{}, nil
	}
	stations, ok, err := memo.SectionStations(budget, []sectionrecord.LoopRecord{cbp.Profile.Outer}, freeform.NewFreeformWork())
	if err != nil || !ok {
		return capOutline{}, err
	}
	points := make([][2]float64, len(stations))
	size := math.Max(math.Abs(cbp.Z0), math.Abs(cbp.Z1))
	for i, s := range stations {
		points[i] = [2]float64{s.U, s.V}
		size = math.Max(size, math.Max(math.Abs(s.U), math.Abs(s.V)))
	}
	for _, v := range []r3.Vec{cbp.Frame.Origin(), cbp.Xform.Translation()} {
		size = math.Max(size, math.Max(math.Abs(v.X), math.Max(math.Abs(v.Y), math.Abs(v.Z))))
	}
	return capOutline{hull: hullOf(points), margin: size * 0x1p-20}, nil
}

// holds reports that the disc of radius r about (u, v) lies inside the hull by more than the margin.
func (o capOutline) holds(u, v, r float64) bool {
	if len(o.hull) < 3 {
		return false
	}
	for i, a := range o.hull {
		b := o.hull[(i+1)%len(o.hull)]
		du, dv := b[0]-a[0], b[1]-a[1]
		if !(du*(v-a[1])-dv*(u-a[0]) > (r+o.margin)*math.Hypot(du, dv)) {
			return false
		}
	}
	return true
}

// holdsLoop is holds for a loop that is one circle. It is false for any other loop.
func (o capOutline) holdsLoop(loop sectionrecord.LoopRecord) bool {
	if len(loop.Segments) != 1 {
		return false
	}
	c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
	return ok && o.holds(c.Center.U, c.Center.V, c.Radius.Base())
}

// hullOf returns the corners of the points' convex hull counterclockwise, sorting points.
func hullOf(points [][2]float64) [][2]float64 {
	slices.SortFunc(points, func(a, b [2]float64) int { return slices.Compare(a[:], b[:]) })
	var hull [][2]float64
	for range 2 {
		start := len(hull)
		for _, p := range points {
			for len(hull) >= start+2 {
				a, b := hull[len(hull)-2], hull[len(hull)-1]
				// float64() rounds each product: fused, the difference keeps one product's rounding error and turns a corner
				// between two stations that all but coincide.
				if float64((b[0]-a[0])*(p[1]-a[1]))-float64((b[1]-a[1])*(p[0]-a[0])) > 0 {
					break
				}
				hull = hull[:len(hull)-1]
			}
			hull = append(hull, p)
		}
		hull = hull[:len(hull)-1]
		slices.Reverse(points)
	}
	return hull
}
