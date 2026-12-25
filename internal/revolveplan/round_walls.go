package revolveplan

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// RoundWall is one round wall of a full turn: a meridian line along the axis and off it. Prism is the cylinder between the
// wall's two rims. Its Z coordinate and the spans count along the axis from the frame's origin.
type RoundWall struct {
	Prism prismrecord.Payload
	// Others holds what every other meridian segment covers along the axis, but for the lines on the axis, and Reach is at
	// least the distance of every meridian point from the axis.
	//
	// Where no span meets a slab across the axis that Prism holds, the solid in that slab is Prism's: over each height there
	// the meridian region is a bounded set with no end but the axis and the wall. A line on the axis bounds no material there,
	// because the turn is full.
	Others [][2]float64
	Reach  float64
}

// RoundWalls lists the round walls of rp, in the order of the meridian. It holds CylinderSteps' conditions on the turn, the
// axis and the frame, and reads any meridian of whole lines, circles and arcs. ok is false for every other record.
func (rp Payload) RoundWalls() ([]RoundWall, bool) {
	view, ok := rp.axisView()
	if !ok {
		return nil, false
	}
	var walls []RoundWall
	var spans [][2]float64
	var wallOf []int // the span of each wall
	reach := 0.0
	for _, loop := range append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...) {
		for _, seg := range loop.Segments {
			var lo, hi float64
			switch s := seg.(type) {
			case sectionrecord.LineSeg:
				if min(s.TStart, s.TEnd) != 0 || max(s.TStart, s.TEnd) != 1 { // a whole line may run backwards
					return nil, false
				}
				from, to := view.across(s.Start), view.across(s.End)
				lo, hi = min(view.along(s.Start), view.along(s.End)), max(view.along(s.Start), view.along(s.End))
				reach = max(reach, math.Abs(from-view.at), math.Abs(to-view.at))
				if from != to || lo == hi {
					break
				}
				if from == view.at {
					continue
				}
				if radius, exact := exactRadius(from, view.at); exact && radius > rp.Ax.SnapTol {
					walls = append(walls, RoundWall{Prism: view.prism(meridianStep{lo: lo, hi: hi, radius: radius})})
					wallOf = append(wallOf, len(spans))
				}
			case sectionrecord.CircleSeg:
				lo, hi = view.around(s.Center, s.Radius.Base(), &reach)
			case sectionrecord.ArcSeg:
				lo, hi = view.around(s.Center, max(math.Hypot(s.Start.U-s.Center.U, s.Start.V-s.Center.V),
					math.Hypot(s.End.U-s.Center.U, s.End.V-s.Center.V)), &reach)
			default:
				return nil, false
			}
			spans = append(spans, [2]float64{lo, hi})
		}
	}
	reach = intervaljet.Up(reach)
	for i := range walls {
		at := wallOf[i]
		walls[i].Others = append(append([][2]float64(nil), spans[:at]...), spans[at+1:]...)
		walls[i].Reach = reach
	}
	return walls, len(walls) != 0
}

// around is what a circle about c covers along the axis. It takes its farthest point into reach. Both ends are padded by far
// more than the rounding of radius.
func (v axisView) around(c sectionrecord.Point2, radius float64, reach *float64) (float64, float64) {
	radius += (radius + math.Abs(c.U) + math.Abs(c.V)) * 0x1p-40
	*reach = max(*reach, intervaljet.Up(math.Abs(v.across(c)-v.at)+radius))
	return intervaljet.Down(v.along(c) - radius), intervaljet.Up(v.along(c) + radius)
}
