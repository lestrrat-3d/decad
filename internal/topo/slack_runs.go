package topo

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// SlackRun is Count consecutive groups of Size facets, from facet First, each holding Each of its mesh's area slack:
// for every part of the group's true piece and the part of the held facets that stands for it, the two areas differ
// by no more than Each.
type SlackRun struct {
	First, Size, Count int
	Each               float64
	// Along says that the run is one group (Count 1), a wall whose Each lies evenly over its height: a part of it
	// between two heights owes only the fraction of the height between them. Every corner of its facets is one of the
	// vertices Low at the wall's foot or one of High at its top.
	Along     bool
	Low, High [2]int
}

// SlackRuns says which part of a mesh's AreaSlack belongs to which facets. A mesher states it only where Each above is
// proven of any part, not of the group's two totals alone, and where its total counts every group's Each in full.
// Facets outside the runs, and whatever else the total holds, belong to no facet.
type SlackRuns struct {
	runs  []SlackRun
	total float64
	first *[3]int
	n     int
}

// SetSlackRuns records runs for m as it stands, with m.AreaSlack the total that holds them.
func (m *Mesh) SetSlackRuns(runs []SlackRun) {
	if len(runs) == 0 || len(m.Triangles) == 0 {
		m.Runs = nil
		return
	}
	m.Runs = &SlackRuns{runs: runs, total: m.AreaSlack, first: &m.Triangles[0], n: len(m.Triangles)}
}

// Charge is the part of slack, a mesh's area slack, that the facets of tris with near[t] >= 0 owe: slack less the
// shares of the groups that hold no such facet. It is slack itself where r is nil or was not recorded for tris, or
// where slack has been set below the total r was recorded with.
func (r *SlackRuns) Charge(tris [][3]int, slack float64, near []float64) float64 {
	return r.ChargeIn(nil, tris, slack, near, Box{})
}

// ChargeIn is Charge for the parts of those facets inside box, whose corners are verts: an Along share is also less
// the part of it outside box. A nil verts reads every share as a whole.
func (r *SlackRuns) ChargeIn(verts []r3.Vec, tris [][3]int, slack float64, near []float64, box Box) float64 {
	if r == nil || len(tris) != r.n || len(near) != r.n || &tris[0] != r.first || !(slack >= r.total) {
		return slack
	}
	far := 0.0 // never above the exact sum of the far groups' shares
	for _, run := range r.runs {
		for g := range run.Count {
			t := run.First + g*run.Size
			used := false
			for _, b := range near[t : t+run.Size] {
				used = used || b >= 0
			}
			free := run.Each
			if used {
				if !run.Along || verts == nil {
					continue
				}
				free = math.Nextafter(run.Each*(1-heightFraction(verts, run.Low, run.High, box)), 0)
			}
			far = math.Max(0, math.Nextafter(far+free, 0))
		}
	}
	if far == 0 {
		return slack
	}
	return math.Min(slack, math.Max(0, proofbound.UpRound(slack-far)))
}

// heightFraction is at least the fraction of a wall's height at which its facets, whose corners are the vertices low
// and high, meet box, and at most 1.
//
// A point of a facet at the fraction s of the height is a mean of the facet's corners in which those of high weigh s
// together. So for any vector d, its product with d lies between (1-s)·min(low) + s·min(high) and
// (1-s)·max(low) + s·max(high), over the products of the corners. A point in box has a product between the least and
// the most of box, which bounds s from both sides. This holds whatever way d points, so the held vertices need not
// show the true direction of the height. A d that does not part low from high gives the whole.
func heightFraction(verts []r3.Vec, low, high [2]int, box Box) float64 {
	from := verts[low[0]]
	d := verts[high[0]].Sub(from)
	foot := [2]float64{0, d.Dot(verts[low[1]].Sub(from))}
	top := [2]float64{d.Dot(d), d.Dot(verts[high[1]].Sub(from))}
	least, most, size := 0.0, 0.0, 0.0
	for _, c := range [3][4]float64{
		{d.X, box.Lo.X - from.X, box.Hi.X - from.X, max(math.Abs(box.Lo.X), math.Abs(box.Hi.X), math.Abs(from.X),
			math.Abs(verts[low[1]].X), math.Abs(verts[high[0]].X), math.Abs(verts[high[1]].X))},
		{d.Y, box.Lo.Y - from.Y, box.Hi.Y - from.Y, max(math.Abs(box.Lo.Y), math.Abs(box.Hi.Y), math.Abs(from.Y),
			math.Abs(verts[low[1]].Y), math.Abs(verts[high[0]].Y), math.Abs(verts[high[1]].Y))},
		{d.Z, box.Lo.Z - from.Z, box.Hi.Z - from.Z, max(math.Abs(box.Lo.Z), math.Abs(box.Hi.Z), math.Abs(from.Z),
			math.Abs(verts[low[1]].Z), math.Abs(verts[high[0]].Z), math.Abs(verts[high[1]].Z))},
	} {
		p, q := c[0]*c[1], c[0]*c[2]
		least, most = least+min(p, q), most+max(p, q)
		size += math.Abs(c[0]) * c[3]
	}
	// Each product and sum here is a few float operations on terms of at most twice size, and pad is far above their
	// rounding.
	pad := 0x1p-40 * size
	footLo, footHi := min(foot[0], foot[1])-pad, max(foot[0], foot[1])+pad
	topLo, topHi := min(top[0], top[1])-pad, max(top[0], top[1])+pad
	if !(topLo > footLo) || !(topHi > footHi) || proofbound.IsNonFinite(size) {
		return 1
	}
	start := min(1, max(0, (least-pad-footHi)/(topHi-footHi)))
	end := min(1, max(0, (most+pad-footLo)/(topLo-footLo)))
	// The last term is far above the rounding of the two quotients, each at most 1, and of the difference.
	covered := end - start + 0x1p-40
	if math.IsNaN(covered) {
		return 1
	}
	return min(1, max(0, covered))
}

// Stated is the runs r records for tris under the total slack, or nil where Charge would not read them.
func (r *SlackRuns) Stated(tris [][3]int, slack float64) []SlackRun {
	if r == nil || len(tris) != r.n || &tris[0] != r.first || !(slack >= r.total) {
		return nil
	}
	return r.runs
}
