package topo

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// SlackRun is Count consecutive groups of Size facets, from facet First, each holding Each of its mesh's area slack:
// for every part of the group's true piece and the part of the held facets that stands for it, the two areas differ
// by no more than Each.
type SlackRun struct {
	First, Size, Count int
	Each               float64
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
			if !used {
				far = math.Max(0, math.Nextafter(far+run.Each, 0))
			}
		}
	}
	if far == 0 {
		return slack
	}
	return math.Min(slack, math.Max(0, proofbound.UpRound(slack-far)))
}
