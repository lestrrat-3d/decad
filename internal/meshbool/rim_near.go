package meshbool

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// nearFacets indexes the facets of an operand that come near some windows, for a reading that asks for little else. A
// search inside one of the windows needs the index alone. Any other reads every facet, so no answer leaves a facet out.
type nearFacets struct {
	windows [][2]r3.Vec
	tree    BoxTree // over the grown boxes of facets, in their order
	facets  []int
}

// nearScan is how many facets a pass over all their boxes reads for one unit of work.
const nearScan = 4

// readNear prepares m for the readings in windows. The operand is a compact copy: it gets its facets' boxes, and unitNormal
// works out the normals of the facets it is asked for.
func (m *cornerMesh) readNear(windows [][2]r3.Vec) {
	if m.spend(rimCornerWork*len(windows) + len(m.bm.Tris)); m.err != nil {
		return
	}
	bm := *m.bm
	bm.Boxes = make([][2]r3.Vec, len(bm.Tris))
	hull := [2]r3.Vec{}
	for i, w := range windows {
		if i == 0 {
			hull = w
		}
		hull = [2]r3.Vec{{X: min(hull[0].X, w[0].X), Y: min(hull[0].Y, w[0].Y), Z: min(hull[0].Z, w[0].Z)},
			{X: max(hull[1].X, w[1].X), Y: max(hull[1].Y, w[1].Y), Z: max(hull[1].Z, w[1].Z)}}
	}
	near := &nearFacets{windows: windows}
	index := NewBoxTree(windows)
	var boxes [][2]r3.Vec
	var met []int
	for t, tri := range bm.Tris {
		if t%alongPoll == 0 {
			if m.err = m.ctx.Err(); m.err != nil {
				return
			}
		}
		bm.Boxes[t] = TriBox(bm.Verts, tri)
		box := growBox(bm.Boxes[t], bm.FacetBound[t])
		if len(windows) == 0 || !BoxesOverlap(box, hull) {
			continue
		}
		if m.spend(8); m.err != nil {
			return
		}
		if met, m.err = index.appendOverlapsWork(met[:0], box, m.charge); m.err != nil {
			return
		}
		if len(met) > 0 {
			near.facets, boxes = append(near.facets, t), append(boxes, box)
		}
	}
	if m.spend(16 * len(boxes)); m.err != nil {
		return
	}
	near.tree = NewBoxTree(boxes)
	m.bm, m.part = &bm, near
}

// partOverlaps is overlapsWithin for a mesh readNear prepared.
func (m *cornerMesh) partOverlaps(dst []int, box [2]r3.Vec, within *slabBox) []int {
	if m.spend(rimCornerWork); m.err != nil {
		return dst
	}
	for i := range m.part.windows {
		// The windows are read in their order, and the next search mostly falls in the last one's.
		k := (m.window + i) % len(m.part.windows)
		if !boxCovers(m.part.windows[k], box) {
			continue
		}
		m.spend(i / nearScan)
		m.window = k
		from := len(dst)
		if dst, m.err = m.part.tree.appendWithinPaid(dst, box, within, 0, m.charge); m.err != nil {
			return dst[:from]
		}
		for j := from; j < len(dst); j++ {
			dst[j] = m.part.facets[dst[j]]
		}
		slices.Sort(dst[from:]) // As the pass over every facet lists them, so the windows change no answer.
		return dst
	}
	if m.spend((len(m.part.windows) + 2*len(m.bm.Tris)) / nearScan); m.err != nil {
		return dst
	}
	for t := range m.bm.Boxes {
		b := &m.bm.Boxes[t]
		if grown := growBox(*b, m.bm.FacetBound[t]); BoxesOverlap(box, grown) && (within == nil || !within.misses(&grown)) {
			dst = append(dst, t)
		}
	}
	return dst
}

func boxCovers(outer, inner [2]r3.Vec) bool {
	return outer[0].X <= inner[0].X && inner[1].X <= outer[1].X && outer[0].Y <= inner[0].Y && inner[1].Y <= outer[1].Y &&
		outer[0].Z <= inner[0].Z && inner[1].Z <= outer[1].Z
}

// sideAnchors holds a point in each facet beside the segment last read, near the segment. The points choose which way
// containsNear looks and prove nothing.
type sideAnchors struct {
	s     [2]r3.Vec
	reach float64
	at    []r3.Vec
}

// maxAnchors is how many ways containsNear tries for one point.
const maxAnchors = 6

// containsNear is contains by a way from p to a point q near by. The held boundary is closed, every facet faces out of the
// set, and no point lies in the set twice over. So along a way that meets the boundary only inside facets, each crossing
// against the facet's normal enters the set, each crossing along it leaves it, and the crossings out less those in are
// w(p) − w(q), for w 1 in the set and 0 outside. Where that is 1, p lies in the set, and where it is −1, outside. Where it
// is 0, or the way touches a facet's edge or plane at an end, another q is tried, and after some p stays unknown.
//
// overlaps lists every facet that comes near the way, and OrientSign is exact, so no crossing is left out or misread.
//
// The held mesh must be closed, must not cross itself and must face outward. Closure and each shell's direction are audited
// when a faceted body is built, and crossing is a held check that results inherit. So a caller that answers about the true
// solid must have passed topo.RequireHeldChecksStated, as ContactPair does; Body.Tessellate states its bound subject to
// those checks.
func (m *cornerMesh) containsNear(p r3.Vec) (inside, known bool) {
	b, a := &m.beside, &m.anchors
	if a.s != b.s || a.reach != b.reach || len(a.at) == 0 {
		if m.spend(4 * len(b.facets)); m.err != nil {
			return false, false
		}
		a.s, a.reach, a.at = b.s, b.reach, a.at[:0]
		mid := b.s[0].Add(b.s[1]).Scale(0.5)
		for _, f := range b.facets {
			t := TriCorners(m.bm, f.facet)
			// The nearest point may lie on an edge, where no way may pass, so this goes a little into the facet.
			at := triNearest(mid, t)
			in := t[0].Add(t[1]).Add(t[2]).Scale(1. / 3).Sub(at)
			a.at = append(a.at, at.Add(in.Scale(min(1, 0.1*b.reach/(in.Len()+0x1p-60)))))
		}
	}
	region := segmentBox(b.s, b.reach)
	var tried [maxAnchors]int
	m.spend(scanWork(len(a.at)))
	for n := range tried {
		best, least := -1, math.Inf(1)
		for i, at := range a.at {
			if d := at.Sub(p); d.Dot(d) < least && !slices.Contains(tried[:n], i) {
				best, least = i, d.Dot(d)
			}
		}
		if best < 0 || m.err != nil {
			break
		}
		tried[n] = best
		q := p.Add(a.at[best].Sub(p).Scale(1 + 0x1p-6))
		box := [2]r3.Vec{{X: min(p.X, q.X), Y: min(p.Y, q.Y), Z: min(p.Z, q.Z)}, {X: max(p.X, q.X), Y: max(p.Y, q.Y), Z: max(p.Z, q.Z)}}
		facets := b.found
		if !boxCovers(region, box) {
			facets = m.overlaps(nil, box)
		}
		if out, ok := m.crossings(p, q, box, facets); ok && (out == 1 || out == -1) {
			return out == 1, m.err == nil
		}
	}
	return false, false
}

// crossings counts the facets the way from p to q leaves the set through, less those it enters it through. It reports false
// where the way is not proven to meet the facets inside them, off its ends.
func (m *cornerMesh) crossings(p, q r3.Vec, box [2]r3.Vec, facets []int) (int, bool) {
	out, read := 0, 0
	defer func() { m.spend(scanWork(len(facets)) + 4*read) }()
	for _, f := range facets {
		if !boxesOverlapByRef(&box, &m.bm.Boxes[f]) {
			continue
		}
		read++
		t := TriCorners(m.bm, f)
		from, to := proof.OrientSign(t[0], t[1], t[2], p), proof.OrientSign(t[0], t[1], t[2], q)
		if from == to && from != 0 {
			continue
		}
		neg, pos, zero := false, false, from == 0 || to == 0
		for k := range 3 {
			switch proof.OrientSign(p, q, t[k], t[(k+1)%3]) {
			case -1:
				neg = true
			case 1:
				pos = true
			default:
				zero = true
			}
		}
		if neg && pos {
			continue // The whole line passes beside the facet.
		}
		if zero {
			return 0, false
		}
		out -= from
	}
	return out, true
}

// triNearest is about the point of t nearest to p.
func triNearest(p r3.Vec, t [3]r3.Vec) r3.Vec {
	n := t[1].Sub(t[0]).Cross(t[2].Sub(t[0]))
	if nn := n.Dot(n); nn > 0 {
		if foot := p.Sub(n.Scale(n.Dot(p.Sub(t[0])) / nn)); PointInTriangle(foot, t, n) {
			return foot
		}
	}
	best, least := t[0], math.Inf(1)
	for k := range 3 {
		a, e := t[k], t[(k+1)%3].Sub(t[k])
		along := 0.0
		if l := e.Dot(e); l > 0 {
			along = max(0, min(1, p.Sub(a).Dot(e)/l))
		}
		at := a.Add(e.Scale(along))
		if d := at.Sub(p); d.Dot(d) < least {
			best, least = at, d.Dot(d)
		}
	}
	return best
}
