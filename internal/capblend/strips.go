package capblend

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/capcontour"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is agent-docs/tessellation-reach-design.md §7's "Trimmed wall
// strips". A circular wall whose cap window a sharp corner trims inside its
// side window cannot pair side and cap stations by index: station k of one ring
// is then turned against station k of the other, and the cell between them
// leaves the cone by an amount no chord tolerance reduces. Its band is instead
// cut along the cone's own generators at the side stations' azimuths. A
// generator inside the cap window ends at a cap station on the same azimuth; one
// that meets the corner's seam first ends at a point of that seam, which the
// neighbouring patch shares.

const (
	ringSide = iota
	ringCap
	ringSeam
)

// stripRef names one mesh vertex of a band before the vertices exist: a side,
// cap or seam sample of the loop.
type stripRef struct{ ring, i int }

// stripPlan is one loop's strip layout.
type stripPlan struct {
	// flagged marks the corners whose index-paired cells would exceed the chord.
	flagged []bool
	// strip marks the walls whose band is emitted from tris.
	strip []bool
}

// windowInset is how far inside its side window walk w's cap window starts (at
// the walk's start) or ends, in radians: positive inside, negative past it.
func windowInset(w survey2d.SideWalk, j offset2d.Join, atEnd bool) float64 {
	foot := j.M
	if j.Arc {
		foot = j.PB
		if atEnd {
			foot = j.PA
		}
	}
	th, sweep := w.Th0, w.Th1-w.Th0
	if atEnd {
		th = w.Th1
	}
	d := math.Remainder(math.Atan2(foot.V-w.CV, foot.U-w.CU)-th, 2*math.Pi)
	if (sweep < 0) != atEnd {
		d = -d
	}
	return d
}

// flatWindow is the inset below which a window end reads as the side window's.
const flatWindow = 1e-9

// planStrips flags the corners whose pairing by index would put a cell farther
// than chord from its cone, and the walls that then take strips. Below that, the
// band is left exactly as it was.
func planStrips(lm *LoopMesh, chord float64) stripPlan {
	n := len(lm.Walks)
	plan := stripPlan{flagged: make([]bool, n), strip: make([]bool, n)}
	if lm.Joins == nil || !lm.Chamfered || lm.Whole {
		return plan
	}
	inside := func(i int) bool {
		w := lm.Walks[i]
		return windowInset(w, lm.Joins[i], false) > -flatWindow && windowInset(w, lm.Joins[(i+1)%n], true) > -flatWindow
	}
	for i := range n {
		j := lm.Joins[i]
		if j.Arc || j.G1 || j.Standing {
			continue
		}
		p := (i + n - 1) % n
		excess, ok, circular := lm.LocusGap[i], true, false
		for _, side := range []struct {
			walk  int
			atEnd bool
		}{{p, true}, {i, false}} {
			w := lm.Walks[side.walk]
			if !w.IsCircular() {
				continue
			}
			circular = true
			ok = ok && inside(side.walk)
			excess = math.Max(excess, lm.LocusGap[i]+lm.CapRadius[side.walk]*windowInset(w, j, side.atEnd))
		}
		plan.flagged[i] = circular && ok && excess > chord
	}
	for i := range n {
		at := plan.flagged[i] || plan.flagged[(i+1)%n]
		plan.strip[i] = at && (!lm.Walks[i].IsCircular() || inside(i))
	}
	return plan
}

// stripLeast is the chord count each strip wall needs so that its sagitta and
// its seam's chord gap, a quarter of the chord, stay within the chord together.
// No wall takes fewer chords than lm has.
func stripLeast(lm *LoopMesh, plan stripPlan, chord float64) ([]int, error) {
	out := slices.Clone(lm.Count)
	for i, w := range lm.Walks {
		if !plan.strip[i] || !w.IsCircular() {
			continue
		}
		for _, r := range []float64{w.Radius, lm.CapRadius[i]} {
			walk := survey2d.SegmentWalk{Kind: survey2d.WalkCircular, Radius: r, Th0: w.Th0, Th1: w.Th1, Closed: w.Closed}
			count, _, err := tessellation.ChordCount(walk, 0.75*chord, tessellation.ChordWalkMin(walk))
			if err != nil {
				return nil, err
			}
			out[i] = max(out[i], count)
		}
	}
	return out, nil
}

// WantsStrips reports whether a sharp corner of the plain cap-loop chamfer cbp
// trims a circular wall of lm so far that its band should take strips. A draft,
// fillet or loft-source band keeps its own cells.
func WantsStrips(cbp Payload, lm *LoopMesh, chord float64) bool {
	return !cbp.Draft && !cbp.Fillet && cbp.LoftSource == nil && slices.Contains(planStrips(lm, chord).strip, true)
}

// HasStrips reports whether lm's band is cut along its walls' generators.
func (lm *LoopMesh) HasStrips() bool { return lm.strips != nil }

// StripLoop is lm, a loop ChordLoop chorded, with strips where WantsStrips asks
// for them. It does not change lm or read its samples, and answers false when lm
// must stand: no wall takes strips, a step cannot be resolved, or HoldStrips
// refuses. ctx must carry no work budget (proofbound.WithWork), since lm holds
// whatever this trial comes to.
func StripLoop(ctx context.Context, cbp Payload, lm *LoopMesh, chord float64) (LoopMesh, bool) {
	if !WantsStrips(cbp, lm, chord) {
		return LoopMesh{}, false
	}
	plan := planStrips(lm, chord)
	least, err := stripLeast(lm, plan, chord)
	if err != nil {
		return LoopMesh{}, false
	}
	fine := *lm
	fine.Count, fine.SideSag, fine.CapSag = least, slices.Clone(lm.SideSag), slices.Clone(lm.CapSag)
	for i, w := range lm.Walks {
		if w.IsCircular() {
			fine.SideSag[i] = tessellation.ChordSagitta(w.Radius, math.Abs(w.Th1-w.Th0), least[i])
			fine.CapSag[i] = tessellation.ChordSagitta(lm.CapRadius[i], math.Abs(lm.CapTh1[i]-lm.CapTh0[i]), least[i])
		}
	}
	budget := proofbound.NewWorkBudget(ctx)
	if emitSamples(ctx, budget, cbp, &fine) != nil || !buildStrips(ctx, budget, cbp, &fine, plan, chord, lm.Count) ||
		!HoldStrips(lm, &fine) {
		return LoopMesh{}, false
	}
	return fine, true
}

// HoldStrips holds fine, lm with strips, to what lm charges before any vertex is
// placed, and answers false when lm must stand. Every term a face outside the
// strips takes from the loop, in its bound or in the area slack, must be no larger
// than lm's. For each strip wall it then sets what StripsWithin reads: a lower
// bound on the departure lm's band charges there. That is the larger sagitta, the
// skew gap and the corner gap of tessellation.EmitCapBlendBand, without the cells'
// twist.
func HoldStrips(lm, fine *LoopMesh) bool {
	n := len(lm.Walks)
	for i, w := range lm.Walks {
		if fine.Count[i] < lm.Count[i] || !(fine.SideSag[i] <= lm.SideSag[i]) || !(fine.CapSag[i] <= lm.CapSag[i]) ||
			fine.strips[i] == nil && (fine.Count[i] != lm.Count[i] || fine.LocusGap[i] != lm.LocusGap[i] || fine.LocusGap[(i+1)%n] != lm.LocusGap[(i+1)%n]) ||
			w.IsCircular() && !(tessellation.WalkWallSlack(w.SegmentWalk, fine.Count[i], 1) <= tessellation.WalkWallSlack(w.SegmentWalk, lm.Count[i], 1)) {
			return false
		}
	}
	for _, contour := range []bool{false, true} {
		// The offset scales the connector arcs alone, which the two loops share.
		if !(tessellation.CapBlendRingSegmentArea(fine.Proof(), contour, 1) <= tessellation.CapBlendRingSegmentArea(lm.Proof(), contour, 1)) {
			return false
		}
	}
	// The margin covers this function's own rounding, and that of the feet and
	// windows it reads.
	const margin = 1 - 1e-6
	fine.pairedBound, fine.pairedGap, fine.pairedCells = make([]float64, n), make([]float64, n), lm.Count
	for i, w := range lm.Walks {
		if fine.strips[i] == nil {
			continue
		}
		next := (i + 1) % n
		gap := math.Max(lm.LocusGap[i], lm.LocusGap[next])
		// A patch with no corner gap may be charged by its inscribed cells
		// instead, so its area slack has no such lower bound.
		fine.pairedGap[i] = gap
		if w.IsCircular() {
			skew := math.Max(math.Abs(windowInset(w, lm.Joins[i], false)), math.Abs(windowInset(w, lm.Joins[next], true)))
			gap += math.Max(lm.SideSag[i], lm.CapSag[i]) + lm.CapRadius[i]*skew
			if fine.pairedGap[i] > 0 {
				fine.pairedGap[i] = gap
			}
		}
		if !(fine.stripSag[i] <= gap*margin) {
			return false
		}
		fine.pairedBound[i] = gap * margin
		fine.pairedGap[i] *= margin
	}
	return true
}

// stripCharge is one strip wall's band on one cap as emitted: the area slack its
// cells took, and lower bounds on the face bound and the area slack of the
// index-paired cells there.
type stripCharge struct {
	face                    *topo.Face
	slack                   float64
	pairedBound, pairedArea float64
}

// stripRounding is the growth StripsWithin allows a face bound outside the
// strips, over the mesh's largest coordinate: 16 units in the last place.
const stripRounding = 0x1p-48

// StripsWithin reports whether mesh, built over loops with strips that HoldStrips
// held, may replace the index-paired mesh. It reads the figures mesh publishes,
// with every vertex placed. store is each vertex's held rounding, storeArea its
// area allowance (tessellation.StoreAreaAllow), and stretch what the caller
// multiplies every face bound by.
//
//   - A strip wall's face bound is no larger than the index-paired band's.
//   - The area slack is no larger than the index-paired mesh's.
//   - Any other face bound is at most stripRounding times the largest coordinate
//     above the index-paired mesh's. Such a bound is the face's own terms, which
//     HoldStrips held, plus the largest rounding among its vertices, so it grows
//     by no more than that rounding.
//
// It answers false when a figure is not shown to be within these limits.
// agent-docs/tessellation-reach-design.md §7, "What the strips may widen", has the
// proof.
func StripsWithin(mesh *topo.Mesh, store []float64, storeArea, stretch float64, loops ...*LoopMesh) bool {
	paired := map[*topo.Face]float64{}
	var was, now float64
	for _, lm := range loops {
		for _, c := range lm.charges {
			paired[c.face] = math.Max(paired[c.face], c.pairedBound)
			was = freeform.DownRound(was + c.pairedArea)
			now = proofbound.AbsSumUpper(now, c.slack)
		}
	}
	for face, bound := range paired {
		if !(mesh.FaceBound[face] <= freeform.DownRound(bound*stretch)) {
			return false
		}
	}
	// Summing the slack rounds each addition up by at most two units in the last
	// place, and the two meshes add different numbers of terms.
	total := proofbound.AbsSumUpper(mesh.AreaSlack, storeArea)
	summing := proofbound.ProductUpper(total, float64(4*len(mesh.Triangles)+256)*0x1p-50)
	if !(proofbound.AbsSumUpper(now, storeArea, summing) <= was) {
		return false
	}
	reach := 0.0
	for _, v := range mesh.Vertices {
		reach = math.Max(reach, math.Max(math.Abs(v.X), math.Max(math.Abs(v.Y), math.Abs(v.Z))))
	}
	worst := 0.0
	var face *topo.Face
	strip := false
	for t, tri := range mesh.Triangles {
		if f := mesh.Source[t]; f != face {
			face = f
			_, strip = paired[f]
		}
		if !strip {
			worst = math.Max(worst, math.Max(store[tri[0]], math.Max(store[tri[1]], store[tri[2]])))
		}
	}
	return proofbound.ProductUpper(worst, stretch) <= stripRounding*reach
}

// stripLoops is lms with strips on every loop that takes them. It answers false
// when no loop does.
func stripLoops(ctx context.Context, cbp Payload, lms []LoopMesh, chord float64) ([]LoopMesh, bool) {
	out, changed := slices.Clone(lms), false
	for i := range lms {
		if fine, ok := StripLoop(ctx, cbp, &lms[i], chord); ok {
			out[i], changed = fine, true
		}
	}
	if !changed {
		return nil, false
	}
	budget := proofbound.NewWorkBudget(ctx)
	for i := range out {
		if !out[i].HasStrips() {
			if emitSamples(ctx, budget, cbp, &out[i]) != nil {
				return nil, false
			}
		}
	}
	return out, true
}

// maxSeamPieces bounds how finely one generator step of a seam is cut.
const maxSeamPieces = 1024

// seam is one flagged corner's points between its corner (offset 0) and its cap
// foot (offset dc), by rising offset.
type seam struct {
	t    []float64
	refs []int // indices into LoopMesh.SeamPts
}

// seamOffset solves for the offset at which walk w's generator at azimuth th
// meets the offset carrier of its neighbour o. It only places a seam point: the
// point itself is the corner the offset joins resolve at that offset.
func seamOffset(w, o survey2d.SideWalk, th float64) float64 {
	sigma := 1.0
	if w.Th1 < w.Th0 {
		sigma = -1
	}
	eu, ev := math.Cos(th), math.Sin(th)
	if !o.IsCircular() {
		tu, tv := o.EndU-o.StartU, o.EndV-o.StartV
		l := math.Hypot(tu, tv)
		nu, nv := -tv/l, tu/l
		ne := nu*eu + nv*ev
		return (nu*(w.CU-o.StartU) + nv*(w.CV-o.StartV) + w.Radius*ne) / (1 + sigma*ne)
	}
	other := 1.0
	if o.Th1 < o.Th0 {
		other = -1
	}
	du, dv := w.CU-o.CU, w.CV-o.CV
	de := du*eu + dv*ev
	return (du*du + dv*dv + 2*w.Radius*de + w.Radius*w.Radius - o.Radius*o.Radius) /
		(2 * (sigma*de + sigma*w.Radius - other*o.Radius))
}

// wallGens is one wall's lower chain: the vertex each side station's generator
// ends at, as a position along the chain cap ring and seams make.
type wallGens struct {
	// capFirst and capLast are the wall's first and last cap samples.
	capFirst, capLast stripRef
	// capCount is the wall's number of cap samples, capFirst included.
	capCount int
	// caps holds the cap sample of every generator that reaches the cap, and
	// startT and endT the seam offset of every generator that meets a seam.
	caps         map[int]int
	startT, endT map[int]float64
}

// buildStrips rewrites the cap ring of every strip wall onto its side stations'
// azimuths, resolves the seam points of every flagged corner, and writes each
// strip wall's triangles in the end cap's winding. It answers false when
// anything it needs cannot be resolved or a triangle does not face out of its
// patch; the caller then keeps the index-paired band, which holds at any chord.
// paired is that band's chord counts: every cap chord here is shorter than its.
func buildStrips(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, lm *LoopMesh, plan stripPlan, chord float64, paired []int) bool {
	n := len(lm.Walks)
	dc := cbp.LoopOffset(lm.LoopIndex)
	sideIndex := func(i, k int) stripRef {
		if k == lm.Count[i] {
			return stripRef{ringSide, lm.SideStart[(i+1)%n]}
		}
		return stripRef{ringSide, lm.SideStart[i] + k}
	}

	// The cap ring, walk by walk: a strip wall keeps its foot and takes the
	// side azimuths strictly inside its cap window. A side step can be longer
	// than a chord of the index-paired ring, so a longer gap is cut again.
	var pts []sectionrecord.Point2
	var bounds []proofbound.WalkEndBound
	wallStart, arcStart := make([]int, n), make([]int, n)
	gens := make([]wallGens, n)
	capCount, capChords, capSag := slices.Clone(lm.Count), slices.Clone(lm.Count), slices.Clone(lm.CapSag)
	for i := range arcStart {
		arcStart[i] = -1
	}
	for i, w := range lm.Walks {
		wallStart[i] = len(pts)
		old := lm.CapWallStart[i]
		if !plan.strip[i] || !w.IsCircular() {
			count := 1
			if w.IsCircular() {
				count = lm.Count[i]
			}
			pts = append(pts, lm.CapPts[old:old+count]...)
			bounds = append(bounds, lm.CapBound[old:old+count]...)
		} else {
			g := &gens[i]
			g.caps, g.startT, g.endT = map[int]int{}, map[int]float64{}, map[int]float64{}
			sweep := w.Th1 - w.Th0
			step := math.Abs(sweep) / float64(lm.Count[i])
			first := windowInset(w, lm.Joins[i], false) / step
			last := float64(lm.Count[i]) - windowInset(w, lm.Joins[(i+1)%n], true)/step
			pts = append(pts, lm.CapPts[old])
			bounds = append(bounds, lm.CapBound[old])
			window := math.Abs(lm.CapTh1[i] - lm.CapTh0[i])
			ring := capRing{from: first * step, at: first * step, most: window / float64(paired[i]+1) * (1 - 0x1p-20)}
			station := func(turn float64) {
				th := w.Th0 + math.Copysign(turn, sweep)
				p := sectionrecord.Point2{U: w.CU + lm.CapRadius[i]*math.Cos(th), V: w.CV + lm.CapRadius[i]*math.Sin(th)}
				pts = append(pts, p)
				bounds = append(bounds, tessellation.CapStationBound(w.CU, w.CV, lm.CapRadius[i], th, p.U, p.V))
			}
			for k := 1; k < lm.Count[i]; k++ {
				th := w.Th0 + sweep*float64(k)/float64(lm.Count[i])
				switch x := float64(k); {
				case x > first+1.0/64 && x < last-1.0/64:
					if !ring.advance(x*step, station) {
						return false
					}
					g.caps[k] = len(pts)
					station(x * step)
				case x < first-1.0/64 && plan.flagged[i]:
					g.startT[k] = seamOffset(w, lm.Walks[(i+n-1)%n], th)
				case x > last+1.0/64 && plan.flagged[(i+1)%n]:
					g.endT[k] = seamOffset(w, lm.Walks[(i+1)%n], th)
				}
			}
			if !ring.advance(last*step, station) {
				return false
			}
			if capChords[i] = ring.chords(window); capChords[i] <= paired[i] {
				return false
			}
			capSag[i] = tessellation.ChordSagitta(lm.CapRadius[i], window, capChords[i])
			capCount[i] = len(pts) - wallStart[i]
			g.capCount = capCount[i]
		}
		j := (i + 1) % n
		if lm.CapArcStart[j] < 0 {
			continue
		}
		arcStart[j] = len(pts)
		old = lm.CapArcStart[j]
		pts = append(pts, lm.CapPts[old:old+lm.ArcCount[j]]...)
		bounds = append(bounds, lm.CapBound[old:old+lm.ArcCount[j]]...)
	}
	for i := range n {
		gens[i].capFirst = stripRef{ringCap, wallStart[i]}
		next := tessellation.CapBlendNextCapSample(arcStart, wallStart, (i+1)%n)
		gens[i].capLast = stripRef{ringCap, next}
	}

	// The seams: the generator hits of both walls, then cut until each piece's
	// chord gap is a quarter of the chord.
	seams := make([]*seam, n)
	var seamPts []sectionrecord.Point2
	var seamS, seamBound []float64
	gap := slices.Clone(lm.LocusGap)
	for c := range n {
		if !plan.flagged[c] {
			continue
		}
		p := (c + n - 1) % n
		var hits []float64
		for _, m := range []map[int]float64{gens[c].startT, gens[p].endT} {
			for _, t := range m {
				if !(t > 0 && t < dc) {
					return false
				}
				hits = append(hits, t)
			}
		}
		// Two walls of equal shape meet the seam at offsets that differ only by
		// rounding. They share one seam point, which lies on both cones.
		slices.Sort(hits)
		ends := []float64{0}
		for _, t := range hits {
			if t-ends[len(ends)-1] > flatWindow*dc {
				ends = append(ends, t)
				continue
			}
			for _, m := range []map[int]float64{gens[c].startT, gens[p].endT} {
				for k, v := range m {
					if v == t {
						m[k] = ends[len(ends)-1]
					}
				}
			}
		}
		ends = append(ends, dc)
		s := &seam{}
		worst := 0.0
		for k := range len(ends) - 1 {
			a, b := ends[k], ends[k+1]
			whole, ok := capcontour.SeamChordGapUpper(lm.Walks[p], lm.Walks[c], a, b)
			if !ok {
				return false
			}
			pieces := math.Max(1, math.Ceil(math.Sqrt(whole/(chord/4))))
			if !(pieces <= maxSeamPieces) {
				return false
			}
			prev := a
			for m := 1; m <= int(pieces); m++ {
				t := b
				if m < int(pieces) {
					t = a + (b-a)*float64(m)/pieces
				}
				piece, ok := capcontour.SeamChordGapUpper(lm.Walks[p], lm.Walks[c], prev, t)
				if !ok {
					return false
				}
				worst, prev = math.Max(worst, piece), t
				if t == dc {
					continue
				}
				if budget.Step() != nil {
					return false
				}
				joins, err := capband.OffsetJoins(budget, lm.Walks, t, offset2d.ShellTol, cbp.ConeCorners)
				if err != nil || joins[c].Arc {
					return false
				}
				delta, err := capband.LoopContourDelta(ctx, lm.Loop, t, 0, offset2d.ShellTol, cbp.ConeCorners)
				if err != nil {
					return false
				}
				s.t = append(s.t, t)
				s.refs = append(s.refs, len(seamPts))
				seamPts = append(seamPts, joins[c].M)
				seamS = append(seamS, t/dc)
				seamBound = append(seamBound, delta)
			}
		}
		seams[c] = s
		gap[c] = math.Min(gap[c], worst)
	}

	point := func(r stripRef) (sectionrecord.Point2, float64) {
		switch r.ring {
		case ringSide:
			return lm.SidePts[r.i], 0
		case ringCap:
			return pts[r.i], 1
		}
		return seamPts[r.i], seamS[r.i]
	}
	b := stripBuilder{lm: lm, dc: dc, ds: cbp.LoopSetback(lm.LoopIndex).Ds, point: point}
	tris := make([][][3]stripRef, n)
	sag := make([]float64, n)
	for i, w := range lm.Walks {
		if !plan.strip[i] {
			continue
		}
		start, end := seams[i], seams[(i+1)%n]
		var out [][3]stripRef
		var ok bool
		if w.IsCircular() {
			out, ok = b.circle(i, gens[i], start, end, sideIndex)
			if ok {
				sag[i] = b.sagitta(w, lm.CapRadius[i], out, bounds, seamBound)
			}
		} else {
			out, ok = b.line(i, gens[i], start, end, sideIndex)
		}
		if !ok {
			return false
		}
		tris[i] = out
	}

	lm.CapPts, lm.CapBound, lm.CapWallStart = pts, bounds, wallStart
	if lm.CapArcStart != nil {
		lm.CapArcStart = arcStart
	}
	lm.CapCount = capCount
	lm.SeamPts, lm.SeamS, lm.SeamBound = seamPts, seamS, seamBound
	lm.strips, lm.stripSag = tris, sag
	lm.LocusGap = gap
	lm.CapSag, lm.CapChords = capSag, capChords
	return true
}

// capRing follows one strip wall's cap ring by its turn from the wall's start.
type capRing struct {
	from, at float64 // the ring's first turn and its last so far
	most     float64 // the longest chord wanted
	longest  float64 // the longest chord made
}

// advance ends a chord at turn to, after cutting the gap before it into equal
// chords no longer than most. station adds each cut's sample. It answers false
// when the ring would turn back or take too many samples.
func (r *capRing) advance(to float64, station func(float64)) bool {
	gap := to - r.at
	pieces := math.Ceil(gap / r.most)
	if !(gap > 0) || !(pieces <= freeform.MaxChordsPerWalk) {
		return false
	}
	at := r.at
	for m := 1; m <= int(pieces); m++ {
		next := to
		if m < int(pieces) {
			next = at + gap*float64(m)/pieces
			station(next)
		}
		r.longest, r.at = math.Max(r.longest, next-r.at), next
	}
	return true
}

// chords is the largest number of equal chords over window that are each at
// least as long as the ring's longest. The longest chord takes 2⁻⁴⁵ for the
// rounding of its turns, and the ring must span the window to that much.
func (r *capRing) chords(window float64) int {
	const round = 0x1p-45
	if !(math.Abs(r.at-r.from-window) <= round) {
		return 0
	}
	n := math.Floor(window / (r.longest + round))
	if !(n >= 1 && n <= freeform.MaxChordsPerWalk) {
		return 0
	}
	if n*(r.longest+round) > window {
		n--
	}
	return int(n)
}

type stripBuilder struct {
	lm     *LoopMesh
	dc, ds float64
	point  func(stripRef) (sectionrecord.Point2, float64)
}

// faces reports whether tri faces out of walk w's patch at each of its corners:
// the patch's outward normal there is the wall's own, tipped towards the cap by
// dc/ds. With the end cap's winding every triangle must, so that the patch's
// projection onto the denoted surface has no fold.
func (b stripBuilder) faces(w survey2d.SideWalk, tri [3]stripRef) bool {
	var p [3][3]float64
	for k, r := range tri {
		q, s := b.point(r)
		p[k] = [3]float64{q.U, q.V, s * b.ds}
	}
	ax, ay, az := p[1][0]-p[0][0], p[1][1]-p[0][1], p[1][2]-p[0][2]
	bx, by, bz := p[2][0]-p[0][0], p[2][1]-p[0][1], p[2][2]-p[0][2]
	nx, ny, nz := ay*bz-az*by, az*bx-ax*bz, ax*by-ay*bx
	size := math.Sqrt(nx*nx + ny*ny + nz*nz)
	if !(size > 0) {
		return false
	}
	for _, v := range p {
		var ou, ov float64
		if w.IsCircular() {
			ru, rv := v[0]-w.CU, v[1]-w.CV
			l := math.Hypot(ru, rv)
			if w.Th1 < w.Th0 {
				l = -l
			}
			ou, ov = ru/l, rv/l
		} else {
			tu, tv := w.EndU-w.StartU, w.EndV-w.StartV
			l := math.Hypot(tu, tv)
			ou, ov = tv/l, -tu/l
		}
		tip := b.dc / b.ds
		if !(nx*ou+ny*ov+nz*tip > 1e-9*size*math.Hypot(1, tip)) {
			return false
		}
	}
	return true
}

// circle cuts a circular wall's band along its generators: generator k runs from
// side sample k to a vertex of the lower chain, and each pair of neighbours
// bounds one strip.
func (b stripBuilder) circle(i int, g wallGens, start, end *seam, side func(int, int) stripRef) ([][3]stripRef, bool) {
	w, count := b.lm.Walks[i], b.lm.Count[i]
	var chain []stripRef
	at := make([]int, count+1)
	seamAt := map[float64]int{}
	if start != nil {
		chain = append(chain, side(i, 0))
		for k, t := range start.t {
			seamAt[t] = len(chain)
			chain = append(chain, stripRef{ringSeam, start.refs[k]})
		}
	}
	foot := len(chain)
	for j := range g.capCount {
		chain = append(chain, stripRef{ringCap, g.capFirst.i + j})
	}
	for k, j := range g.caps {
		at[k] = foot + j - g.capFirst.i
	}
	last := len(chain)
	chain = append(chain, g.capLast)
	endAt := map[float64]int{}
	if end != nil {
		for k, t := range slices.Backward(end.t) {
			endAt[t] = len(chain)
			chain = append(chain, stripRef{ringSeam, end.refs[k]})
		}
		chain = append(chain, side(i, count))
	}
	at[0], at[count] = 0, len(chain)-1
	step := math.Abs(w.Th1-w.Th0) / float64(count)
	for k := 1; k < count; k++ {
		switch {
		case at[k] != 0:
		case g.startT[k] != 0:
			at[k] = seamAt[g.startT[k]]
		case g.endT[k] != 0:
			at[k] = endAt[g.endT[k]]
		case float64(k)*step < math.Abs(w.Th1-w.Th0)/2:
			at[k] = foot // the generator ends at the corner foot, to rounding
		default:
			at[k] = last
		}
		if at[k] < at[k-1] {
			return nil, false
		}
	}
	var out [][3]stripRef
	for k := range count {
		s0, s1 := side(i, k), side(i, k+1)
		lower := chain[at[k] : at[k+1]+1]
		fan := func(apexAtStart bool) ([][3]stripRef, bool) {
			first := [3]stripRef{s0, s1, lower[len(lower)-1]}
			apex := s0
			if !apexAtStart {
				first[2], apex = lower[0], s1
			}
			tris := [][3]stripRef{first}
			for m := range len(lower) - 1 {
				tris = append(tris, [3]stripRef{apex, lower[m+1], lower[m]})
			}
			// The first strip past a seam starts at its own side sample, and
			// the last ends at one: those triangles are empty.
			tris = slices.DeleteFunc(tris, func(t [3]stripRef) bool {
				return t[0] == t[1] || t[1] == t[2] || t[0] == t[2]
			})
			for _, t := range tris {
				if !b.faces(w, t) {
					return nil, false
				}
			}
			return tris, true
		}
		tris, ok := fan(true)
		if !ok {
			tris, ok = fan(false)
		}
		if !ok {
			return nil, false
		}
		out = append(out, tris...)
	}
	return out, true
}

// line triangulates a straight wall's band, a planar region between its side
// segment, its cap segment and the seam chain at each flagged end, by advancing
// whichever chain stands lower.
func (b stripBuilder) line(i int, g wallGens, start, end *seam, side func(int, int) stripRef) ([][3]stripRef, bool) {
	chain := func(s *seam, from, to stripRef) []stripRef {
		out := []stripRef{from}
		if s != nil {
			for _, r := range s.refs {
				out = append(out, stripRef{ringSeam, r})
			}
		}
		return append(out, to)
	}
	left := chain(start, side(i, 0), g.capFirst)
	right := chain(end, side(i, 1), g.capLast)
	var out [][3]stripRef
	l, r := 0, 0
	for l+1 < len(left) || r+1 < len(right) {
		advanceLeft := r+1 == len(right)
		if l+1 < len(left) && r+1 < len(right) {
			_, sl := b.point(left[l+1])
			_, sr := b.point(right[r+1])
			advanceLeft = sl <= sr
		}
		var tri [3]stripRef
		if advanceLeft {
			tri = [3]stripRef{left[l], right[r], left[l+1]}
			l++
		} else {
			tri = [3]stripRef{left[l], right[r], right[r+1]}
			r++
		}
		if !b.faces(b.lm.Walks[i], tri) {
			return nil, false
		}
		out = append(out, tri)
	}
	return out, true
}

// sagitta bounds how far any point of tris, whose corners all lie on walk w's
// cone within their own bounds, stands from that cone: a point of a triangle at
// axial fraction s lies on a chord fan of the radius-r(s) circle over the
// azimuths its corners span.
func (b stripBuilder) sagitta(w survey2d.SideWalk, capRadius float64, tris [][3]stripRef,
	capBounds []proofbound.WalkEndBound, seamBound []float64) float64 {
	low, high := math.Min(w.Radius, capRadius), math.Max(w.Radius, capRadius)
	worst := 0.0
	for _, tri := range tris {
		var th [3]float64
		allow := 0.0
		for k, r := range tri {
			p, _ := b.point(r)
			th[k] = math.Atan2(p.V-w.CV, p.U-w.CU)
			switch r.ring {
			case ringSide:
				allow = math.Max(allow, proofbound.WalkEndBoundAllow(b.lm.SideBound[r.i]))
			case ringCap:
				allow = math.Max(allow, proofbound.WalkEndBoundAllow(capBounds[r.i]))
			default:
				allow = math.Max(allow, seamBound[r.i])
			}
		}
		a, c := math.Remainder(th[1]-th[0], 2*math.Pi), math.Remainder(th[2]-th[0], 2*math.Pi)
		span := math.Max(0, math.Max(a, c)) - math.Min(0, math.Min(a, c))
		// The corner's own gap turns its azimuth by at most (π/2)·gap/radius,
		// and atan2 is off by far less than 2⁻⁴⁰.
		span = proofbound.AbsSumUpper(span, proofbound.DivUpper(proofbound.ProductUpper(4, allow), low), 0x1p-40)
		worst = math.Max(worst, tessellation.ChordSagitta(high, span, 1))
	}
	return worst
}

// SeamVertex is one seam point at one cap's level.
type SeamVertex struct {
	P sectionrecord.Point2
	Z float64
	// Bound covers the point's plane-local gap from the denoted seam and the
	// level's own error.
	Bound float64
}

// SeamVertices lists lm's seam points at the start cap's (matSign 1) or the end
// cap's (matSign -1) level, capZ and the setback ds off it.
func (lm *LoopMesh) SeamVertices(cbp Payload, capZ, matSign float64) []SeamVertex {
	setback := cbp.SetbackAt(matSign)
	out := make([]SeamVertex, len(lm.SeamPts))
	for k, p := range lm.SeamPts {
		s := lm.SeamS[k]
		z := capZ + matSign*setback.Ds*(1-s)
		// The denoted level of the point at offset s·dc is capZ + ds·(1-s), ds
		// within DsDelta of the held setback.
		level := math.Inf(1)
		rc, rd, rs := proofarith.FloatRat(capZ), proofarith.FloatRat(matSign*setback.Ds), proofarith.FloatRat(s)
		if rc != nil && rd != nil && rs != nil {
			exact := new(big.Rat).Mul(rd, new(big.Rat).Sub(big.NewRat(1, 1), rs))
			exact.Add(exact, rc)
			level = proofbound.IntervalFloatError(proofbound.PointInterval(exact), z)
		}
		out[k] = SeamVertex{P: p, Z: z, Bound: proofbound.AbsSumUpper(lm.SeamBound[k], level, setback.DsDelta,
			// s is the rounded quotient t/dc.
			proofbound.ProductUpper(math.Abs(setback.Ds), 0x1p-52))}
	}
	return out
}
