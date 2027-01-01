package stackedunion

import (
	"cmp"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file reads a section strictly inside a disc (Enclosed), and a section inscribed in a disc: a hole-free region of lines and of ranges of the disc's own circle,
// such as a round shaft with grooves against the plain shaft (agent-docs/prism-boolean-design.md Part G §3 "Grooved
// section on its disc"). Its union with the disc is the disc, and the disc's exposed material is read off the two
// records, so no arrangement ever rebuilds a trimmed circular segment.

// inscribed is a proven pair of a disc and a section inside it.
type inscribed struct {
	// disc is the disc's circle stated as the section's own ranges and the gaps between them, so that a wall the two
	// share is one segment on both sides.
	disc loopRecord
	// exposed is the disc's material outside the section: one region per gap, bounded by the gap's arc and the
	// section's lines walked back.
	exposed []profileRecord
}

// trimmedRegions reports whether any of the regions holds a trimmed circular segment.
func trimmedRegions(budget *proofbound.WorkBudget, regions ...profileRecord) (bool, error) {
	for _, region := range regions {
		trimmed, err := prismcells.ProfileHasTrimmedCircularSource(budget, region.Outer, region.Holes)
		if err != nil || trimmed {
			return trimmed, err
		}
	}
	return false, nil
}

// wholeDisc is the circle of a hole-free region that is one whole counter-clockwise circle.
func wholeDisc(region profileRecord) (sectionrecord.CircleSeg, bool) {
	if len(region.Holes) != 0 || len(region.Outer.Segments) != 1 {
		return sectionrecord.CircleSeg{}, false
	}
	c, ok := region.Outer.Segments[0].(sectionrecord.CircleSeg)
	return c, ok && c.CCW && c.TStart == 0 && c.TEnd == 1
}

// trimmedOperands reports whether lower or upper holds a trimmed circular segment in a union that admitted an
// operand region holding one. A union of whole-circle operands reaches its scenes as it does without this file: the
// trimmed arcs of its merged slabs are the scene's own.
func (st *stackedUnionState) trimmedOperands(lower, upper profileRecord) (bool, error) {
	var regions []profileRecord
	for _, op := range []Operand{st.va, st.vb} {
		for _, slab := range op.Slabs {
			regions = append(regions, slab.Regions...)
		}
	}
	if admitted, err := trimmedRegions(st.budget, regions...); err != nil || !admitted {
		return false, err
	}
	return trimmedRegions(st.budget, lower, upper)
}

// arcRun is one range of the circle in the section's walk and the lines that follow it.
type arcRun struct {
	arc   sectionrecord.CircleSeg
	lines []sectionrecord.LineSeg
}

// readInscribed proves section inside disc from the records alone. Every segment of section is a line or a
// counter-clockwise range of disc's circle, with the same centre and radius floats. The ranges run once round the
// circle, lines filling exactly the gaps between them, and every point where two lines meet lies strictly inside the
// circle. A line between points of a closed disc stays inside it, so the region sketch certified lies in the disc. ok
// is false for every other pair. Each segment charges budget one step.
func readInscribed(budget *proofbound.WorkBudget, disc, section profileRecord) (inscribed, bool, error) {
	circle, ok := wholeDisc(disc)
	n := len(section.Outer.Segments)
	if !ok || len(section.Holes) != 0 || n == 0 {
		return inscribed{}, false, nil
	}
	first := slices.IndexFunc(section.Outer.Segments, func(s sectionrecord.CurveSegment) bool {
		_, arc := s.(sectionrecord.CircleSeg)
		return arc
	})
	if first < 0 {
		return inscribed{}, false, nil
	}
	var runs []arcRun
	for i := range n {
		if err := budget.Step(); err != nil {
			return inscribed{}, false, err
		}
		switch s := section.Outer.Segments[(first+i)%n].(type) {
		case sectionrecord.CircleSeg:
			if !s.CCW || s.Center != circle.Center || s.Radius.Base() != circle.Radius.Base() || !(s.TStart < s.TEnd) {
				return inscribed{}, false, nil
			}
			runs = append(runs, arcRun{arc: s})
		case sectionrecord.LineSeg:
			runs[len(runs)-1].lines = append(runs[len(runs)-1].lines, s)
		default:
			return inscribed{}, false, nil
		}
	}
	if !linesInside(circle, runs) {
		return inscribed{}, false, nil
	}

	out := inscribed{}
	turn, one := new(big.Rat), big.NewRat(1, 1)
	lines := 0
	for i, run := range runs {
		next := runs[(i+1)%len(runs)].arc
		from, to := proof.FloatRat(run.arc.TStart), proof.FloatRat(run.arc.TEnd)
		start := proof.FloatRat(next.TStart)
		if from == nil || to == nil || start == nil {
			return inscribed{}, false, nil
		}
		// gap is how far round the circle the next range starts after this one ends, in [0, 1).
		gap := new(big.Rat).Sub(start, to)
		for gap.Sign() < 0 {
			gap.Add(gap, one)
		}
		for gap.Cmp(one) >= 0 {
			gap.Sub(gap, one)
		}
		turn.Add(turn, new(big.Rat).Sub(to, from))
		turn.Add(turn, gap)
		if (gap.Sign() == 0) != (len(run.lines) == 0) {
			return inscribed{}, false, nil
		}
		out.disc.Segments = append(out.disc.Segments, run.arc)
		if gap.Sign() == 0 {
			continue
		}
		lines += len(run.lines)
		between, ok := gapArc(circle, run.arc.TEnd, next.TStart)
		if !ok {
			return inscribed{}, false, nil
		}
		for _, arc := range between {
			out.disc.Segments = append(out.disc.Segments, arc)
		}
		face := loopRecord{}
		for _, arc := range between {
			face.Segments = append(face.Segments, arc)
		}
		for _, line := range slices.Backward(run.lines) {
			line.TStart, line.TEnd = line.TEnd, line.TStart
			face.Segments = append(face.Segments, line)
		}
		out.exposed = append(out.exposed, momentinput.Profile{Outer: face})
	}
	if turn.Cmp(one) != 0 || lines == 0 {
		return inscribed{}, false, nil
	}
	return out, true, nil
}

// gapArc is the circle from parameter from on to parameter to, split at the seam where it crosses it.
func gapArc(circle sectionrecord.CircleSeg, from, to float64) ([]sectionrecord.CircleSeg, bool) {
	if from < 0 || from > 1 || to < 0 || to > 1 {
		return nil, false
	}
	piece := func(a, b float64) sectionrecord.CircleSeg {
		c := circle
		c.TStart, c.TEnd = a, b
		return c
	}
	if from < to {
		return []sectionrecord.CircleSeg{piece(from, to)}, true
	}
	var out []sectionrecord.CircleSeg
	if from < 1 {
		out = append(out, piece(from, 1))
	}
	if to > 0 {
		out = append(out, piece(0, to))
	}
	return out, len(out) != 0
}

// linesInside reports whether every point where one line of a run meets the next lies strictly inside circle, in exact
// fractions.
func linesInside(circle sectionrecord.CircleSeg, runs []arcRun) bool {
	cu, cv, r := proof.FloatRat(circle.Center.U), proof.FloatRat(circle.Center.V), proof.FloatRat(circle.Radius.Base())
	if cu == nil || cv == nil || r == nil {
		return false
	}
	square := new(big.Rat).Mul(r, r)
	inside := func(line sectionrecord.LineSeg, t float64) bool {
		u, v, ok := linePoint(line, t)
		if !ok {
			return false
		}
		u.Sub(u, cu)
		v.Sub(v, cv)
		return u.Add(u.Mul(u, u), v.Mul(v, v)).Cmp(square) < 0
	}
	for _, run := range runs {
		for i := 1; i < len(run.lines); i++ {
			if !inside(run.lines[i-1], run.lines[i-1].TEnd) || !inside(run.lines[i], run.lines[i].TStart) {
				return false
			}
		}
	}
	return true
}

// Enclosed reports whether section lies strictly inside disc by more than margin, which the caller states as the sum of
// the two regions' section displacements, both recorded in one frame. disc is one whole counter-clockwise circle without
// holes; section is a hole-free region of lines and circle ranges, such as a shaft with a flat beside a wider collar. A
// circle range is held by its whole circle, and a line by its two ends, since the disc is convex. The disc is then the
// union of the two, its wall is clear of the section's, and no arrangement has to read either record. Exact fractions;
// each segment charges budget one step. false proves nothing.
func Enclosed(budget *proofbound.WorkBudget, disc, section profileRecord, margin float64) (bool, error) {
	circle, ok := wholeDisc(disc)
	if !ok || len(section.Holes) != 0 || len(section.Outer.Segments) == 0 {
		return false, nil
	}
	cu, cv := proof.FloatRat(circle.Center.U), proof.FloatRat(circle.Center.V)
	reach, slack := proof.FloatRat(circle.Radius.Base()), proof.FloatRat(margin)
	if cu == nil || cv == nil || reach == nil || slack == nil {
		return false, nil
	}
	reach.Sub(reach, slack)
	// within reports whether (u, v) lies strictly closer to the disc's centre than limit.
	within := func(u, v, limit *big.Rat) bool {
		if u == nil || v == nil || limit.Sign() <= 0 {
			return false
		}
		du, dv := new(big.Rat).Sub(u, cu), new(big.Rat).Sub(v, cv)
		du.Add(du.Mul(du, du), dv.Mul(dv, dv))
		return du.Cmp(new(big.Rat).Mul(limit, limit)) < 0
	}
	for _, segment := range section.Outer.Segments {
		if err := budget.Step(); err != nil {
			return false, err
		}
		switch s := segment.(type) {
		case sectionrecord.CircleSeg:
			radius := proof.FloatRat(s.Radius.Base())
			if radius == nil ||
				!within(proof.FloatRat(s.Center.U), proof.FloatRat(s.Center.V), new(big.Rat).Sub(reach, radius)) {
				return false, nil
			}
		case sectionrecord.LineSeg:
			for _, t := range []float64{s.TStart, s.TEnd} {
				u, v, ok := linePoint(s, t)
				if !ok || !within(u, v, reach) {
					return false, nil
				}
			}
		default:
			return false, nil
		}
	}
	return true, nil
}

// linePoint is the exact point of line at parameter t.
func linePoint(line sectionrecord.LineSeg, t float64) (*big.Rat, *big.Rat, bool) {
	at := proof.FloatRat(t)
	su, sv := proof.FloatRat(line.Start.U), proof.FloatRat(line.Start.V)
	eu, ev := proof.FloatRat(line.End.U), proof.FloatRat(line.End.V)
	if at == nil || su == nil || sv == nil || eu == nil || ev == nil {
		return nil, nil, false
	}
	u := new(big.Rat).Add(su, new(big.Rat).Mul(at, new(big.Rat).Sub(eu, su)))
	v := new(big.Rat).Add(sv, new(big.Rat).Mul(at, new(big.Rat).Sub(ev, sv)))
	return u, v, true
}

// enclosing picks the disc of two regions of one frame where it encloses the other (Enclosed). first says x is the disc.
func (st *stackedUnionState) enclosing(x, y profileRecord) (first, ok bool, err error) {
	if !st.enclose || !st.reexpress.Identity {
		return false, false, nil
	}
	margin := proofbound.AbsSumUpper(st.va.Proxy.SectionDelta, st.vb.Proxy.SectionDelta)
	if ok, err := Enclosed(st.budget, x, y, margin); err != nil || ok {
		return true, ok, err
	}
	ok, err = Enclosed(st.budget, y, x, margin)
	return false, ok, err
}

// Inscribed reports whether section lies inside disc as readInscribed proves it.
func Inscribed(budget *proofbound.WorkBudget, disc, section profileRecord) (bool, error) {
	_, ok, err := readInscribed(budget, disc, section)
	return ok, err
}

// drawInscribed states each slab's regions as the faces draw them, and the exposed regions of every level where a disc
// meets a section inscribed in it. A disc beside such a section is drawn with its circle split as the section splits
// it. A disc beside two sections that split it differently is a miss. b.slabs keeps the recorded regions.
func (b *ubBuild) drawInscribed() ([][]profileRecord, error) {
	drawn := slices.Clone(b.slabs)
	if b.cut || b.many != nil || !b.st.exactPair() {
		return drawn, nil
	}
	split := make([]bool, len(drawn))
	for k := 1; k < len(b.slabs); k++ {
		if len(b.slabs[k-1]) != 1 || len(b.slabs[k]) != 1 {
			continue
		}
		for _, side := range []struct {
			disc, section int
			floor         bool
		}{{k - 1, k, true}, {k, k - 1, false}} {
			in, ok, err := readInscribed(b.st.budget, b.slabs[side.disc][0], b.slabs[side.section][0])
			if err != nil {
				return nil, err
			}
			if !ok {
				continue
			}
			if split[side.disc] {
				same, err := momentinput.ExactLoopEqual(b.st.budget, drawn[side.disc][0].Outer, in.disc)
				if err != nil {
					return nil, err
				}
				if !same {
					return nil, errUBMiss
				}
			}
			split[side.disc] = true
			drawn[side.disc] = []profileRecord{{Outer: in.disc}}
			if b.steps == nil {
				b.steps = map[int]ubStep{}
			}
			b.steps[k] = ubStep{floor: side.floor, exposed: in.exposed}
		}
	}
	return drawn, b.carrySplit(drawn, split)
}

// carrySplit draws a disc slab beside a split one of the same record with the same split, as where both operands hold
// some height. Two slabs of one record bound no face between them.
func (b *ubBuild) carrySplit(drawn []([]profileRecord), split []bool) error {
	for k := 1; k < len(drawn); k++ {
		if _, stepped := b.steps[k]; stepped || (!split[k-1] && !split[k]) || len(drawn[k-1]) != 1 || len(drawn[k]) != 1 {
			continue
		}
		lower, upper := b.slabs[k-1][0], b.slabs[k][0]
		if len(lower.Holes) != 0 || len(upper.Holes) != 0 {
			continue
		}
		same, err := momentinput.ExactLoopEqual(b.st.budget, lower.Outer, upper.Outer)
		if err != nil {
			return err
		}
		if !same {
			continue
		}
		if split[k-1] && split[k] {
			// Both were split by the sections beyond them: two different splits have no common drawing.
			equal, err := momentinput.ExactLoopEqual(b.st.budget, drawn[k-1][0].Outer, drawn[k][0].Outer)
			if err != nil || !equal {
				return cmp.Or(err, errUBMiss)
			}
		}
		from, to := k-1, k
		if split[k] {
			from, to = k, k-1
		}
		drawn[to], split[to] = drawn[from], true
		b.steps[k] = ubStep{}
	}
	return nil
}

// stepFaces adds the exposed faces of a level drawInscribed read.
func (b *ubBuild) stepFaces(step ubStep, k int) error {
	for _, region := range step.exposed {
		outer, holes, err := b.regionLoops(region)
		if err != nil {
			return err
		}
		if err := b.geom.AddFaceRegion(outer, holes, k, step.floor); err != nil {
			return err
		}
	}
	return nil
}

// ubStep is one level's exposed regions, and whether they face up (material below them).
type ubStep struct {
	floor   bool
	exposed []profileRecord
}

// verbatimSlabs reports whether no slab merge cut a record and no displacement entered the build, so every slab
// region is an operand's own record.
func (b *ubBuild) verbatimSlabs() bool {
	return b.cutDelta == 0 && b.crossing == 0 && b.st.va.Proxy.SectionDelta == 0 && b.st.vb.Proxy.SectionDelta == 0
}
