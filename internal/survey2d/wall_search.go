package survey2d

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// thinSearch looks for the thinnest wall alone, among items that lie near each
// other. Generate tries every three items instead.
//
// Let T be the thinnest wall. hi is the width of the narrowest witness, so T <= hi.
// The disk that has T is critical, and the pieces it touches make it, as a pair or
// as three, any two of them at most T apart. So the search always tries it, and the
// least lower end of the disks it admits is at most T. The reading runs from there
// to hi. Where there is no witness that near, the full survey answers.
//
// The distances need only their rounding as slack: coordinates are at most Scale,
// so it is far below one Tol, and an arc's box is widened by its own bounds. The
// slack is 2*crowdReach*Tol.
type thinSearch struct {
	k      *WallKernel
	budget *proofbound.WorkBudget
	items  []tripleItem
	boxes  [][4]float64        // least x and y, greatest x and y
	ends   map[[2]float64]bool // the ends of straight edges
	spans  ExtremeAggregate    // only its lower end is read
	hi     float64             // no wall wider than this is looked for
	seen   bool                // hi is a witness
	cut    bool                // the search stopped early, so the full survey answers
	open   float64             // least diameter of a disk that Validate could not decide
	fit    fitSearch
}

// FitQuestion asks whether some empty disk is wider than Radius. The answer is
// wanted only while no wall is proven thinner than From. A prism's two caps span a
// wall only where a disk of half its height fits. Radius may be negative: then any
// empty disk answers. The zero value asks nothing.
type FitQuestion struct {
	Asked        bool
	Radius, From float64
}

type fitSearch struct {
	FitQuestion
	found, doubt bool
	all          bool // every disk was looked at
}

// open reports that the question is asked and has no yes yet.
func (f *fitSearch) open() bool { return f.Asked && !f.found }

// Thinnest is RunBudget for a caller that reads the thinnest spanning disk and
// not the widest empty one: Inradius may stay zero, and ask is answered instead.
// fits is SurvStraddle where ask has no proven answer, also where a thinner wall
// than ask.From made it idle.
//
// Where the search brings no answer, RunBudget runs after it on the same budget. A
// budget with a step limit can therefore run out where RunBudget alone would fit;
// that is an error, never an answer. Verify's own budget has no limit.
func (k *WallKernel) Thinnest(budget *proofbound.WorkBudget, ask FitQuestion) (out WallSurveyOut, fits proofbound.SurvAdmission, err error) {
	// The caps of a partial turn and a single edge have no witness, and squares of
	// such large coordinates may overflow.
	if k.HasWedge() || len(k.Elems) < 2 || k.Scale > 1e100 {
		out, err := k.RunBudget(budget)
		return out, widest(out, ask), err
	}
	crowd, err := k.crowded(budget)
	if err != nil {
		return WallSurveyOut{}, proofbound.SurvStraddle, err
	}
	k.SubTolFar = k.SubTolFar || crowd
	inf := math.Inf(1)
	s := &thinSearch{k: k, budget: budget, spans: MinAggregate(), ends: map[[2]float64]bool{}, hi: k.FitMax + k.Tol, open: inf, fit: fitSearch{FitQuestion: ask}}
	if err := s.run(); err != nil {
		return WallSurveyOut{}, proofbound.SurvStraddle, err
	}
	span, bound, has, known := s.answer()
	if !known {
		out, err := k.RunBudget(budget)
		return out, widest(out, ask), err
	}
	out = WallSurveyOut{Ok: true, Span: inf, SubTolFar: k.SubTolFar}
	if has {
		out.HasSpan, out.Span, out.SpanBound = true, span, bound
	}
	switch {
	case s.fit.found:
		return out, proofbound.SurvAdmit, nil
	case s.fit.all && !s.fit.doubt:
		return out, proofbound.SurvReject, nil
	}
	return out, proofbound.SurvStraddle, nil
}

func (s *thinSearch) run() error {
	k := s.k
	for _, e := range k.Elems {
		if err := WallBudgetStep(s.budget); err != nil {
			return err
		}
		if e.Kind == SurveyLine {
			s.ends[[2]float64{e.Ax, e.Ay}], s.ends[[2]float64{e.Bx, e.By}] = true, true
		}
		if e.Kind == SurveyArc && e.MatInside {
			if err := s.takeAlone(DiskCand{X: e.Qx, Y: e.Qy, R: e.Rr, RBound: e.RrBound}); err != nil {
				return err
			}
		}
	}
	eqs, err := k.TripleEquations(s.budget)
	if err != nil {
		return err
	}
	s.items = k.tripleItems(len(eqs))
	s.boxes = k.itemBoxes(len(eqs))
	if err := s.pairs(); err != nil {
		return err
	}
	if s.cut = s.lost() || math.IsInf(s.hi, 1); s.cut {
		return nil
	}
	if err := s.nearTriples(eqs); err != nil {
		return err
	}
	if s.lost() || !s.fit.open() || s.fit.From > s.hi {
		return nil
	}
	s.fit.all = true
	return s.allTriples(eqs) // any three items may make a disk that wide
}

// reach is how far apart two items of a disk still wanted can lie.
func (s *thinSearch) reach() float64 { return s.hi + 2*crowdReach*s.k.Tol }

// pairs takes the pairs of items by distance, a band at a time from the nearest
// on, so that a thin wall is known before the far pairs come up. It keeps no list
// of pairs.
func (s *thinSearch) pairs() error {
	var visitErr error
	var i, j int
	add := func(x, y, r, rBound float64) {
		if visitErr == nil {
			visitErr = s.take(DiskCand{X: x, Y: y, R: r, RBound: rBound}, i, j)
		}
	}
	n := len(s.items)
	from, to := math.Inf(-1), s.k.Scale/64
	for from <= s.reach() || s.fit.open() {
		if to > 4*s.k.Scale {
			to = math.Inf(1)
		}
		for i = range n {
			for j = i + 1; j < n; j++ {
				if err := WallBudgetStep(s.budget); err != nil {
					return err
				}
				if s.boxGap(i, j) > to {
					continue
				}
				if g := s.gap(i, j); g <= from || g > to || g > s.reach() && !s.fit.open() {
					continue
				}
				s.pairCands(i, j, add)
				if visitErr != nil {
					return visitErr
				}
			}
		}
		if math.IsInf(to, 1) {
			return nil
		}
		from, to = to, 4*to
	}
	return nil
}

// pairCands makes the disks of the items i < j.
func (s *thinSearch) pairCands(i, j int, add func(x, y, r, rBound float64)) {
	ne := len(s.k.Elems)
	switch {
	case j < ne:
		s.k.PairCands(s.k.Elems[i], s.k.Elems[j], add)
	case i < ne:
		s.k.VertexElemCands(s.k.Verts[j-ne], s.k.Elems[i], add)
	default:
		s.k.VertexVertexCands(s.k.Verts[i-ne], s.k.Verts[j-ne], add)
	}
}

// nearTriples takes the disks of three items that lie within reach of each other.
func (s *thinSearch) nearTriples(eqs []CircEq) error {
	near := make([]int, 0, len(eqs))
	for i := range eqs {
		near = near[:0]
		for j := i + 1; j < len(eqs); j++ {
			if err := WallBudgetStep(s.budget); err != nil {
				return err
			}
			if s.within(i, j) {
				near = append(near, j)
			}
		}
		for a, j := range near {
			for _, l := range near[a+1:] {
				if err := WallBudgetStep(s.budget); err != nil {
					return err
				}
				if !s.within(j, l) {
					continue
				}
				if err := s.triple(eqs, i, j, l); err != nil || s.lost() {
					return err
				}
			}
		}
	}
	return nil
}

// allTriples takes the disks of any three items until one answers the question.
func (s *thinSearch) allTriples(eqs []CircEq) error {
	for i := range eqs {
		for j := i + 1; j < len(eqs); j++ {
			for l := j + 1; l < len(eqs); l++ {
				if err := WallBudgetStep(s.budget); err != nil {
					return err
				}
				if err := s.triple(eqs, i, j, l); err != nil || !s.fit.open() {
					return err
				}
			}
		}
	}
	return nil
}

func (s *thinSearch) triple(eqs []CircEq, i, j, l int) error {
	var err error
	SolveTriple([3]CircEq{eqs[i], eqs[j], eqs[l]}, s.k.Scale, func(x, y, r, rBound float64) {
		if err != nil || r <= 4*s.k.Tol && s.k.noTriple([3]tripleItem{s.items[i], s.items[j], s.items[l]}, r, rBound) {
			return
		}
		err = s.takeAlone(DiskCand{X: x, Y: y, R: r, RBound: rBound})
	})
	return err
}

// lost reports, once the pairs are done, that an admitted disk has no witness near
// it. No later disk brings one, so the full survey has to answer.
func (s *thinSearch) lost() bool { return !s.spans.Empty() && !s.close() }

// takeAlone is take for a disk that no pair of items makes, so without a witness.
func (s *thinSearch) takeAlone(c DiskCand) error { return s.take(c, -1, -1) }

// take validates a disk that can be the thinnest wall or answer the question. The
// items i and j, if any, made it.
func (s *thinSearch) take(c DiskCand, i, j int) error {
	r := proofbound.MeasuredScalar(c.R, c.RBound)
	diam := proofbound.BoundedMul(proofbound.ExactScalar(2), r)
	thin := proofbound.AdmitAbove(diam, s.hi) != proofbound.SurvAdmit
	asked := proofbound.SurvReject
	if s.fit.open() {
		asked = proofbound.AdmitAbove(r, s.fit.Radius)
	}
	if !thin && asked == proofbound.SurvReject {
		return nil
	}
	spanning, empty, ok, err := s.k.Validate(c, s.budget)
	if err != nil {
		return err
	}
	if !ok {
		// A thinner wall, proven later, still settles the disk that is left open.
		if thin {
			s.open = min(s.open, math.Nextafter(math.Max(diam.Value-diam.Bound, 0), 0))
		}
		s.fit.doubt = s.fit.doubt || asked != proofbound.SurvReject
		return nil
	}
	if !empty {
		return nil
	}
	switch asked {
	case proofbound.SurvAdmit:
		s.fit.found = true
	case proofbound.SurvStraddle:
		s.fit.doubt = true
	}
	if !spanning || !thin {
		return nil
	}
	s.spans.Take(diam.Value, diam.Bound)
	if i < 0 || s.seen && diam.Value >= s.hi {
		return nil
	}
	width, err := s.witness(i, j, c.X, c.Y)
	if err == nil && width < s.hi {
		s.hi, s.seen = width, true
	}
	return err
}

// within reports that two items are not proven farther apart than reach.
func (s *thinSearch) within(i, j int) bool {
	return s.boxGap(i, j) <= s.reach() && s.gap(i, j) <= s.reach()
}

// gap is a lower bound of the distance between two items, up to its rounding. It
// is never below boxGap, so that a pair falls into one band.
func (s *thinSearch) gap(i, j int) float64 {
	g := s.boxGap(i, j)
	if s.items[i].plain && s.items[j].plain {
		g = math.Max(g, pieceDistance(s.items[i], s.items[j]))
	}
	return g
}

// boxGap is the distance of the items' boxes.
func (s *thinSearch) boxGap(i, j int) float64 {
	a, b := s.boxes[i], s.boxes[j]
	return math.Hypot(max(a[0]-b[2], b[0]-a[2], 0), max(a[1]-b[3], b[1]-a[3], 0))
}

// itemBoxes is the box of every arc, with the rounding of its computed points,
// and of every straight item.
func (k *WallKernel) itemBoxes(n int) [][4]float64 {
	inf := math.Inf(1)
	boxes := make([][4]float64, n)
	for i := range boxes {
		boxes[i] = [4]float64{-inf, -inf, inf, inf}
	}
	around := func(slack float64, pts ...[2]float64) [4]float64 {
		b := [4]float64{inf, inf, -inf, -inf}
		for _, p := range pts {
			b = [4]float64{min(b[0], p[0]-slack), min(b[1], p[1]-slack), max(b[2], p[0]+slack), max(b[3], p[1]+slack)}
		}
		return b
	}
	for i, e := range k.Elems {
		ends := e.ends()
		if e.Kind == SurveyLine {
			boxes[i] = around(0, ends[:]...)
			continue
		}
		pts := ends[:]
		for q := range 4 {
			th := float64(q) * math.Pi / 2
			if e.ArcContains(th) {
				pts = append(pts, [2]float64{e.Qx + e.Rr*math.Cos(th), e.Qy + e.Rr*math.Sin(th)})
			}
		}
		boxes[i] = around(k.Tol+e.RrBound, pts...)
	}
	for i, v := range k.Verts {
		boxes[len(k.Elems)+i] = around(0, v)
	}
	return boxes
}
