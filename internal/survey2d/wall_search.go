package survey2d

import (
	"cmp"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// thinSearch looks for the thinnest wall alone. Two things that one disk touches
// are at most its diameter apart, so a pair of items farther apart than a wall
// already proven bounds no thinner one, and neither does any third item with it.
// Generate tries every three items instead.
type thinSearch struct {
	k      *WallKernel
	budget *proofbound.WorkBudget
	items  []tripleItem
	boxes  [][4]float64 // least x and y, greatest x and y
	spans  ExtremeAggregate
	hi     float64 // no wall wider than this is looked for
	fit    fitSearch
}

// FitQuestion asks whether some empty disk is wider than Radius. The answer is
// wanted only while no wall is proven thinner than From. A prism's two caps span a
// wall only where a disk of half its height fits. The zero value asks nothing.
type FitQuestion struct {
	Radius, From float64
}

type fitSearch struct {
	FitQuestion
	found, doubt bool
	all          bool // every disk was looked at
}

// open reports that the question is asked and has no yes yet.
func (f *fitSearch) open() bool { return f.Radius > 0 && !f.found }

// Thinnest is RunBudget for a caller that reads the thinnest spanning disk and
// not the widest empty one: it leaves Inradius at zero and answers ask instead.
// fits is SurvStraddle where ask has no proven answer, also where a thinner wall
// than ask.From made it idle.
func (k *WallKernel) Thinnest(budget *proofbound.WorkBudget, ask FitQuestion) (out WallSurveyOut, fits proofbound.SurvAdmission, err error) {
	crowd, err := k.crowded(budget)
	if err != nil {
		return WallSurveyOut{}, proofbound.SurvStraddle, err
	}
	k.SubTolFar = k.SubTolFar || crowd
	s := &thinSearch{k: k, budget: budget, spans: MinAggregate(), hi: k.FitMax + k.Tol, fit: fitSearch{FitQuestion: ask}}
	switch err := s.run(); {
	case errors.Is(err, ErrWallSurveyUndecided):
		return WallSurveyOut{}, proofbound.SurvStraddle, nil
	case err != nil:
		return WallSurveyOut{}, proofbound.SurvStraddle, err
	}
	out = WallSurveyOut{Ok: true, Span: math.Inf(1), SubTolFar: k.SubTolFar}
	if !s.spans.Empty() || s.spans.Unbounded {
		span, bound, ok := s.spans.Resolve()
		if !ok {
			return WallSurveyOut{}, proofbound.SurvStraddle, nil
		}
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
		if e.Kind == SurveyArc && e.MatInside {
			if err := s.take(DiskCand{X: e.Qx, Y: e.Qy, R: e.Rr, RBound: e.RrBound}); err != nil {
				return err
			}
		}
	}
	if k.HasWedge() {
		if err := k.WedgeCands(s.budget, s.take); err != nil {
			return err
		}
	}
	eqs, err := k.TripleEquations(s.budget)
	if err != nil {
		return err
	}
	s.items = k.tripleItems(len(eqs))
	s.boxes = k.itemBoxes(len(eqs))
	gaps, err := s.pairs()
	if err != nil {
		return err
	}
	if err := s.triples(eqs, gaps, false); err != nil {
		return err
	}
	if !s.fit.open() || s.fit.From > s.hi {
		return nil
	}
	s.fit.all = true
	return s.triples(eqs, gaps, true) // any three items may make a disk that wide
}

// reach is how far apart two items of a disk still wanted can lie.
func (s *thinSearch) reach() float64 { return s.hi + 2*crowdReach*s.k.Tol }

// pairs takes every pair of items from the nearest on and returns their distances.
func (s *thinSearch) pairs() ([]float64, error) {
	n := len(s.items)
	type pair struct {
		i, j int
		gap  float64
	}
	gaps, all := make([]float64, n*n), make([]pair, 0, n*(n-1)/2)
	for i := range n {
		for j := i + 1; j < n; j++ {
			if err := WallBudgetStep(s.budget); err != nil {
				return nil, err
			}
			g := s.gap(i, j)
			gaps[i*n+j], gaps[j*n+i] = g, g
			all = append(all, pair{i, j, g})
		}
	}
	slices.SortStableFunc(all, func(a, b pair) int { return cmp.Compare(a.gap, b.gap) })
	var visitErr error
	add := func(x, y, r, rBound float64) {
		if visitErr == nil {
			visitErr = s.take(DiskCand{X: x, Y: y, R: r, RBound: rBound})
		}
	}
	ne, nv := len(s.k.Elems), len(s.k.Verts)
	for _, p := range all {
		if p.gap > s.reach() && !s.fit.open() {
			break
		}
		if err := WallBudgetStep(s.budget); err != nil {
			return nil, err
		}
		switch {
		case p.j >= ne+nv: // the wedge, taken by WedgeCands
		case p.j < ne:
			s.k.PairCands(s.k.Elems[p.i], s.k.Elems[p.j], add)
		case p.i < ne:
			s.k.VertexElemCands(s.k.Verts[p.j-ne], s.k.Elems[p.i], add)
		default:
			s.k.VertexVertexCands(s.k.Verts[p.i-ne], s.k.Verts[p.j-ne], add)
		}
		if visitErr != nil {
			return nil, visitErr
		}
	}
	return gaps, nil
}

// triples takes the disks of three items that lie within reach of each other, or
// with every the disks of any three until one fits.
func (s *thinSearch) triples(eqs []CircEq, gaps []float64, every bool) error {
	n := len(eqs)
	var visitErr error
	var trio [3]tripleItem
	add := func(x, y, r, rBound float64) {
		if visitErr != nil || r <= 4*s.k.Tol && s.k.noTriple(trio, r, rBound) {
			return
		}
		visitErr = s.take(DiskCand{X: x, Y: y, R: r, RBound: rBound})
	}
	for i := range n {
		for j := i + 1; j < n; j++ {
			if err := WallBudgetStep(s.budget); err != nil {
				return err
			}
			if !every && gaps[i*n+j] > s.reach() {
				continue
			}
			for l := j + 1; l < n; l++ {
				if !every && max(gaps[i*n+l], gaps[j*n+l]) > s.reach() {
					continue
				}
				if err := WallBudgetStep(s.budget); err != nil {
					return err
				}
				trio = [3]tripleItem{s.items[i], s.items[j], s.items[l]}
				SolveTriple([3]CircEq{eqs[i], eqs[j], eqs[l]}, s.k.Scale, add)
				if visitErr != nil {
					return visitErr
				}
				if every && !s.fit.open() {
					return nil
				}
			}
		}
	}
	return nil
}

// take validates a disk that can be the thinnest wall or answer the question.
func (s *thinSearch) take(c DiskCand) error {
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
		if thin {
			return ErrWallSurveyUndecided
		}
		s.fit.doubt = true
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
	if hi := diam.Value + diam.Bound; hi < s.hi {
		s.hi = math.Nextafter(hi, math.Inf(1))
	}
	return nil
}

// gap is a lower bound of the distance between two items. The caps of a partial
// turn are near everything.
func (s *thinSearch) gap(i, j int) float64 {
	if s.items[i].plain && s.items[j].plain {
		return pieceDistance(s.items[i], s.items[j])
	}
	a, b := s.boxes[i], s.boxes[j]
	return math.Hypot(max(a[0]-b[2], b[0]-a[2], 0), max(a[1]-b[3], b[1]-a[3], 0))
}

// itemBoxes is the box of every arc, with the rounding of its computed points,
// and of every straight item. The wedge has the whole plane.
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
