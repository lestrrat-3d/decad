package survey2d

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// thinSearch looks for the thinnest wall alone, among items that lie near each
// other. Generate tries every three items instead.
//
// Validate admits a disk whose contacts miss it by up to 8*Tol. So a disk that the
// lines or circles through far pieces make can lie in a passage and be a little
// narrower than it. wall therefore reads an admitted disk up to the farther of its
// two contacts. Contacts at that distance, on opposite sides, leave room for a wall
// no wider than this upper end.
//
// Let T be the thinnest wall and hi the least upper end, so T <= hi. The disk that
// has T is critical, and the pieces it touches make it, as a pair or as three. Any
// two of them are at most T apart, so the search tries them, whatever it skips. The
// reading then holds T: its lower end is at most that of T's own disk, and no upper
// end lies below T.
//
// The distances need only their rounding as slack: coordinates are at most Scale,
// so it is far below one Tol, and an arc's box is widened by its own bounds. The
// slack is 2*crowdReach*Tol.
type thinSearch struct {
	k      *WallKernel
	budget *proofbound.WorkBudget
	items  []tripleItem
	boxes  [][4]float64 // least x and y, greatest x and y
	spans  ExtremeAggregate
	hi     float64 // no wall wider than this is looked for
	open   float64 // least diameter of a disk that Validate could not decide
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
// not the widest empty one: it leaves Inradius at zero and answers ask instead.
// fits is SurvStraddle where ask has no proven answer, also where a thinner wall
// than ask.From made it idle.
func (k *WallKernel) Thinnest(budget *proofbound.WorkBudget, ask FitQuestion) (out WallSurveyOut, fits proofbound.SurvAdmission, err error) {
	crowd, err := k.crowded(budget)
	if err != nil {
		return WallSurveyOut{}, proofbound.SurvStraddle, err
	}
	k.SubTolFar = k.SubTolFar || crowd
	inf := math.Inf(1)
	s := &thinSearch{k: k, budget: budget, spans: MinAggregate(), hi: k.FitMax + k.Tol, open: inf, fit: fitSearch{FitQuestion: ask}}
	if err := s.run(); err != nil {
		return WallSurveyOut{}, proofbound.SurvStraddle, err
	}
	if s.open <= s.hi && !math.IsInf(s.open, 1) {
		return WallSurveyOut{}, proofbound.SurvStraddle, nil
	}
	out = WallSurveyOut{Ok: true, Span: inf, SubTolFar: k.SubTolFar}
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
	if err := s.pairs(); err != nil {
		return err
	}
	if err := s.nearTriples(eqs); err != nil {
		return err
	}
	if !s.fit.open() || s.fit.From > s.hi {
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
	add := func(x, y, r, rBound float64) {
		if visitErr == nil {
			visitErr = s.take(DiskCand{X: x, Y: y, R: r, RBound: rBound})
		}
	}
	n := len(s.k.Elems) + len(s.k.Verts) // the wedge is taken by WedgeCands
	from, to := math.Inf(-1), s.k.Scale/64
	for from <= s.reach() || s.fit.open() {
		if to > 4*s.k.Scale {
			to = math.Inf(1)
		}
		for i := range n {
			for j := i + 1; j < n; j++ {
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
				if err := s.triple(eqs, i, j, l); err != nil {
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
		err = s.take(DiskCand{X: x, Y: y, R: r, RBound: rBound})
	})
	return err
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
	seen, err := s.k.Look(c, s.budget)
	if err != nil {
		return err
	}
	if !seen.Ok {
		// A thinner wall, proven later, still settles the disk that is left open.
		if thin {
			s.open = min(s.open, math.Nextafter(math.Max(diam.Value-diam.Bound, 0), 0))
		}
		s.fit.doubt = s.fit.doubt || asked != proofbound.SurvReject
		return nil
	}
	if !seen.Empty {
		return nil
	}
	switch asked {
	case proofbound.SurvAdmit:
		s.fit.found = true
	case proofbound.SurvStraddle:
		s.fit.doubt = true
	}
	if seen.Spans && thin {
		s.wall(c, seen)
	}
	return nil
}

// wall takes the wall of an admitted disk. Where both contacts lie on the disk, up
// to the rounding of a distance, its own bound stands, so an exact wall reads
// exactly.
func (s *thinSearch) wall(c DiskCand, seen SeenDisk) {
	up := c.R + c.RBound
	if seen.Far <= up+s.k.ReadSlack() {
		s.spans.Take(2*c.R, 2*c.RBound)
	} else {
		up = seen.Far + s.k.ReadSlack()
		s.spans.TakeBetween(2*c.R, 2*c.RBound, 2*up)
	}
	s.hi = min(s.hi, math.Nextafter(2*up, math.Inf(1)))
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

// boxGap is the distance of the items' boxes. The caps of a partial turn are near
// everything.
func (s *thinSearch) boxGap(i, j int) float64 {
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
