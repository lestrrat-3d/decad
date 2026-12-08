package flushface

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file finds the circle intervals that cover a pair of outlines' failures and checks conditions I1 to I3 of
// agent-docs/flush-contact-design.md §4.4.1. pair.go checks I4 to I8 and builds each pair's zone.

// run is a maximal chain of consecutive outline edges that may form an interval: every edge states one circle, is
// neither Straight nor Line, and has a positive width.
type run struct {
	edges  []int
	circle Circle
}

type runPos struct{ run, pos int }

// interval is the edges lo..hi of one run of one outline.
type interval struct {
	face, run, lo, hi int
}

// links walks one outline's edges: next[e] is the edge that starts where e ends, prev[e] the one that ends where e
// starts, or -1 where the vertex does not join exactly two edges.
type links struct{ next, prev []int }

func newLinks(o Outline) links {
	starts := map[r3.Vec][]int{}
	ends := map[r3.Vec][]int{}
	for i, e := range o.Edges {
		starts[e.A] = append(starts[e.A], i)
		ends[e.B] = append(ends[e.B], i)
	}
	l := links{next: make([]int, len(o.Edges)), prev: make([]int, len(o.Edges))}
	for i := range o.Edges {
		l.next[i], l.prev[i] = -1, -1
	}
	for i, e := range o.Edges {
		if s, in := starts[e.B], ends[e.B]; len(s) == 1 && len(in) == 1 && s[0] != i {
			l.next[i], l.prev[s[0]] = s[0], i
		}
	}
	return l
}

// eligible reports whether edge e may lie in an interval.
func eligible(e Edge) bool { return e.Circle != nil && !e.Straight && !e.Line && e.width() > 0 }

type solver struct {
	budget *proofbound.WorkBudget
	outs   [2]Outline
	links  [2]links
	runs   [2][]run
	at     [2]map[int]runPos
	// marked holds, per outline, the edges that fail or border a failure: a run that closes on itself is cut where
	// they are farthest apart.
	marked [2]map[int]struct{}
	ivs    []interval
	// ivOf maps each edge in an interval to the interval's index in ivs.
	ivOf [2]map[int]int
}

// runAt returns the run holding eligible edge e of face f, reading it once. A run that closes on itself refuses.
func (s *solver) runAt(f, e int) (runPos, bool) {
	if p, ok := s.at[f][e]; ok {
		return p, true
	}
	o, l := s.outs[f], s.links[f]
	if !eligible(o.Edges[e]) {
		return runPos{}, false
	}
	same := func(a, b int) bool {
		return b >= 0 && eligible(o.Edges[b]) && o.Edges[a].Circle.same(*o.Edges[b].Circle)
	}
	start := e
	closed := false
	for same(start, l.prev[start]) {
		start = l.prev[start]
		if start == e {
			closed = true
			break
		}
	}
	r := run{circle: *o.Edges[e].Circle}
	for k := start; k >= 0; k = l.next[k] {
		r.edges = append(r.edges, k)
		if !same(k, l.next[k]) || l.next[k] == start {
			break
		}
	}
	if closed {
		r.edges = s.cutClosed(f, r.edges)
	}
	for pos, k := range r.edges {
		s.at[f][k] = runPos{run: len(s.runs[f]), pos: pos}
	}
	s.runs[f] = append(s.runs[f], r)
	return s.at[f][e], true
}

// cutClosed rotates the edges of a run that closes on itself to start in the middle of the longest stretch free of
// marked edges, so that no interval has to run across the start. A grown interval that reaches the start refuses.
func (s *solver) cutClosed(f int, edges []int) []int {
	n := len(edges)
	var at []int
	for i, e := range edges {
		if _, ok := s.marked[f][e]; ok {
			at = append(at, i)
		}
	}
	if len(at) == 0 {
		return edges
	}
	cut, widest := 0, -1
	for k, i := range at {
		next := at[(k+1)%len(at)]
		gap := (next - i + n) % n
		if gap == 0 {
			gap = n
		}
		if gap > widest {
			cut, widest = (i+gap/2)%n, gap
		}
	}
	return append(slices.Clone(edges[cut:]), edges[:cut]...)
}

// guardFails reports whether the vertex v of face f's outline, moving by rho, may come within the pad of an edge of
// the other outline: its pad is rho + the edge's width and its distance is the exact one (I3).
func (s *solver) guardFails(f int, v r3.Vec, rho float64) (bool, error) {
	other := s.outs[1-f]
	box := [2]r3.Vec{v, v}
	for k := range other.Edges {
		e := &other.Edges[k]
		if err := s.budget.Step(); err != nil {
			return false, err
		}
		pad := padOf(rho, e.width())
		if !within(box, segBox(e.A, e.B), pad) {
			continue
		}
		apart, err := apartBeyond(s.budget, box, nil, e, s.outs[f].Axis, pad)
		if err != nil || !apart {
			return true, err
		}
	}
	return false, nil
}

// mark records the edges a failure names on each outline.
func (s *solver) mark(fl failure) {
	l := s.links[fl.face]
	for _, e := range [3]int{fl.m, l.prev[fl.m], l.next[fl.m]} {
		if e >= 0 {
			s.marked[fl.face][e] = struct{}{}
		}
	}
	s.marked[1-fl.face][fl.e] = struct{}{}
}

// seedsOf returns the edges a failure's moving part names on its own outline: the edge itself, or the two edges at
// a failing vertex, all in one run. A vertex that does not join two eligible edges of one circle refuses (I1).
func (s *solver) seedsOf(fl failure) (runPos, runPos, bool) {
	first, ok := s.runAt(fl.face, fl.m)
	if !ok {
		return runPos{}, runPos{}, false
	}
	var other int
	switch fl.part {
	case partEdge:
		return first, first, true
	case partA:
		other = s.links[fl.face].prev[fl.m]
	default:
		other = s.links[fl.face].next[fl.m]
	}
	if other < 0 {
		return runPos{}, runPos{}, false
	}
	second, ok := s.runAt(fl.face, other)
	if !ok || second.run != first.run {
		return runPos{}, runPos{}, false
	}
	return first, second, true
}

// grow extends and merges the intervals of one run until both ends of every interval pass the guard test and no two
// share an edge or a vertex (I2, I3). It reports false when a guard fails at the end of its run.
func (s *solver) grow(f, runIdx int, spans [][2]int) ([][2]int, bool, error) {
	r := s.runs[f][runIdx]
	o := s.outs[f]
	for {
		slices.SortFunc(spans, func(a, b [2]int) int { return a[0] - b[0] })
		changed := false
		for i := 0; i < len(spans); i++ {
			if i > 0 && spans[i][0] <= spans[i-1][1]+1 {
				spans[i-1][1] = max(spans[i-1][1], spans[i][1])
				spans = slices.Delete(spans, i, i+1)
				i--
				changed = true
				continue
			}
			first, last := o.Edges[r.edges[spans[i][0]]], o.Edges[r.edges[spans[i][1]]]
			bad, err := s.guardFails(f, first.A, first.RA)
			if err != nil {
				return nil, false, err
			}
			if bad {
				if spans[i][0] == 0 {
					return nil, false, nil
				}
				spans[i][0]--
				changed = true
			}
			bad, err = s.guardFails(f, last.B, last.RB)
			if err != nil {
				return nil, false, err
			}
			if bad {
				if spans[i][1] == len(r.edges)-1 {
					return nil, false, nil
				}
				spans[i][1]++
				changed = true
			}
		}
		if !changed {
			return spans, true, nil
		}
	}
}

// admitIntervals covers every failure of the outlines by interval pairs that pass I1 to I8 and returns each pair's
// zone. It reports false when any failure is not covered (agent-docs/flush-contact-design.md §4.4.1).
func admitIntervals(budget *proofbound.WorkBudget, outs [2]Outline, fails []failure) ([]*Zone, bool, error) {
	s := &solver{budget: budget, outs: outs, at: [2]map[int]runPos{{}, {}}, ivOf: [2]map[int]int{{}, {}}}
	for f := range outs {
		s.links[f] = newLinks(outs[f])
	}
	spans := [2]map[int][][2]int{{}, {}}
	s.marked = [2]map[int]struct{}{{}, {}}
	for _, fl := range fails {
		s.mark(fl)
	}
	for _, fl := range fails {
		a, b, ok := s.seedsOf(fl)
		if !ok {
			return nil, false, nil
		}
		spans[fl.face][a.run] = append(spans[fl.face][a.run], [2]int{min(a.pos, b.pos), max(a.pos, b.pos)})
		if _, ok := s.runAt(1-fl.face, fl.e); !ok {
			return nil, false, nil
		}
	}
	for f := range outs {
		for _, runIdx := range sortedInts(spans[f]) {
			grown, ok, err := s.grow(f, runIdx, spans[f][runIdx])
			if err != nil || !ok {
				return nil, false, err
			}
			for _, sp := range grown {
				id := len(s.ivs)
				s.ivs = append(s.ivs, interval{face: f, run: runIdx, lo: sp[0], hi: sp[1]})
				for _, e := range s.runs[f][runIdx].edges[sp[0] : sp[1]+1] {
					s.ivOf[f][e] = id
				}
			}
		}
	}
	// Each failure's part and edge lie in the two intervals of one pair, and an interval belongs to one pair (I1, I2).
	pairOf := map[int]int{}
	pairFails := map[[2]int][]failure{}
	for _, fl := range fails {
		im, ok := s.ivOf[fl.face][fl.m]
		ie, ok2 := s.ivOf[1-fl.face][fl.e]
		if !ok || !ok2 {
			return nil, false, nil
		}
		for _, link := range [2][2]int{{im, ie}, {ie, im}} {
			if p, seen := pairOf[link[0]]; seen && p != link[1] {
				return nil, false, nil
			}
			pairOf[link[0]] = link[1]
		}
		key := [2]int{min(im, ie), max(im, ie)}
		pairFails[key] = append(pairFails[key], fl)
	}
	var zones []*Zone
	shared := newZoneEdges(outs)
	for _, key := range sortedPairs(pairFails) {
		z, ok, err := s.checkPair(key, pairFails[key])
		if err != nil || !ok {
			return nil, false, err
		}
		z.Edges = shared
		zones = append(zones, z)
	}
	return zones, true, nil
}

func sortedInts[V any](m map[int]V) []int {
	keys := make([]int, 0, len(m))
	for k := range m {
		keys = append(keys, k)
	}
	slices.Sort(keys)
	return keys
}

func sortedPairs[V any](m map[[2]int]V) [][2]int {
	keys := make([][2]int, 0, len(m))
	for k := range m {
		keys = append(keys, k)
	}
	slices.SortFunc(keys, func(a, b [2]int) int {
		if a[0] != b[0] {
			return a[0] - b[0]
		}
		return a[1] - b[1]
	})
	return keys
}

// upper rounding helpers: each float operation is within one ulp, so one step bounds the exact result.
func up(x float64) float64 { return math.Nextafter(x, math.Inf(1)) }
func dn(x float64) float64 { return math.Nextafter(x, math.Inf(-1)) }
