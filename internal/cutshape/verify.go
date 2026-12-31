package cutshape

import (
	"cmp"
	"context"
	"maps"
	"slices"

	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/verifyoption"
	"github.com/lestrrat-3d/decad/internal/verifyrun"
	"github.com/lestrrat-3d/decad/report"
)

type (
	recheck    = report.RecheckOf[*topo.Body, *topo.Face, report.JointCell]
	row        = report.BodyReportOf[*topo.Body, *topo.Face, report.JointCell]
	diagnostic = verifyrun.Diagnostic
)

// Shapes are the services Verify takes from the owner of the bodies. Each returns only a context error.
type Shapes struct {
	// Run verifies nodes, one shape of each live body.
	Run func(ctx context.Context, nodes []*topo.Body, cfg verifyoption.Config) (*verifyrun.Report, error)
	// Whole, when not nil, is the own shape of the body that n is a shape of. A run can name a pair by a shape that only its
	// pair work reads (verifyrun.Hooks.PairShape).
	Whole func(n *topo.Body) *topo.Body
	// Kept reports whether n is the own shape of a body that also keeps a cut.
	Kept func(n *topo.Body) bool
	// Cut is the cut of the body whose own shape is n, or nil where the cut is refused.
	Cut func(ctx context.Context, n *topo.Body) (*topo.Body, error)
	// MissesArea reports whether the cut of n is sure to miss the area tolerance.
	MissesArea func(ctx context.Context, n *topo.Body, cfg verifyoption.Config) (bool, error)
	// Slanted reports whether the cut of n is sure to have a facet that squares to no axis. Such a cut has no concave-radius
	// survey (agent-docs/orthogonal-design.md, Wall survey §4).
	Slanted func(n *topo.Body) bool
	// Surveys reports whether the cut of n answers each survey that n's own shape does not run at all, whether the
	// cut decides it or not.
	Surveys func(n *topo.Body) bool
}

// pairKey names two live bodies by their places, the earlier one first.
type pairKey struct{ a, b int }

// pairAnswer is what the last run that read a pair found about it. open says that it left a question.
type pairAnswer struct {
	interferences []report.InterferenceOf[*topo.Body]
	clearances    []report.ClearanceOf[*topo.Body]
	diagnostics   []diagnostic
	touches       []report.TouchOf[*topo.Body]
	open          bool
}

// betters reports whether p says more than old, which left the pair open: it settles the pair, or it has a row where old
// has none.
func (p *pairAnswer) betters(old *pairAnswer) bool {
	return !p.open || len(p.interferences)+len(p.clearances) > len(old.interferences)+len(old.clearances)
}

// reading is the state of one Verify call. Its slices follow live.
type reading struct {
	Shapes

	cfg     verifyoption.Config
	live    []*topo.Body
	index   map[*topo.Body]int
	nodes   []*topo.Body // the shape of each body that the pairs read now
	refused []bool       // bodies whose cut is refused or not proven valid
	usedCut []bool       // bodies with an answer from their cut
	skipped map[pairKey]bool
	seen    map[pairKey]bool // pairs with a body that was not proven valid on its own shape, and that a later run read
	pairs   map[pairKey]*pairAnswer
}

// Verify verifies the live bodies on their own shapes, and answers from a body's cut only what its own shape leaves open.
// An open validity or core reading takes the whole row from the cut. An open pair takes that pair's answer from it, and an
// open survey that survey's result. An answer that a shape has proven is never asked again.
func (s Shapes) Verify(ctx context.Context, live []*topo.Body, cfg verifyoption.Config) (*verifyrun.Report, error) {
	found, err := s.Run(ctx, live, cfg)
	if err != nil {
		return nil, err
	}
	open, err := s.open(ctx, found, cfg)
	if err != nil {
		return nil, err
	}
	if len(open) == 0 {
		return found, nil
	}
	r := &reading{Shapes: s, cfg: cfg, live: live, index: make(map[*topo.Body]int, len(live)), nodes: slices.Clone(live),
		refused: make([]bool, len(live)), usedCut: make([]bool, len(live)),
		skipped: map[pairKey]bool{}, seen: map[pairKey]bool{}, pairs: map[pairKey]*pairAnswer{}}
	for i, n := range live {
		r.index[n] = i
	}
	for _, p := range cfg.SkippedPairs {
		r.skipped[r.key(p.A, p.B)] = true
	}
	r.keep(found, nil)
	own := slices.Clone(found.Bodies)
	if err := r.readPairs(ctx, own, open); err != nil {
		return nil, err
	}
	if err := r.readRows(ctx, found, open); err != nil {
		return nil, err
	}
	for i, n := range live {
		if r.usedCut[i] {
			found.Rechecked = append(found.Rechecked, recheck{Body: n, Own: own[i], Reasons: open[n].all()})
		}
	}
	if len(found.Rechecked) > 0 {
		r.publish(found)
	}
	return found, nil
}

// questions are the findings that leave something open about one body, by what they are about.
type questions struct {
	core, pair, wall, pull, radius []diagnostic
}

func (q *questions) all() []diagnostic {
	return slices.Concat(q.core, q.pair, q.wall, q.pull, q.radius)
}

// open lists, for each body read on its own shape beside a cut, what found leaves open about it. A proven violation or
// interference is no open question.
func (s Shapes) open(ctx context.Context, found *verifyrun.Report, cfg verifyoption.Config) (map[*topo.Body]*questions, error) {
	open := map[*topo.Body]*questions{}
	of := func(n *topo.Body) *questions {
		if n == nil || !s.Kept(n) {
			return &questions{} // nobody reads it
		}
		if open[n] == nil {
			open[n] = &questions{}
		}
		return open[n]
	}
	for _, d := range found.Diagnostics {
		switch {
		case d.Status == report.Violating || d.Status == report.Interfering || d.Code == report.DiagSurveyPrerequisite:
			// It is proven, or it repeats what the validity says.
		case d.Code == report.DiagSharpInnerCorner || d.Code == report.DiagSharpOuterCorner:
			// No second shape can answer it (keepSharpCorner).
		case d.Pair != nil:
			for _, n := range []*topo.Body{d.Pair.A, d.Pair.B} {
				// A record that states Surveys is read at a chord no coarser than its second shape's, so that shape cannot
				// narrow the volume of an overlap that the record has already proven.
				if d.Code == report.DiagMeasurementBeyondTolerance && s.Surveys != nil && s.Surveys(n) && overlaps(found, d.Pair) {
					continue
				}
				q := of(n)
				q.pair = append(q.pair, d)
			}
		case d.Survey == report.SurveyWall:
			q := of(d.Body)
			q.wall = append(q.wall, d)
		case d.Survey == report.SurveyUndercut:
			q := of(d.Body)
			q.pull = append(q.pull, d)
		case d.Survey == report.SurveyConcaveRadius:
			q := of(d.Body)
			q.radius = append(q.radius, d)
		default:
			if d.Body != nil && d.Code == report.DiagMeasurementBeyondTolerance && d.Reading == report.ReadingArea && s.Kept(d.Body) {
				misses, err := s.MissesArea(ctx, d.Body, cfg)
				if err != nil {
					return nil, err
				}
				if misses {
					continue // the cut would leave the same question open
				}
			}
			q := of(d.Body)
			q.core = append(q.core, d)
		}
	}
	for _, b := range found.Bodies {
		q := of(b.Body)
		if len(b.Undercut.Faces) > 0 {
			q.pull = append(q.pull, diagnostic{Body: b.Body, Code: report.DiagUndercut, Status: b.Status, Survey: report.SurveyUndercut})
		}
		if b.Wall.Assessment == report.AssessmentViolated {
			q.wall = nil // a wall proven too thin is answered, however wide its reading
		}
	}
	return open, nil
}

// overlaps reports whether found proves that the two bodies of pair interfere.
func overlaps(found *verifyrun.Report, pair *report.DiagnosticPairOf[*topo.Body]) bool {
	for _, x := range found.Diagnostics {
		if x.Status == report.Interfering && x.Pair != nil && x.Pair.A == pair.A && x.Pair.B == pair.B {
			return true
		}
	}
	return false
}

func (r *reading) key(a, b *topo.Body) pairKey {
	i, j := r.index[a], r.index[b]
	return pairKey{min(i, j), max(i, j)}
}

// keep records what found, a run on r.nodes, says about the pairs of todo, or about every pair where todo is nil.
func (r *reading) keep(found *verifyrun.Report, todo map[pairKey]bool) {
	place := make(map[*topo.Body]int, len(r.nodes))
	for i, n := range r.nodes {
		place[n] = i
	}
	at := func(n *topo.Body) int {
		i, ok := place[n]
		if !ok && r.Whole != nil {
			i = place[r.Whole(n)]
		}
		return i
	}
	answer := func(a, b *topo.Body) (*pairAnswer, report.DiagnosticPairOf[*topo.Body]) {
		k := pairKey{at(a), at(b)}
		if todo != nil && !todo[k] {
			return &pairAnswer{}, report.DiagnosticPairOf[*topo.Body]{} // it was not asked
		}
		if r.pairs[k] == nil {
			r.pairs[k] = &pairAnswer{}
		}
		return r.pairs[k], report.DiagnosticPairOf[*topo.Body]{A: r.live[k.a], B: r.live[k.b],
			ACut: r.nodes[k.a] != r.live[k.a], BCut: r.nodes[k.b] != r.live[k.b]}
	}
	for _, x := range found.Interferences {
		p, of := answer(x.A, x.B)
		x.A, x.B, x.ACut, x.BCut = of.A, of.B, of.ACut, of.BCut
		p.interferences = append(p.interferences, x)
	}
	for _, x := range found.Clearances {
		p, of := answer(x.A, x.B)
		x.A, x.B, x.ACut, x.BCut = of.A, of.B, of.ACut, of.BCut
		p.clearances = append(p.clearances, x)
	}
	for _, x := range found.Touches {
		p, of := answer(x.A, x.B)
		x.A, x.B = of.A, of.B
		p.touches = append(p.touches, x)
	}
	for _, x := range found.Diagnostics {
		if x.Pair == nil {
			continue
		}
		p, of := answer(x.Pair.A, x.Pair.B)
		x.Pair = &of
		p.diagnostics = append(p.diagnostics, x)
		p.open = p.open || x.Status == report.Suspect
	}
}

// readPairs reads the open pairs again with the cuts of their bodies, and for the first time each pair of a body whose
// validity only its cut can prove. Each round moves at least one
// more body to its cut or gives one its own shape back for good. The pairs that such a body has with a cut are read too.
func (r *reading) readPairs(ctx context.Context, own []*row, open map[*topo.Body]*questions) error {
	valid := func(i int) bool { return own[i].Validity.Outcome == report.ValidityValid }
	var back []int // the bodies that the last round gave their own shape back
	for {
		fresh := map[int]bool{} // the bodies that changed their shape, true for one that went to its cut
		for _, i := range back {
			fresh[i] = false
		}
		for i, n := range r.live {
			q := open[n]
			if q == nil || r.nodes[i] != n || r.refused[i] || len(q.core) == 0 && len(q.pair) == 0 {
				continue
			}
			cut, err := r.Cut(ctx, n)
			if err != nil {
				return err
			}
			if cut == nil {
				r.refused[i] = true
				continue
			}
			r.nodes[i], fresh[i] = cut, true
		}
		todo, some := map[pairKey]bool{}, map[int]bool{}
		for i, cut := range fresh {
			for j := range r.live {
				if !cut && r.nodes[j] == r.live[j] {
					continue // the pair was read on both own shapes
				}
				k := pairKey{min(i, j), max(i, j)}
				if i == j || r.skipped[k] || !valid(j) && r.nodes[j] == r.live[j] {
					continue
				}
				if p := r.pairs[k]; p != nil && p.open || !r.seen[k] && (!valid(i) || !valid(j)) {
					todo[k], some[i], some[j] = true, true, true
				}
			}
		}
		if len(todo) == 0 {
			return nil
		}
		var err error
		if back, err = r.readAgain(ctx, open, todo, slices.Sorted(maps.Keys(some)), valid); err != nil {
			return err
		}
	}
}

// readAgain runs the pairs of todo, whose bodies are at the places some, and records the answers. A body whose cut is not
// proven valid goes back to its own shape where valid says that this one is, and its place is returned. Its earlier answers stay.
func (r *reading) readAgain(ctx context.Context, open map[*topo.Body]*questions, todo map[pairKey]bool, some []int,
	valid func(int) bool) ([]int, error) {
	run := r.cfg
	run.Wall, run.Pull, run.ConcaveRadius, run.SkippedPairs = nil, nil, false, nil
	nodes := make([]*topo.Body, len(some))
	for x, i := range some {
		nodes[x] = r.nodes[i]
		for _, j := range some[x+1:] {
			if !todo[pairKey{i, j}] {
				run.SkippedPairs = append(run.SkippedPairs, verifyoption.SkippedPair{A: r.nodes[i], B: r.nodes[j]})
			}
		}
	}
	found, err := r.Run(ctx, nodes, run)
	if err != nil {
		return nil, err
	}
	proven := make(map[int]bool, len(some))
	for x, i := range some {
		proven[i] = found.Bodies[x].Validity.Outcome == report.ValidityValid
	}
	before := map[pairKey]*pairAnswer{}
	for k := range todo {
		if !proven[k.a] || !proven[k.b] {
			delete(todo, k)
			continue
		}
		if p := r.pairs[k]; p != nil {
			before[k] = p
			delete(r.pairs, k)
		}
		r.seen[k] = true
	}
	r.keep(found, todo)
	for k := range todo {
		if old := before[k]; old != nil && r.pairs[k] != nil && !r.pairs[k].betters(old) {
			r.pairs[k] = old // the cuts leave the pair open too
			continue
		}
		for _, i := range [2]int{k.a, k.b} {
			r.usedCut[i] = r.usedCut[i] || r.nodes[i] != r.live[i]
		}
		if p := r.pairs[k]; p != nil && p.open {
			for _, i := range [2]int{k.a, k.b} {
				if n := r.live[i]; r.nodes[i] == n && r.Kept(n) {
					if open[n] == nil {
						open[n] = &questions{}
					}
					open[n].pair = append(open[n].pair, p.diagnostics...)
				}
			}
		}
	}
	var back []int
	for _, i := range some {
		if n := r.live[i]; r.nodes[i] != n && !proven[i] && valid(i) {
			r.nodes[i], r.refused[i] = n, true
			back = append(back, i)
		}
	}
	return back, nil
}

// surveys reports whether n's second shape also answers the surveys its own record does not run.
func (r *reading) surveys(n *topo.Body) bool { return r.Surveys != nil && r.Surveys(n) }

// readRows answers what the rows of found leave open. A run on one cut alone reads no pair.
func (r *reading) readRows(ctx context.Context, found *verifyrun.Report, open map[*topo.Body]*questions) error {
	for i, n := range r.live {
		q := open[n]
		if q == nil || r.refused[i] && len(q.core) > 0 {
			continue
		}
		own := found.Bodies[i]
		valid := own.Validity.Outcome == report.ValidityValid
		run := r.cfg
		run.SkippedPairs, run.Clearances = nil, false
		if valid { // its surveys have answered, or are among the questions
			if len(q.wall) == 0 {
				run.Wall = nil
			}
			if len(q.pull) == 0 {
				run.Pull = nil
			}
			run.ConcaveRadius = len(q.radius) > 0 && !r.Slanted(n)
		}
		if len(q.core) == 0 && run.Wall == nil && run.Pull == nil && !run.ConcaveRadius {
			continue
		}
		cut, err := r.Cut(ctx, n)
		if err != nil {
			return err
		}
		if cut == nil {
			continue
		}
		second, err := r.Run(ctx, []*topo.Body{cut}, run)
		if err != nil {
			return err
		}
		c := second.Bodies[0]
		if valid && c.Validity.Outcome != report.ValidityValid {
			continue // it answers nothing that the own shape does not
		}
		named := nameFaces(c, n)
		if len(q.core) == 0 {
			took := false
			if found.Bodies[i], took = merge(found.Request, own, own, c, q, named, r.surveys(n)); took {
				r.usedCut[i] = true
			}
			continue
		}
		c.Body, c.AsCut, r.usedCut[i] = n, true, true
		if valid {
			found.Bodies[i], _ = merge(found.Request, c, own, c, q, named, r.surveys(n))
			keepSharpCorner(found.Bodies[i], own, report.DiagSharpInnerCorner)
			keepSharpCorner(found.Bodies[i], own, report.DiagSharpOuterCorner)
			continue
		}
		c.Wall.Request, c.Undercut.Request = found.Request.Wall, found.Request.Undercut
		c.Wall.AsCut, c.Undercut.AsCut, c.ConcaveRadius.AsCut = run.Wall != nil, run.Pull != nil, run.ConcaveRadius
		keepSharpCorner(c, own, report.DiagSharpInnerCorner)
		keepSharpCorner(c, own, report.DiagSharpOuterCorner)
		found.Bodies[i] = c
	}
	return nil
}

// keepSharpCorner keeps own's sharp-corner finding on r, the row that replaces it. The finding is a fact of how the
// body was built, so no row of a second shape removes it.
func keepSharpCorner(r, own *row, code report.DiagnosticCode) {
	sharp := func(d diagnostic) bool { return d.Code == code }
	i := slices.IndexFunc(own.Diagnostics, sharp)
	if i < 0 || slices.ContainsFunc(r.Diagnostics, sharp) {
		return
	}
	r.Diagnostics = append(slices.Clip(r.Diagnostics), own.Diagnostics[i])
	if r.Status == report.Sound {
		r.Status = report.Suspect
	}
}

// publish puts the pairs of found and its findings and status together from the kept answers, in the order Run has.
func (r *reading) publish(found *verifyrun.Report) {
	found.Interferences, found.Diagnostics, found.Touches = []report.InterferenceOf[*topo.Body]{}, nil, nil
	if r.cfg.Clearances {
		found.Clearances = []report.ClearanceOf[*topo.Body]{}
	}
	for _, b := range found.Bodies {
		found.Diagnostics = append(found.Diagnostics, b.Diagnostics...)
	}
	open := false
	for _, k := range slices.SortedFunc(maps.Keys(r.pairs), func(x, y pairKey) int { return cmp.Or(cmp.Compare(x.a, y.a), cmp.Compare(x.b, y.b)) }) {
		p := r.pairs[k]
		found.Interferences = append(found.Interferences, p.interferences...)
		found.Clearances = append(found.Clearances, p.clearances...)
		found.Diagnostics = append(found.Diagnostics, p.diagnostics...)
		found.Touches = append(found.Touches, p.touches...)
		open = open || p.open
	}
	found.Status = verifyrun.AggregateStatus(found, open)
}

// nameFaces names the undercut faces of a row of a cut by the faces of own, once each and in their order. Where the faces
// of the two do not match it names none, returns false, and the row's finding still says that there is one.
func nameFaces(r *row, own *topo.Body) bool {
	if len(r.Undercut.Faces) == 0 {
		return true
	}
	names, ok := Pair(r.Body, own)
	if !ok {
		r.Undercut.Faces, r.Undercut.Coverage = nil, report.CoveragePartial
		return false
	}
	listed := make(map[*topo.Face]bool, len(r.Undercut.Faces))
	for _, f := range r.Undercut.Faces {
		listed[names[f]] = true
	}
	r.Undercut.Faces = slices.DeleteFunc(slices.Clone(topobuild.Faces(own)), func(f *topo.Face) bool { return !listed[f] })
	return true
}

// merge is core, which is own or cut, with own's surveys. A survey that q leaves open is cut's where cut decides it, and
// merge reports whether any is. named says that the faces cut lists are own's. Where all is set, a survey that own does
// not run at all is cut's too.
func merge(req report.VerifyRequest, core, own, cut *row, q *questions, named, all bool) (*row, bool) {
	r := *core
	r.Wall, r.Undercut, r.ConcaveRadius = own.Wall, own.Undercut, own.ConcaveRadius
	took := false
	unrun := func(found []diagnostic) bool {
		return all && slices.ContainsFunc(found, func(d diagnostic) bool { return d.Code == report.DiagUnsupportedSurveyPayload })
	}
	if len(q.wall) > 0 && (unrun(own.Wall.Diagnostics) ||
		decided(cut.Wall.Assessment) && (!decided(own.Wall.Assessment) || len(cut.Wall.Diagnostics) == 0)) {
		r.Wall, took = cut.Wall, true
		r.Wall.Request, r.Wall.AsCut = req.Wall, true
	}
	// A face proven on the own shape stays proven, so an answer that does not name it is not taken.
	lost := slices.ContainsFunc(own.Undercut.Faces, func(f *topo.Face) bool { return !named || !slices.Contains(cut.Undercut.Faces, f) })
	if len(q.pull) > 0 && (unrun(own.Undercut.Diagnostics) || decided(cut.Undercut.Assessment)) && !lost {
		r.Undercut, took = cut.Undercut, true
		r.Undercut.Request, r.Undercut.AsCut = req.Undercut, true
	}
	if len(q.radius) > 0 && measured(cut.ConcaveRadius.Outcome) && (!measured(own.ConcaveRadius.Outcome) || len(cut.ConcaveRadius.Diagnostics) == 0) {
		r.ConcaveRadius, took = cut.ConcaveRadius, true
		r.ConcaveRadius.AsCut = true
	}
	if !took && core == own {
		return own, false
	}
	kept := slices.DeleteFunc(slices.Clone(core.Diagnostics), func(d diagnostic) bool { return d.Survey != report.SurveyNone })
	r.Diagnostics = slices.Concat(kept, r.Wall.Diagnostics, r.Undercut.Diagnostics, r.ConcaveRadius.Diagnostics)
	r.Status = report.Sound
	for _, d := range r.Diagnostics {
		if d.Status == report.Violating || r.Status == report.Sound {
			r.Status = d.Status
		}
	}
	return &r, took
}

func decided(a report.Assessment) bool {
	return a == report.AssessmentMet || a == report.AssessmentViolated
}

func measured(o report.ScalarOutcome) bool {
	return o == report.ScalarMeasured || o == report.ScalarAbsent
}
