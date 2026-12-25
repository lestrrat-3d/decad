package cutshape

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifyoption"
	"github.com/lestrrat-3d/decad/internal/verifyrun"
	"github.com/lestrrat-3d/decad/report"
)

type (
	recheck    = report.RecheckOf[*topo.Body, *topo.Face, report.JointCell]
	diagnostic = verifyrun.Diagnostic
)

// Shapes are the services Verify takes from the owner of the bodies. Each returns only a context error.
type Shapes struct {
	// Run verifies nodes, one shape of each live body.
	Run func(ctx context.Context, nodes []*topo.Body, cfg verifyoption.Config) (*verifyrun.Report, error)
	// Kept reports whether n is the own shape of a body that also keeps a cut.
	Kept func(n *topo.Body) bool
	// Cut is the cut of the body whose own shape is n, or nil where the cut is refused.
	Cut func(ctx context.Context, n *topo.Body) (*topo.Body, error)
	// MissesArea reports whether the cut of n is sure to miss the area tolerance.
	MissesArea func(ctx context.Context, n *topo.Body, cfg verifyoption.Config) (bool, error)
}

// Verify verifies the live bodies on their own shapes. While that leaves anything about a body with a cut open, it reads
// that body as cut and verifies again. So each body has one shape throughout the report, whose Rechecked lists the bodies
// read as cut. Every pass moves at least one more body, so there are at most as many as such bodies, and one.
func (s Shapes) Verify(ctx context.Context, live []*topo.Body, cfg verifyoption.Config) (*verifyrun.Report, error) {
	nodes := slices.Clone(live)
	index := make(map[*topo.Body]int, len(live))
	for i, n := range live {
		index[n] = i
	}
	moved := map[*topo.Body]*recheck{}
	refused := map[*topo.Body]bool{} // bodies without a cut to read
	for {
		run := cfg
		run.SkippedPairs = nil
		for _, p := range cfg.SkippedPairs {
			run.SkippedPairs = append(run.SkippedPairs, verifyoption.SkippedPair{A: nodes[index[p.A]], B: nodes[index[p.B]]})
		}
		found, err := s.Run(ctx, nodes, run)
		if err != nil {
			return nil, err
		}
		open, err := s.open(ctx, found, cfg, refused)
		if err != nil {
			return nil, err
		}
		if len(open) == 0 {
			finish(found, live, nodes, moved)
			return found, nil
		}
		for i, n := range live {
			if open[n] == nil {
				continue
			}
			cut, err := s.Cut(ctx, n)
			if err != nil {
				return nil, err
			}
			if cut == nil {
				refused[n] = true
				continue
			}
			nodes[i] = cut
			moved[n] = &recheck{Body: n, Own: found.Bodies[i], Reasons: open[n]}
		}
	}
}

// open lists, for each body read on its own shape beside a cut, what found leaves open about it. A proven violation or
// interference is no open question.
func (s Shapes) open(ctx context.Context, found *verifyrun.Report, cfg verifyoption.Config, refused map[*topo.Body]bool) (map[*topo.Body][]diagnostic, error) {
	open := map[*topo.Body][]diagnostic{}
	add := func(n *topo.Body, q diagnostic) {
		if n != nil && !refused[n] && s.Kept(n) {
			open[n] = append(open[n], q)
		}
	}
	for _, q := range found.Diagnostics {
		if q.Status == report.Violating || q.Status == report.Interfering {
			continue
		}
		if q.Pair != nil {
			add(q.Pair.A, q)
			add(q.Pair.B, q)
			continue
		}
		if q.Body != nil && q.Code == report.DiagMeasurementBeyondTolerance && q.Reading == report.ReadingArea && s.Kept(q.Body) {
			misses, err := s.MissesArea(ctx, q.Body, cfg)
			if err != nil {
				return nil, err
			}
			if misses {
				continue // the cut would leave the same question open
			}
		}
		add(q.Body, q)
	}
	for _, b := range found.Bodies {
		if len(b.Undercut.Faces) > 0 {
			add(b.Body, diagnostic{Body: b.Body, Code: report.DiagUndercut, Status: b.Status})
		}
	}
	return open, nil
}

// finish marks the rows of the bodies read as cut, names their faces by those of the own shape and lists them.
func finish(found *verifyrun.Report, live, nodes []*topo.Body, moved map[*topo.Body]*recheck) {
	for i, n := range live {
		r := moved[n]
		if r == nil {
			continue
		}
		row := found.Bodies[i]
		row.AsCut = true
		if own, ok := Pair(nodes[i], n); ok {
			for k, f := range row.Undercut.Faces {
				row.Undercut.Faces[k] = own[f]
			}
		}
		found.Rechecked = append(found.Rechecked, *r)
	}
}
