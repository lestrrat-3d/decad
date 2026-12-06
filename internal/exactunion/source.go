package exactunion

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch/geom"
)

type replayMeter struct {
	op   *geom.ExactOperation
	held []*geom.ExactReservation
}

func (m *replayMeter) SpendWork(ctx context.Context, n uint64) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	return m.op.Charge(n, 0)
}
func (m *replayMeter) ReserveRecords(ctx context.Context, n uint64) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	return m.op.Charge(0, n)
}
func (m *replayMeter) ReserveBytes(ctx context.Context, n uint64) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	r, err := m.op.Reserve(n)
	if err != nil {
		return err
	}
	m.held = append(m.held, r)
	return nil
}
func (m *replayMeter) close() {
	for _, r := range m.held {
		_ = r.Close()
	}
}

func floatRecord(f float64) geom.Rational {
	v := proof.FloatRat(f)
	return geom.Rational{Negative: v.Sign() < 0, Numerator: v.Num().Bytes(), Denominator: v.Denom().Bytes()}
}
func mathInvalid(f float64) bool { return math.IsNaN(f) || math.IsInf(f, 0) }

// ExtractPrism replays one direct prism's build record, checks a narrow exact
// common-frame class and asks Sketch to verify the section is one simple
// closed line loop. The root caller must separately bind the body to its actual
// document, producer operation and live history, then recheck them at commit.
func ExtractPrism(ctx context.Context, op *geom.ExactOperation, body *topo.Body, ref r3.Frame, id uint64) (Prism, error) {
	if ctx == nil || op == nil || body == nil {
		return Prism{}, fmt.Errorf("%w: invalid prism source", decaderr.ErrUnsupported)
	}
	pp, ok := body.Payload.(prismrecord.Payload)
	if !ok || !body.HasStrictPrismBuildSeal() || pp.SurfaceResult || pp.Xform != r3.Identity() || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 || len(pp.Profile.Holes) != 0 || pp.BlendKind != "" || len(pp.BlendSegs) != 0 || len(pp.Upstream) != 0 {
		return Prism{}, fmt.Errorf("%w: unsupported prism source", decaderr.ErrUnsupported)
	}
	for _, v := range []r3.Vec{pp.Frame.Origin(), pp.Frame.U(), pp.Frame.V(), pp.Frame.N(), ref.Origin(), ref.U(), ref.V(), ref.N()} {
		if !finiteVec(v) {
			return Prism{}, fmt.Errorf("%w: nonfinite prism frame", decaderr.ErrUnsupported)
		}
	}
	if pp.Frame.U() != ref.U() || pp.Frame.V() != ref.V() || pp.Frame.N() != ref.N() {
		return Prism{}, fmt.Errorf("%w: unsupported prism frame axes", decaderr.ErrUnsupported)
	}
	meter := &replayMeter{op: op}
	defer meter.close()
	sealed, err := body.ReplayPrismBuildPayload(ctx, pp.Frame, pp.Xform, pp.Z0, pp.Z1, pp.Z0Delta, pp.Z1Delta, pp.SectionDelta, pp.Z0Denoted, pp.Z1Denoted, []sectionrecord.AnalyticProfileView{pp.Profile.AnalyticSealView()}, meter)
	if err != nil {
		return Prism{}, err
	}
	if !sealed {
		return Prism{}, fmt.Errorf("%w: prism build record changed", decaderr.ErrUnsupported)
	}
	delta := proof.DvSub(proof.DyVec(pp.Frame.Origin()), proof.DyVec(ref.Origin()))
	normal := proof.DyVec(ref.N())
	if !proof.DvIsZero(proof.DvCross(delta, normal)) {
		return Prism{}, fmt.Errorf("%w: prism frame offset", decaderr.ErrUnsupported)
	}
	var shift *big.Rat
	for i := range 3 {
		if !normal[i].IsZero() {
			shift = new(big.Rat).Quo(delta[i].Rat(), normal[i].Rat())
			break
		}
	}
	if shift == nil {
		return Prism{}, fmt.Errorf("%w: degenerate frame", decaderr.ErrUnsupported)
	}
	low, high := pp.DenotedZ0(), pp.DenotedZ1()
	if low == nil || high == nil {
		return Prism{}, fmt.Errorf("%w: unknown prism levels", decaderr.ErrUnsupported)
	}
	low = new(big.Rat).Add(low, shift)
	high = new(big.Rat).Add(high, shift)
	if low.Cmp(high) >= 0 {
		return Prism{}, fmt.Errorf("%w: invalid prism interval", decaderr.ErrUnsupported)
	}
	type line struct{ a, b sectionrecord.Point2 }
	raw := pp.Profile.Outer.Segments
	if len(raw) < 3 || len(raw) > maxSectionEdges {
		return Prism{}, fmt.Errorf("%w: prism line count", decaderr.ErrUnsupported)
	}
	lines := make([]line, len(raw))
	for i, segment := range raw {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return Prism{}, err
			}
		}
		v, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return Prism{}, fmt.Errorf("%w: curved prism section", decaderr.ErrUnsupported)
		}
		switch {
		case v.TStart == 0 && v.TEnd == 1:
			lines[i] = line{v.Start, v.End}
		case v.TStart == 1 && v.TEnd == 0:
			lines[i] = line{v.End, v.Start}
		default:
			return Prism{}, fmt.Errorf("%w: partial prism line", decaderr.ErrUnsupported)
		}
		for _, x := range []float64{lines[i].a.U, lines[i].a.V, lines[i].b.U, lines[i].b.V} {
			if mathInvalid(x) {
				return Prism{}, fmt.Errorf("%w: nonfinite prism line", decaderr.ErrUnsupported)
			}
		}
	}
	start := 0
	tied := false
	for i, l := range lines {
		if l.b != lines[(i+1)%len(lines)].a || l.a == l.b {
			return Prism{}, fmt.Errorf("%w: prism loop closure", decaderr.ErrUnsupported)
		}
		p, q := l.a, lines[start].a
		if p.U < q.U || p.U == q.U && p.V < q.V {
			start = i
			tied = false
		} else if i != start && p == q {
			tied = true
		}
	}
	if tied {
		return Prism{}, fmt.Errorf("%w: ambiguous prism loop rotation", decaderr.ErrUnsupported)
	}
	source := geom.RationalSource{ID: id, Loops: []geom.RationalLoop{{Lines: make([]geom.RationalLine, len(lines))}}}
	for i := range lines {
		l := lines[(start+i)%len(lines)]
		source.Loops[0].Lines[i] = geom.RationalLine{ID: uint64(i), Start: geom.RationalPoint{X: floatRecord(l.a.U), Y: floatRecord(l.a.V)}, End: geom.RationalPoint{X: floatRecord(l.b.U), Y: floatRecord(l.b.V)}}
	}
	if err := verifySimpleSource(op, source); err != nil {
		return Prism{}, err
	}
	if err := ctx.Err(); err != nil {
		return Prism{}, err
	}
	return Prism{Source: source, Low: low, High: high}, nil
}

func verifySimpleSource(op *geom.ExactOperation, source geom.RationalSource) error {
	s, err := op.NewRationalSnapshot(geom.RationalScene{Sources: []geom.RationalSource{source}})
	if err != nil {
		return err
	}
	defer s.Close()
	g, err := s.Subdivide()
	if err != nil {
		return err
	}
	defer g.Close()
	points, edges, uses, err := g.Counts()
	if err != nil {
		return err
	}
	n := len(source.Loops[0].Lines)
	if points != n || edges != n || uses != n {
		return fmt.Errorf("%w: nonsimple prism section", decaderr.ErrUnsupported)
	}
	seen := make([]bool, n)
	for i := 0; i < edges; i++ {
		e, err := g.Edge(i)
		if err != nil {
			return err
		}
		if e.Uses != 1 {
			return fmt.Errorf("%w: multiply used prism edge", decaderr.ErrUnsupported)
		}
		u, err := g.Use(i, 0)
		if err != nil {
			return err
		}
		if u.SourceID != source.ID || u.LoopID != 0 || u.LineID >= uint64(n) || seen[u.LineID] {
			return fmt.Errorf("%w: prism edge incidence", decaderr.ErrUnsupported)
		}
		seen[u.LineID] = true
		t0, t1, err := g.Parameters(i, 0)
		if err != nil {
			return err
		}
		if exactRat(t0).Sign() != 0 || exactRat(t1).Cmp(big.NewRat(1, 1)) != 0 {
			return fmt.Errorf("%w: split prism edge", decaderr.ErrUnsupported)
		}
	}
	f, err := g.WalkFaces()
	if err != nil {
		return err
	}
	defer f.Close()
	count, err := f.Count()
	if err != nil {
		return err
	}
	if count != 2 {
		return fmt.Errorf("%w: nonsimple prism faces", decaderr.ErrUnsupported)
	}
	return nil
}
