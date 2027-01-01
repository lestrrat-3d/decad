// Package pipejoin builds one or two straight prisms joined to a bent round bar whose ends stand on or in them,
// and a bore along that bar, or one prism joined to several such bars
// (agent-docs/coplanar-contact-design.md §29.7).
package pipejoin

import (
	"context"
	"errors"
	"fmt"
	"maps"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Payload is the record of a bent bar and the one or two prisms that its ends stand on. Each end run is held from the cap that
// it leaves, so the parts share discs alone. All parts have one placement.
type Payload struct {
	Prisms []prismrecord.Payload
	Pipe   sweeprecord.Payload
	// Feet are where the pipe's start and end stand.
	Feet [2]Foot
	// PrismNames and PipeNames are the names of the faces that the result's come from, by their role in each part.
	PrismNames []map[string]Names
	PipeNames  map[string]Names
	// More are further bars on the one prism of the record, each strictly apart from every other bar. A record that has
	// them has no Bore and no second prism.
	More []Bar
	// Bore is a bore along the whole pipe, or nil.
	Bore *Drill
	// Wall is the thickness in millimetres of the body's wall, where the body is the inward shell of this record with
	// the prism's cap away from the pipe open. It is zero for the solid. A lined record has no Bore.
	Wall float64
}

// Bar is a bent round bar with its feet and the names of its faces.
type Bar struct {
	Pipe  sweeprecord.Payload
	Feet  [2]Foot
	Names map[string]Names
}

// Bars are the record's bars, the pipe first.
func (p Payload) Bars() []Bar {
	return append([]Bar{{Pipe: p.Pipe, Feet: p.Feet, Names: p.PipeNames}}, p.More...)
}

// Foot names a prism and one of its caps (Caps). Prism is -1 for a free end.
type Foot struct{ Prism, Cap int }

// Names are one face's provenance.
type Names struct{ Origins, Upstream []provenance.Ref }

// Caps are the cap roles of either part: the prism's low and high one, the pipe's start and end.
var Caps = [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}

// Transform returns the placement both parts share.
func (p Payload) Transform() r3.Transform { return p.Pipe.Transform() }

// MassRecord presents the parts to the mass integrator. They share the feet's discs alone and the held bore lies in them.
func (p Payload) MassRecord() massmoment.SweepRecord {
	record := p.Pipe.MassRecord()
	for _, bar := range p.More {
		record.Spans = append(record.Spans, bar.Pipe.MassRecord().Spans...)
	}
	for _, prism := range p.Prisms {
		record.Spans = append(record.Spans, massmoment.SweepSpanRecord{Prism: prism.MassRecord()})
	}
	if p.Bore != nil {
		record.Taken = p.Bore.Pipe.MassRecord().Spans
	}
	return record
}

// Placed rebuilds the body under a rigid placement. Join's facts are about the parts beside each other in their common
// coordinates, which the placement carries over unchanged.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Prisms, p.Pipe, p.More = slices.Clone(p.Prisms), placed(p.Pipe, composed), slices.Clone(p.More)
	for i := range p.More {
		p.More[i].Pipe = placed(p.More[i].Pipe, composed)
	}
	for i := range p.Prisms {
		p.Prisms[i].Xform = composed
	}
	if p.Bore != nil {
		p.Bore = &Drill{Pipe: placed(p.Bore.Pipe, composed), Names: p.Bore.Names}
	}
	return Build(ctx, env, p)
}

func placed(pipe sweeprecord.Payload, composed r3.Transform) sweeprecord.Payload {
	pipe.Prism.Xform, pipe.Spans = composed, slices.Clone(pipe.Spans)
	for i := range pipe.Spans {
		pipe.Spans[i].Prism.Xform, pipe.Spans[i].Revolve.Xform = composed, composed
	}
	return pipe
}

// recordOf is the record of a body that is one, or of a bent bar with two free ends. Its slices are the caller's own.
func recordOf(body *topo.Body) (Payload, bool) {
	switch p := body.Payload.(type) {
	case Payload:
		p.Prisms, p.PrismNames, p.Pipe.Spans = slices.Clone(p.Prisms), slices.Clone(p.PrismNames), slices.Clone(p.Pipe.Spans)
		p.More = slices.Clone(p.More)
		return p, true
	case sweeprecord.Payload:
		names, ok := namesOf(body)
		p.Spans = slices.Clone(p.Spans)
		return Payload{Pipe: p, Feet: [2]Foot{{Prism: -1}, {Prism: -1}}, PipeNames: names}, ok && roundBar(p)
	}
	return Payload{}, false
}

// Join unites a and b where one is a straight prism and the other a composite sweep of a full circle, or such a sweep joined
// to a prism before, and an end of the sweep or both stand on the prism's caps or in it. One of them can also be a prism
// with such sweeps on it, and the other one more sweep that stands on that prism. ok is false where the result is not
// proven to be such a record; another route must then answer.
func Join(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	if _, record := b.Payload.(Payload); record {
		a, b = b, a
	}
	if _, plate := a.Payload.(prismrecord.Payload); plate {
		a, b = b, a
	}
	if !a.Solid || !b.Solid {
		return nil, false, nil
	}
	p, ok := recordOf(a)
	if !ok || p.Bore != nil || p.Wall != 0 {
		return nil, false, nil
	}
	names, ok := namesOf(b)
	if !ok {
		return nil, false, nil
	}
	switch part := b.Payload.(type) {
	case prismrecord.Payload:
		if len(p.More) != 0 || !revolveseat.ExactPrism(part) || part.Xform != p.Transform() {
			return nil, false, nil
		}
		part.Carriers = nil // its owner is the operand's body
		if !p.stand(ctx, part, names) {
			return nil, false, ctx.Err()
		}
	case sweeprecord.Payload:
		if !p.standBar(ctx, part, names) {
			return nil, false, ctx.Err()
		}
	default:
		return nil, false, nil
	}
	body, err := Build(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// Pair reports that Join may unite a and b as they are: a prism and a round bar, or a record and either of them. It proves
// nothing about where they lie.
func Pair(a, b *topo.Body) bool {
	kind := func(body *topo.Body) (record, prism, bar bool) {
		switch p := body.Payload.(type) {
		case Payload:
			return p.Bore == nil && p.Wall == 0, false, false
		case prismrecord.Payload:
			return false, true, false
		case sweeprecord.Payload:
			return false, false, roundBar(p)
		}
		return false, false, false
	}
	aRecord, aPrism, aBar := kind(a)
	bRecord, bPrism, bBar := kind(b)
	return aRecord && (bPrism || bBar) || bRecord && (aPrism || aBar) || aPrism && bBar || aBar && bPrism
}

// namesOf reads the names of a body's faces by role. ok is false where a face has no role of the body's own.
func namesOf(body *topo.Body) (map[string]Names, bool) {
	names, named := make(map[string]Names), make(map[*topo.Face]struct{})
	for role, face := range topobuild.FacesByRole(body) {
		names[role] = Names{Origins: slices.Clone(face.Origins), Upstream: slices.Clone(face.Upstream)}
		named[face] = struct{}{}
	}
	return names, len(named) == len(topobuild.Faces(body))
}

// roundBar reports that pipe is an open bent bar of one full circle, built on exactly the path it states.
func roundBar(pipe sweeprecord.Payload) bool {
	outer := pipe.Prism.Profile.Outer.Segments
	if pipe.SurfaceResult || pipe.ClosedComposite || pipe.Off != (sweeprecord.OffPath{}) ||
		len(pipe.Spans) < 2 || len(outer) != 1 || len(pipe.Prism.Profile.Holes) != 0 {
		return false
	}
	_, circle := outer[0].(sectionrecord.CircleSeg)
	return circle
}

// stand adds prism, whose faces have names, to the record with the pipe's free ends that stand on it. It proves that what
// the record then holds of the pipe meets prism in one or two discs alone, each strictly inside a cap, and that the rest of
// the pipe lies in prism. A held end run lies beyond its cap's plane, where the prism has no point. Every other run, and
// every other prism, must be strictly apart from prism along one of prism's axes. p's slices must be its own.
func (p *Payload) stand(ctx context.Context, prism prismrecord.Payload, names map[string]Names) bool {
	at, last := len(p.Prisms), len(p.Pipe.Spans)-1
	var discs []sectionrecord.CircleSeg
	var caps []int
	for end, i := range [2]int{0, last} {
		if p.Feet[end].Prism >= 0 {
			continue
		}
		f, ok := foot(ctx, prism, p.Pipe.Spans[i], end)
		if !ok {
			continue
		}
		p.Feet[end], p.Pipe.Spans[i] = Foot{Prism: at, Cap: f.cap}, f.held
		discs, caps = append(discs, f.disc), append(caps, f.cap)
		if f.flush {
			// The bar's end is a part of the prism's other cap, which answers to its names too.
			role, end := Caps[1-f.cap], p.PipeNames[Caps[end]]
			names = maps.Clone(names)
			names[role] = Names{Origins: merged(names[role].Origins, end.Origins), Upstream: merged(names[role].Upstream, end.Upstream)}
		}
	}
	if len(discs) == 0 || len(discs) == 2 && caps[0] == caps[1] && !discsApart(discs[0], discs[1]) {
		return false
	}
	for i, span := range p.Pipe.Spans {
		if i == 0 && p.Feet[0].Prism == at || i == last && p.Feet[1].Prism == at {
			continue
		}
		if span.Axial || !apart(ctx, prism, extentOf(ctx, span)) {
			return false
		}
	}
	for _, other := range p.Prisms {
		if !apart(ctx, prism, func(along r3.Vec) (float64, float64, float64, error) {
			return other.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork(), nil)
		}) {
			return false
		}
	}
	p.Prisms, p.PrismNames = append(p.Prisms, prism), append(p.PrismNames, names)
	return true
}

// standBar adds pipe, a bar whose faces have names, to a record of one prism. The bar must stand on that prism as stand
// proves it, and each of its runs must be strictly apart from every run of the other bars along one of the prism's axes.
// What a foot drops of a bar lies in the prism, so the bars are compared from their caps on.
func (p *Payload) standBar(ctx context.Context, pipe sweeprecord.Payload, names map[string]Names) bool {
	if len(p.Prisms) != 1 || !roundBar(pipe) || pipe.Transform() != p.Transform() {
		return false
	}
	pipe.Spans = slices.Clone(pipe.Spans)
	one := Payload{Pipe: pipe, Feet: [2]Foot{{Prism: -1}, {Prism: -1}}, PipeNames: names}
	if !one.stand(ctx, p.Prisms[0], p.PrismNames[0]) {
		return false
	}
	own := runBoxes(ctx, p.Prisms[0], one.Pipe)
	for _, bar := range p.Bars() {
		for _, other := range runBoxes(ctx, p.Prisms[0], bar.Pipe) {
			if slices.ContainsFunc(own, func(box runBox) bool { return !box.clear(other) }) {
				return false
			}
		}
	}
	p.PrismNames, p.More = one.PrismNames, append(p.More, one.Bars()[0])
	return true
}

// runBox holds the least and the greatest reach of a run along each axis of a prism, bounds included. A reach that is not
// known is NaN, and clears nothing.
type runBox [3][2]float64

func (b runBox) clear(other runBox) bool {
	for i := range b {
		if b[i][1] < other[i][0] || other[i][1] < b[i][0] {
			return true
		}
	}
	return false
}

func runBoxes(ctx context.Context, prism prismrecord.Payload, pipe sweeprecord.Payload) []runBox {
	boxes := make([]runBox, len(pipe.Spans))
	for i, span := range pipe.Spans {
		for axis, along := range axesOf(prism) {
			lo, hi, bound, err := extentOf(ctx, span)(along)
			if err != nil {
				lo, hi = math.NaN(), math.NaN()
			}
			boxes[i][axis][0], boxes[i][axis][1] = widened(lo, hi, bound)
		}
	}
	return boxes
}

// extentOf reads a run's extent along a direction, and the bound on both its ends.
func extentOf(ctx context.Context, span sweeprecord.SpanPayload) func(r3.Vec) (float64, float64, float64, error) {
	return func(along r3.Vec) (float64, float64, float64, error) {
		if span.Arc {
			return span.Revolve.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork())
		}
		return span.Prism.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork(), nil)
	}
}

// shifted is level plus by. ok is false where that is no float.
func shifted(level float64, by *big.Rat) (float64, bool) {
	return new(big.Rat).Add(by, proofarith.FloatRat(level)).Float64()
}

func merged(a, b []provenance.Ref) []provenance.Ref {
	out := slices.Clone(a)
	for _, ref := range b {
		if !slices.Contains(out, ref) {
			out = append(out, ref)
		}
	}
	return out
}

// standing is an end run of the pipe at a prism's cap.
type standing struct {
	held  sweeprecord.SpanPayload // the run from the cap on
	disc  sectionrecord.CircleSeg // what it covers of the cap, in the prism's plane
	cap   int
	flush bool // the run went through the prism up to its other cap
}

// foot reads how span, the pipe's first (end 0) or last (end 1) run, leaves prism through a cap. Its free end lies on that
// cap, inside the prism or on its other cap. ok is false where that is not proven, or where the cap's level in the run's own
// frame is no float.
func foot(ctx context.Context, prism prismrecord.Payload, span sweeprecord.SpanPayload, end int) (out standing, ok bool) {
	disc, low, high, relative, err := footDisc(ctx, prism, span)
	if err != nil || !relative.stated || !revolveseat.HoldsDisc(prism.Profile, disc) {
		return out, false
	}
	run := span.Prism
	// The free end is the run's start for the first run and its end for the last one. It must be the one at the prism.
	along := relative.along
	free, level := low, prism.Z1
	out = standing{held: span, disc: disc, cap: 1, flush: low == prism.Z0}
	if (end == 0) != along {
		free, level = high, prism.Z0
		out.cap, out.flush = 0, high == prism.Z1
	}
	if free < prism.Z0 || free > prism.Z1 || !(low < prism.Z0 || high > prism.Z1) {
		return out, false
	}
	// The cap lies as far from the run's free end in the run's own frame as in the prism's.
	in := new(big.Rat).Sub(proofarith.FloatRat(level), proofarith.FloatRat(free))
	if !along {
		in.Neg(in)
	}
	own, held := run.Z0, &out.held.Prism
	if end == 1 {
		own = run.Z1
	}
	cut, exact := shifted(own, in)
	if !exact {
		return out, false
	}
	if end == 0 {
		held.Z0, held.Z0Denoted = cut, prismplacement.LevelDenotation{}
	} else {
		held.Z1, held.Z1Denoted = cut, prismplacement.LevelDenotation{}
	}
	return out, held.Z0 < held.Z1
}

// discsApart reports exactly that two discs have no common point.
func discsApart(a, b sectionrecord.CircleSeg) bool {
	squared, ok := proofarith.DySquaredDistance3(a.Center.U, a.Center.V, 0, b.Center.U, b.Center.V, 0)
	ra, rb := proofarith.FloatRat(a.Radius.Mag()), proofarith.FloatRat(b.Radius.Mag())
	if !ok || ra == nil || rb == nil {
		return false
	}
	reach := new(big.Rat).Add(ra, rb)
	return squared.Rat().Cmp(reach.Mul(reach, reach)) > 0
}

// axesOf are the prism's sweep and the two axes of its plane.
func axesOf(prism prismrecord.Payload) [3]r3.Vec {
	return [3]r3.Vec{prism.Dir(0, 0, 1), prism.Dir(1, 0, 0), prism.Dir(0, 1, 0)}
}

// widened is the extent from lo to hi with the bound on both ends added outward.
func widened(lo, hi, bound float64) (float64, float64) {
	least, _ := proofbound.BoundedEnds(proofbound.MeasuredScalar(lo, bound))
	_, most := proofbound.BoundedEnds(proofbound.MeasuredScalar(hi, bound))
	return least, most
}

// apart proves a part strictly apart from the prism along one of the prism's axes, bounds included. other is the part's extent
// along a direction and the bound on both its ends.
func apart(ctx context.Context, prism prismrecord.Payload, other func(r3.Vec) (float64, float64, float64, error)) bool {
	for _, along := range axesOf(prism) {
		a0, a1, aBound, err := prism.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork(), nil)
		if err != nil {
			continue
		}
		b0, b1, bBound, err := other(along)
		if err != nil {
			continue
		}
		aLow, aHigh := widened(a0, a1, aBound)
		bLow, bHigh := widened(b0, b1, bBound)
		if aHigh < bLow || bHigh < aLow {
			return true
		}
	}
	return false
}

// Parts are the bodies of a record's parts and the faces that they share.
type Parts struct {
	// Bodies are the prisms, then the bars (Payload.Bars), and then the bore where there is one.
	Bodies []*topo.Body
	// Discs are each bar's ends that stand on a cap, and nil for a free end.
	Discs [][2]*topo.Face
	// Mouths are the bore's ends.
	Mouths [2]*topo.Face
}

// pipeAt is the pipe's place in Parts.Bodies. The other bars follow it.
func (p Payload) pipeAt() int { return len(p.Prisms) }

// Mouth is the part, by its place in Bodies, and the cap (Caps) that the bore opens at an end of the pipe.
func (p Payload) Mouth(end int) (part, c int) {
	if foot := p.Feet[end]; foot.Prism >= 0 {
		return foot.Prism, 1 - foot.Cap
	}
	return p.pipeAt(), end
}

// Parts builds the parts under one producer.
func (p Payload) Parts(ctx context.Context, env topo.Env) (Parts, error) {
	var out Parts
	for _, prism := range p.Prisms {
		body, err := prismrecord.Build(ctx, env, prism, freeform.NewFreeformWork())
		if err != nil {
			return Parts{}, err
		}
		out.Bodies = append(out.Bodies, body)
	}
	bars := p.Bars()
	pipes := slices.Clone(bars)
	if p.Bore != nil {
		pipes = append(pipes, Bar{Pipe: p.Bore.Pipe, Feet: p.Feet})
	}
	for _, pipe := range pipes {
		body, err := pipe.Pipe.Placed(ctx, env, p.Transform())
		if err != nil {
			return Parts{}, err
		}
		out.Bodies = append(out.Bodies, body)
	}
	for _, part := range out.Bodies {
		if len(part.Lumps) != 1 || len(part.Lumps[0].Shells) != 1 {
			return Parts{}, fmt.Errorf("%w: a joined pipe needs parts of one shell", decaderr.ErrUnsupported)
		}
	}
	out.Discs = make([][2]*topo.Face, len(bars))
	for i, pipe := range pipes {
		ends := topobuild.FacesByRole(out.Bodies[p.pipeAt()+i])
		for end, foot := range pipe.Feet {
			if i < len(bars) && foot.Prism < 0 {
				continue
			}
			disc := ends[Caps[end]]
			if disc == nil || len(disc.Loops) != 1 {
				return Parts{}, fmt.Errorf("%w: a joined pipe ends in one disc", decaderr.ErrUnsupported)
			}
			if i < len(bars) {
				out.Discs[i][end] = disc
			} else {
				out.Mouths[end] = disc
			}
		}
	}
	return out, nil
}

// Build makes one body of the parts. A disc that the pipe stands on leaves both its faces, and its rim becomes a hole of the
// cap, shared with the wall that stands on it. An end of the bore opens its cap the same way, and the bore's faces turn over.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	if p.Wall != 0 {
		return buildLined(ctx, env, p)
	}
	parts, err := p.Parts(ctx, env)
	if err != nil {
		return nil, err
	}
	bars, body, sewn := p.Bars(), parts.Bodies[0], make(map[*topo.Edge]struct{})
	roles := make([]map[string]*topo.Face, len(parts.Bodies))
	for i, part := range parts.Bodies {
		roles[i] = topobuild.FacesByRole(part)
	}
	open := func(part, c int, discs []*topo.Face, turned bool) error {
		if len(discs) == 0 {
			return nil
		}
		old, own := roles[part][Caps[c]], parts.Bodies[part].Lumps[0].Shells[0].Faces
		if old == nil {
			return fmt.Errorf("%w: a part of a joined pipe has no such cap", decaderr.ErrUnsupported)
		}
		cover := topobuild.OpenFace(env.Alloc, body, old, discs, turned)
		roles[part][Caps[c]], own[slices.Index(own, old)] = cover, cover
		for _, disc := range discs {
			for _, use := range disc.Loops[0].CoEdges {
				use.Edge.Convex = turned // a wall that stands on the cap rises out of it
				sewn[use.Edge] = struct{}{}
			}
		}
		return nil
	}
	for at := range parts.Bodies {
		for c := range Caps {
			var feet, mouths []*topo.Face
			for i, bar := range bars {
				for end, foot := range bar.Feet {
					if foot == (Foot{Prism: at, Cap: c}) {
						feet = append(feet, parts.Discs[i][end])
					}
				}
			}
			for end := range p.Feet {
				if part, in := p.Mouth(end); p.Bore != nil && part == at && in == c {
					mouths = append(mouths, parts.Mouths[end])
				}
			}
			if err := open(at, c, feet, false); err != nil {
				return nil, err
			}
			if err := open(at, c, mouths, true); err != nil {
				return nil, err
			}
		}
	}
	names := slices.Clone(p.PrismNames)
	for _, bar := range bars {
		names = append(names, bar.Names)
	}
	if p.Bore != nil {
		names = append(names, p.Bore.Names)
		bore := parts.Bodies[len(parts.Bodies)-1]
		for _, edge := range topobuild.Edges(bore) {
			if _, mouth := sewn[edge]; !mouth {
				edge.Convex = !edge.Convex && !edge.Tangent
			}
		}
		for _, face := range topobuild.Faces(bore) {
			stitchrecord.ReverseFaceOrientation(face)
		}
	}
	shell := body.Lumps[0].Shells[0]
	for i, part := range parts.Bodies {
		for role, face := range roles[i] {
			from := names[i][role]
			face.Origins, face.Upstream = slices.Clone(from.Origins), slices.Clone(from.Upstream)
		}
		if i == 0 {
			shell.Faces = slices.DeleteFunc(shell.Faces, parts.shared)
			continue
		}
		for _, face := range topobuild.Faces(part) {
			if !parts.shared(face) {
				face.Body = body
				shell.Faces = append(shell.Faces, face)
			}
		}
		if i < p.pipeAt()+len(bars) {
			body.Bounds = around(body.Bounds, part.Bounds)
		}
	}
	if err := compositesweep.AuditBoundary(ctx, body, sewn); err != nil {
		return nil, err
	}
	for _, edge := range topobuild.Edges(body) {
		if len(edge.Faces) != 2 {
			return nil, fmt.Errorf("%w: the boundary of a prism with a joined pipe is not closed", decaderr.ErrUnsupported)
		}
	}
	if joined := parts.Bodies[1 : p.pipeAt()+len(bars)]; len(joined) != 0 {
		if err := revolvebore.Add(body, joined...); err != nil {
			return nil, err
		}
	}
	if p.Bore != nil {
		if err := revolvebore.Subtract(body, parts.Bodies[p.pipeAt()+len(bars)]); err != nil {
			return nil, err
		}
	}
	body.Payload = p
	return body, nil
}

// shared reports whether face lies between two parts or closes the bore, so that the body does not have it.
func (p Parts) shared(face *topo.Face) bool {
	return slices.ContainsFunc(p.Discs, func(ends [2]*topo.Face) bool { return slices.Contains(ends[:], face) }) ||
		slices.Contains(p.Mouths[:], face)
}

// around is the box of two boxes. The least and greatest of two readings are off by no more than the worse of them.
func around(a, b measurement.Box) measurement.Box {
	bound := math.Max(a.Bound.Base(), b.Bound.Base())
	return measurement.Box{
		Min:       r3.Vec{X: math.Min(a.Min.X, b.Min.X), Y: math.Min(a.Min.Y, b.Min.Y), Z: math.Min(a.Min.Z, b.Min.Z)},
		Max:       r3.Vec{X: math.Max(a.Max.X, b.Max.X), Y: math.Max(a.Max.Y, b.Max.Y), Z: math.Max(a.Max.Z, b.Max.Z)},
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound),
	}
}

// footPlace reads a run in a prism's frame. stated says that the reading is exact, and along that the run sweeps the way
// the prism does.
type footPlace struct{ stated, along bool }

// footDisc restates the section of span, a straight run of a pipe, in prism's frame: its circle, and its levels along
// prism's sweep.
func footDisc(ctx context.Context, prism prismrecord.Payload, span sweeprecord.SpanPayload) (
	disc sectionrecord.CircleSeg, low, high float64, place footPlace, err error) {
	run := span.Prism
	if span.Arc || span.Axial || !revolveseat.ExactPrism(run) {
		return disc, 0, 0, place, nil
	}
	plate, by := prism.PlacementOperand(), run.PlacementOperand()
	relative, stated, err := prismplacement.ComposeExact(plate, by)
	if err != nil || !stated {
		return disc, 0, 0, place, err
	}
	loop, low, high, exact, err := classbgeom.ReexpressAxialBoreTool(ctx, run.Profile.Outer, relative, plate, by)
	if err != nil || !exact || len(loop.Segments) != 1 {
		return disc, 0, 0, place, err
	}
	disc, place.stated = loop.Segments[0].(sectionrecord.CircleSeg)
	place.along = relative.Identity || relative.Map.Basis().EZ.Z > 0
	return disc, low, high, place, nil
}
