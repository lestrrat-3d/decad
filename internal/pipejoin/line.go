package pipejoin

import (
	"context"
	"errors"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedshell"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/units"
)

// Line shells body inward with a wall t mm thick, opening the face removed, where body is one prism with bent bars
// standing on its end cap, each with a free end, and removed is its start cap (agent-docs/coplanar-contact-design.md §29.7).
// ok is false where the shell is not proven to be such a record.
func Line(ctx context.Context, env topo.Env, body *topo.Body, removed []*topo.Face, t float64) (*topo.Body, bool, error) {
	p, ok := body.Payload.(Payload)
	if !ok || p.Bore != nil || p.Wall != 0 || len(p.Prisms) != 1 || len(removed) != 1 || !(t > 0) {
		return nil, false, nil
	}
	for _, bar := range p.Bars() {
		end := bar.footEnd()
		if bar.Feet[end] != (Foot{Prism: 0, Cap: 1}) || bar.Feet[1-end].Prism >= 0 {
			return nil, false, nil
		}
		if _, ok := bar.cavity(t); !ok {
			return nil, false, nil
		}
	}
	// The prism's faces are the body's first ones, in the prism's own order (Build).
	prism, err := prismrecord.Build(ctx, env, p.Prisms[0], freeform.NewFreeformWork())
	if err != nil {
		return nil, false, err
	}
	at := slices.Index(topobuild.Faces(prism), topobuild.FacesByRole(prism)[Caps[0]])
	if at < 0 || topobuild.Faces(body)[at] != removed[0] {
		return nil, false, nil
	}
	p, _ = recordOf(body)
	p.Wall = t
	out, err := buildLined(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return out, err == nil, err
}

// footEnd is the bar's first end that stands on a prism.
func (b Bar) footEnd() int {
	if b.Feet[0].Prism >= 0 {
		return 0
	}
	return 1
}

// cavity is the cavity's run through the bar: the bar's own path with a circle t smaller, ending t short of the free end.
// ok is false where the radius or the end's level is no exact float, or the free end's run is not a straight one longer
// than t.
func (b Bar) cavity(t float64) (sweeprecord.Payload, bool) {
	pipe := b.Pipe
	profile := pipe.Prism.Profile
	if len(profile.Outer.Segments) != 1 || len(profile.Holes) != 0 {
		return pipe, false
	}
	circle, round := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !round || circle.Radius.Unit() != units.Millimeter {
		return pipe, false
	}
	less := func(a, b float64) (float64, bool) {
		x, y := proofarith.FloatRat(a), proofarith.FloatRat(b)
		if x == nil || y == nil {
			return 0, false
		}
		return new(big.Rat).Sub(x, y).Float64()
	}
	radius, ok := less(circle.Radius.Mag(), t)
	if !ok || !(radius > 0) {
		return pipe, false
	}
	circle.Radius = units.Millimeters(radius)
	profile.Outer = sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}}
	pipe.Prism.Profile, pipe.Prism.Walks, pipe.Revolve.Profile = profile, nil, profile
	pipe.Spans = slices.Clone(pipe.Spans)
	for i := range pipe.Spans {
		pipe.Spans[i].Prism.Profile, pipe.Spans[i].Prism.Walks = profile, nil
		pipe.Spans[i].Revolve.Profile = profile
	}
	free := 1 - b.footEnd()
	span := &pipe.Spans[free*(len(pipe.Spans)-1)]
	if span.Arc || span.Axial {
		return pipe, false
	}
	run := &span.Prism
	if free == 0 {
		run.Z0, ok = less(run.Z0, -t)
		run.Z0Denoted = prismplacement.LevelDenotation{}
	} else {
		run.Z1, ok = less(run.Z1, t)
		run.Z1Denoted = prismplacement.LevelDenotation{}
	}
	return pipe, ok && run.Z0 < run.Z1
}

// Lining is the parts that a lined record is built from.
type Lining struct {
	// Host is the shell of the prism with a short round post on each bar's foot, which has the wall's rounded corner
	// inside the prism's cap.
	Host *topo.Body
	// Bars are the record's bars, in their order (Payload.Bars).
	Bars []LinedBar
}

// LinedBar is one bar of a lining. Post are the faces of the host that the runs take the place of, and Discs the face of
// each run at the foot, which the result does not have.
type LinedBar struct {
	Post map[*topo.Face]bool
	// Runs are the bar, and the cavity's run through it, whose faces turn over.
	Runs  [2]*topo.Body
	Discs [2]*topo.Face
	// Radius is the bar's, in millimetres.
	Radius float64
	// posts are the post and the cavity inside it, as solids.
	posts [2]prismrecord.Payload
}

// OnPost reports that face, one of the host's, is on a post.
func (l Lining) OnPost(face *topo.Face) bool {
	return slices.ContainsFunc(l.Bars, func(bar LinedBar) bool { return bar.Post[face] })
}

// Lining builds a lined record's parts under one producer.
func (p Payload) Lining(ctx context.Context, env topo.Env) (Lining, error) {
	var out Lining
	prism, t := p.Prisms[0], p.Wall
	for _, bar := range p.Bars() {
		lined, err := bar.line(ctx, env, prism, t)
		if err != nil {
			return out, err
		}
		out.Bars = append(out.Bars, lined)
	}
	exposed, upper := []momentinput.Profile{prism.Profile}, stackedrecord.Slab{Z0: prism.Z1, Z1: out.Bars[0].posts[0].Z1}
	for _, bar := range out.Bars {
		post := bar.posts[0].Profile
		var err error
		if exposed, err = stackedrecord.UnionExposed(ctx, exposed[0], post); err != nil {
			return out, err
		}
		upper.Regions = append(upper.Regions, post)
	}
	sp := stackedrecord.Payload{Frame: prism.Frame, Xform: prism.Xform,
		Interfaces: []stackedrecord.Interface{{LowerExposed: exposed}},
		Slabs:      []stackedrecord.Slab{{Regions: []momentinput.Profile{prism.Profile}, Z0: prism.Z0, Z1: prism.Z1}, upper}}
	// The feet are strictly inside the prism's section and apart, and Bosses proves it again with room for the wall.
	view, err := breprecord.OfBuiltStacked(sp)
	if err != nil {
		return out, err
	}
	host, matched, err := stackedshell.Bosses(ctx, env, sp, view,
		stackedshell.Call{Inward: true, Removed: 1, CapStart: true, T: t})
	if err != nil || !matched {
		return out, errors.Join(err, fmt.Errorf("%w: the prism of a lined pipe has no shell", decaderr.ErrUnsupported))
	}
	out.Host = host
	return out, out.findPosts(prism.Z1)
}

// line builds the runs of one bar and the post that holds its place on prism.
func (b Bar) line(ctx context.Context, env topo.Env, prism prismrecord.Payload, t float64) (LinedBar, error) {
	out, end := LinedBar{Post: make(map[*topo.Face]bool)}, b.footEnd()
	cavity, ok := b.cavity(t)
	if !ok {
		return out, fmt.Errorf("%w: a lined pipe has no exact cavity", decaderr.ErrUnsupported)
	}
	disc, _, _, place, err := footDisc(ctx, prism, b.Pipe.Spans[end*(len(b.Pipe.Spans)-1)])
	if err != nil || !place.stated {
		return out, errors.Join(err, fmt.Errorf("%w: a lined pipe has no exact foot", decaderr.ErrUnsupported))
	}
	post := func(radius, height float64) prismrecord.Payload {
		circle := disc
		circle.Radius = units.Millimeters(radius)
		solid := prism
		solid.Profile = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}}}
		solid.Walks = nil
		solid.Z0, solid.Z1, solid.Z0Denoted, solid.Z1Denoted = prism.Z1, prism.Z1+height, prism.Z1Denoted, prismplacement.LevelDenotation{}
		return solid
	}
	out.Radius = disc.Radius.Mag()
	// The post stands 2t high, so that its cavity rises t above the prism.
	out.posts = [2]prismrecord.Payload{post(out.Radius, 2*t), post(out.Radius-t, t)}
	for i, pipe := range [2]sweeprecord.Payload{b.Pipe, cavity} {
		if out.Runs[i], err = pipe.Placed(ctx, env, prism.Xform); err != nil {
			return out, err
		}
		disc := topobuild.FacesByRole(out.Runs[i])[Caps[end]]
		if disc == nil || len(disc.Loops) != 1 || len(disc.Loops[0].CoEdges) != 1 {
			return out, fmt.Errorf("%w: a lined pipe's run has no disc at its foot", decaderr.ErrUnsupported)
		}
		out.Discs[i] = disc
	}
	return out, nil
}

// findPosts gives each bar the host's faces above the cap at level that lie about the bar's foot. They are circular walls
// and discs, so the centre of the circle names the bar.
func (l Lining) findPosts(level float64) error {
	record, ok := l.Host.Payload.(breprecord.Payload)
	if !ok {
		return fmt.Errorf("%w: the shell of a lined pipe's prism has no record", decaderr.ErrUnsupported)
	}
	roles := topobuild.FacesByRole(l.Host)
	for _, face := range record.Faces {
		curve := face.Wall
		if curve == nil && face.Z0 > level && face.Region != nil && len(face.Region.Outer.Segments) == 1 {
			curve = face.Region.Outer.Segments[0]
		}
		if face.Z0 < level || curve == nil && face.Z0 == level {
			continue
		}
		circle, _ := curve.(sectionrecord.CircleSeg)
		at := slices.IndexFunc(l.Bars, func(bar LinedBar) bool {
			foot, round := bar.posts[0].Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
			return round && circle.Radius.Mag() > 0 && foot.Center == circle.Center
		})
		if at < 0 || roles[face.Role] == nil {
			return fmt.Errorf("%w: a lined pipe's post has no face for a record", decaderr.ErrUnsupported)
		}
		l.Bars[at].Post[roles[face.Role]] = true
	}
	return nil
}

// buildLined makes the shelled body: each of the host's posts gives way to its bar's own wall and, inside it, to the
// turned wall of the cavity's run through the bar.
func buildLined(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	of, err := p.Lining(ctx, env)
	if err != nil {
		return nil, err
	}
	body := of.Host
	solid := func(record prismrecord.Payload) (*topo.Body, error) {
		return prismrecord.Build(ctx, env, record, freeform.NewFreeformWork())
	}
	prism, err := solid(p.Prisms[0])
	if err != nil {
		return nil, err
	}
	bounds := prism.Bounds
	var less, more []*topo.Body
	for i, bar := range p.Bars() {
		lined := of.Bars[i]
		cavity := "cavity "
		if i > 0 {
			cavity = fmt.Sprintf("cavity(%d) ", i)
		}
		if err := graft(env, body, lined, bar.Names, cavity); err != nil {
			return nil, err
		}
		post, err := solid(lined.posts[0])
		if err != nil {
			return nil, err
		}
		hollow, err := solid(lined.posts[1])
		if err != nil {
			return nil, err
		}
		less, more = append(less, post, lined.Runs[1]), append(more, hollow, lined.Runs[0])
		bounds = around(bounds, lined.Runs[0].Bounds)
	}
	if err := revolvebore.Combine(body, less, more); err != nil {
		return nil, err
	}
	body.Bounds = bounds
	if !closed(body) {
		return nil, fmt.Errorf("%w: the boundary of a lined pipe is not closed", decaderr.ErrUnsupported)
	}
	body.Payload = p
	return body, nil
}

// closed reports that every edge of body is walked twice.
func closed(body *topo.Body) bool {
	walks := make(map[*topo.Edge]int)
	for _, face := range topobuild.Faces(body) {
		for _, loop := range face.Loops {
			for _, use := range loop.CoEdges {
				walks[use.Edge]++
			}
		}
	}
	for _, count := range walks {
		if count != 2 {
			return false
		}
	}
	return len(walks) != 0
}

// graft replaces a bar's post on body, the host of a lining, by the bar's runs. Each run leaves its disc at the foot, and
// its wall there takes the edge that the post's wall had. The cavity's faces turn over, and cavity starts their names.
func graft(env topo.Env, body *topo.Body, of LinedBar, names map[string]Names, cavity string) error {
	// The two edges between the post and the rest: the longer one is the pipe's, and the other the cavity's.
	type rim struct {
		edge    *topo.Edge
		forward bool
	}
	var rims []rim
	for face := range of.Post {
		for _, loop := range face.Loops {
			for _, use := range loop.CoEdges {
				if slices.ContainsFunc(use.Edge.Faces, func(f *topo.Face) bool { return !of.Post[f] }) {
					rims = append(rims, rim{use.Edge, use.Forward})
				}
			}
		}
	}
	if len(rims) != 2 || rims[0].edge.Length == rims[1].edge.Length {
		return fmt.Errorf("%w: a lined pipe's post does not stand on two circles", decaderr.ErrUnsupported)
	}
	if rims[0].edge.Length < rims[1].edge.Length {
		rims[0], rims[1] = rims[1], rims[0]
	}
	shell := body.Lumps[0].Shells[0]
	shell.Faces = slices.DeleteFunc(shell.Faces, func(f *topo.Face) bool { return of.Post[f] })
	for i, run := range of.Runs {
		disc, turned := of.Discs[i], i == 1
		old := disc.Loops[0].CoEdges[0].Edge
		if turned {
			for _, edge := range topobuild.Edges(run) {
				edge.Convex = !edge.Convex && !edge.Tangent
			}
		}
		for role, face := range topobuild.FacesByRole(run) {
			if face == disc {
				continue
			}
			from := names[role]
			if turned {
				stitchrecord.ReverseFaceOrientation(face)
				from = Names{Origins: []provenance.Ref{{Producer: env.Ref, Role: cavity + role}}}
			}
			face.Origins, face.Upstream = slices.Clone(from.Origins), slices.Clone(from.Upstream)
			for _, loop := range face.Loops {
				for k, use := range loop.CoEdges {
					if use.Edge != old {
						continue
					}
					edge := rims[i].edge
					loop.CoEdges[k] = topo.CoEdge{Edge: edge, Forward: rims[i].forward}
					at := slices.IndexFunc(edge.Faces, func(f *topo.Face) bool { return of.Post[f] })
					if at < 0 {
						return fmt.Errorf("%w: a lined pipe's rim is taken twice", decaderr.ErrUnsupported)
					}
					edge.Faces[at] = face
				}
			}
		}
		for _, face := range topobuild.Faces(run) {
			if face != disc {
				face.Body = body
				shell.Faces = append(shell.Faces, face)
			}
		}
	}
	return nil
}
