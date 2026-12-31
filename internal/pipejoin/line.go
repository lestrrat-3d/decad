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

// Line shells body inward with a wall t mm thick, opening the face removed, where body is one prism with one bent bar
// standing on its end cap and removed is its start cap (agent-docs/coplanar-contact-design.md §29.7). ok is false where
// the shell is not proven to be such a record.
func Line(ctx context.Context, env topo.Env, body *topo.Body, removed []*topo.Face, t float64) (*topo.Body, bool, error) {
	p, ok := body.Payload.(Payload)
	if !ok || p.Bore != nil || p.Wall != 0 || len(p.Prisms) != 1 || len(removed) != 1 || !(t > 0) {
		return nil, false, nil
	}
	end := slices.IndexFunc(p.Feet[:], func(f Foot) bool { return f == Foot{Prism: 0, Cap: 1} })
	if end < 0 || p.Feet[1-end].Prism >= 0 {
		return nil, false, nil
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
	if _, ok := p.bore(t); !ok {
		return nil, false, nil
	}
	p.Prisms, p.Pipe.Spans, p.Wall = slices.Clone(p.Prisms), slices.Clone(p.Pipe.Spans), t
	out, err := buildLined(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return out, err == nil, err
}

// footEnd is the pipe's end that stands on the prism.
func (p Payload) footEnd() int {
	if p.Feet[0].Prism >= 0 {
		return 0
	}
	return 1
}

// bore is the cavity's run through the pipe: the pipe's own path with a circle t smaller, ending t short of the free end.
// ok is false where the radius or the end's level is no exact float, or the free end's run is not a straight one longer
// than t.
func (p Payload) bore(t float64) (Payload, bool) {
	profile := p.Pipe.Prism.Profile
	if len(profile.Outer.Segments) != 1 || len(profile.Holes) != 0 {
		return p, false
	}
	circle, round := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !round || circle.Radius.Unit() != units.Millimeter {
		return p, false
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
		return p, false
	}
	circle.Radius = units.Millimeters(radius)
	profile.Outer = sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}}
	pipe := p.Pipe
	pipe.Prism.Profile, pipe.Prism.Walks, pipe.Revolve.Profile = profile, nil, profile
	pipe.Spans = slices.Clone(pipe.Spans)
	for i := range pipe.Spans {
		pipe.Spans[i].Prism.Profile, pipe.Spans[i].Prism.Walks = profile, nil
		pipe.Spans[i].Revolve.Profile = profile
	}
	free := 1 - p.footEnd()
	span := &pipe.Spans[free*(len(pipe.Spans)-1)]
	if span.Arc || span.Axial {
		return p, false
	}
	run := &span.Prism
	if free == 0 {
		run.Z0, ok = less(run.Z0, -t)
		run.Z0Denoted = prismplacement.LevelDenotation{}
	} else {
		run.Z1, ok = less(run.Z1, t)
		run.Z1Denoted = prismplacement.LevelDenotation{}
	}
	p.Pipe = pipe
	return p, ok && run.Z0 < run.Z1
}

// Lining is the parts that a lined record is built from. Post are the faces of Host that the runs take the place of,
// and Discs the face of each run at the foot, which the result does not have.
type Lining struct {
	// Host is the shell of the prism with a short round post on the pipe's foot, which has the wall's rounded corner
	// inside the prism's cap.
	Host *topo.Body
	Post map[*topo.Face]bool
	// Runs are the pipe, and the cavity's run through it, whose faces turn over.
	Runs  [2]*topo.Body
	Discs [2]*topo.Face
	// Radius is the pipe's, in millimetres.
	Radius float64
	// posts are the post and the cavity inside it, as solids.
	posts [2]prismrecord.Payload
}

// Lining builds a lined record's parts under one producer.
func (p Payload) Lining(ctx context.Context, env topo.Env) (Lining, error) {
	var out Lining
	prism, t, end := p.Prisms[0], p.Wall, p.footEnd()
	cavity, ok := p.bore(t)
	if !ok {
		return out, fmt.Errorf("%w: a lined pipe has no exact cavity", decaderr.ErrUnsupported)
	}
	foot := p.Pipe.Spans[end*(len(p.Pipe.Spans)-1)]
	disc, _, _, place, err := footDisc(ctx, prism, foot)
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
	out.posts = [2]prismrecord.Payload{post(disc.Radius.Mag(), 2*t), post(disc.Radius.Mag()-t, t)}
	outer := out.posts[0]
	exposed, err := stackedrecord.UnionExposed(ctx, prism.Profile, outer.Profile)
	if err != nil {
		return out, err
	}
	sp := stackedrecord.Payload{Frame: prism.Frame, Xform: prism.Xform,
		Interfaces: []stackedrecord.Interface{{LowerExposed: exposed}},
		Slabs: []stackedrecord.Slab{
			{Regions: []momentinput.Profile{prism.Profile}, Z0: prism.Z0, Z1: prism.Z1},
			{Regions: []momentinput.Profile{outer.Profile}, Z0: outer.Z0, Z1: outer.Z1},
		}}
	view, _, err := breprecord.OfStackedWithRoles(ctx, sp)
	if err != nil {
		return out, err
	}
	host, matched, err := stackedshell.Bosses(ctx, env, sp, view,
		stackedshell.Call{Inward: true, Removed: 1, CapStart: true, T: t})
	if err != nil || !matched {
		return out, errors.Join(err, fmt.Errorf("%w: the prism of a lined pipe has no shell", decaderr.ErrUnsupported))
	}
	record, ok := host.Payload.(breprecord.Payload)
	if !ok {
		return out, fmt.Errorf("%w: the shell of a lined pipe's prism has no record", decaderr.ErrUnsupported)
	}
	out.Host, out.Post = host, make(map[*topo.Face]bool)
	roles := topobuild.FacesByRole(host)
	for _, face := range record.Faces {
		if face.Wall != nil && face.Z0 >= prism.Z1 || face.Wall == nil && face.Z0 > prism.Z1 {
			if roles[face.Role] == nil {
				return out, fmt.Errorf("%w: a lined pipe's post has no face for a record", decaderr.ErrUnsupported)
			}
			out.Post[roles[face.Role]] = true
		}
	}
	for i, pipe := range [2]sweeprecord.Payload{p.Pipe, cavity.Pipe} {
		if out.Runs[i], err = pipe.Placed(ctx, env, p.Transform()); err != nil {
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

// buildLined makes the shelled body: the host's post gives way to the pipe's own wall and, inside it, to the turned wall
// of the cavity's run through the pipe.
func buildLined(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	of, err := p.Lining(ctx, env)
	if err != nil {
		return nil, err
	}
	body := of.Host
	if err := graft(env, body, of, p.PipeNames); err != nil {
		return nil, err
	}
	solids := make([]*topo.Body, 0, 3)
	for _, record := range []prismrecord.Payload{of.posts[0], of.posts[1], p.Prisms[0]} {
		built, err := prismrecord.Build(ctx, env, record, freeform.NewFreeformWork())
		if err != nil {
			return nil, err
		}
		solids = append(solids, built)
	}
	if err := revolvebore.Combine(body, []*topo.Body{solids[0], of.Runs[1]}, []*topo.Body{solids[1], of.Runs[0]}); err != nil {
		return nil, err
	}
	body.Bounds = around(solids[2].Bounds, of.Runs[0].Bounds)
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

// graft replaces the post on body, the host of a lining, by the lining's runs. Each run leaves its disc at the foot, and
// its wall there takes the edge that the post's wall had. The cavity's faces turn over.
func graft(env topo.Env, body *topo.Body, of Lining, names map[string]Names) error {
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
				from = Names{Origins: []provenance.Ref{{Producer: env.Ref, Role: "cavity " + role}}}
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
