package revolveinset

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Bored is the record of a turned part between two flat ends with straight holes from end to end
// (agent-docs/coplanar-contact-design.md §29.8). Walls names the holes' walls: Walls[i][s] those of segment s of post i.
type Bored struct {
	revolveseat.Bored
	Walls [][]Names
}

// Common builds the common part of a full Revolve and a straight prism with holes along its axis, where at least one hole
// runs through the Revolve. ok is false where the result is not proven to be such a record; another route must then answer.
func Common(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	in, ok, err := revolveseat.CommonBored(ctx, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	plate := a
	if _, turned := a.Payload.(revolveplan.Payload); turned {
		plate = b
	}
	p, faces := Bored{Bored: in, Walls: make([][]Names, len(in.Posts))}, topobuild.FacesByRole(plate)
	for i, post := range in.Posts {
		n := len(post.Profile.Outer.Segments)
		p.Walls[i] = make([]Names, n)
		for s := range n { // a post walks its hole's loop backwards
			wall := faces[fmt.Sprintf("side(%d,%d)", in.Loops[i]+1, n-1-s)]
			if wall == nil {
				return nil, false, nil
			}
			p.Walls[i][s] = namesOf(wall)
		}
	}
	body, err := BuildBored(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// Transform returns the placement all parts share.
func (p Bored) Transform() r3.Transform { return p.Turned.Xform }

// Placed rebuilds the body under a rigid placement, which carries the admission's facts over as for Payload.
func (p Bored) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Turned.Xform, p.Tool.Xform, p.Plate.Xform = composed, composed, composed
	p.Posts = slices.Clone(p.Posts)
	for i := range p.Posts {
		p.Posts[i].Xform = composed
	}
	return BuildBored(ctx, env, p)
}

// Parts builds the turned part, its two ends and each hole's body under one producer.
func (p Bored) Parts(ctx context.Context, env topo.Env) (*topo.Body, [2]*topo.Face, []Hole, error) {
	var ends [2]*topo.Face
	turned, err := revolveplan.Build(ctx, env, p.Turned, freeform.NewFreeformWork())
	if err != nil {
		return nil, ends, nil, err
	}
	faces := topobuild.FacesByRole(turned)
	for c := range ends {
		ends[c] = faces[fmt.Sprintf("side(0,%d)", p.Ends[c])]
		if ends[c] == nil || len(ends[c].Loops) != 1 {
			return nil, ends, nil, fmt.Errorf("%w: a turned part ends in one disc on each side", decaderr.ErrUnsupported)
		}
	}
	if len(turned.Lumps) != 1 || len(turned.Lumps[0].Shells) != 1 {
		return nil, ends, nil, fmt.Errorf("%w: a turned part with holes needs one shell", decaderr.ErrUnsupported)
	}
	holes := make([]Hole, len(p.Posts))
	for i, post := range p.Posts {
		if holes[i].Body, err = prismrecord.Build(ctx, env, post, freeform.NewFreeformWork()); err != nil {
			return nil, ends, nil, err
		}
		roles := topobuild.FacesByRole(holes[i].Body)
		for c, role := range caps {
			if holes[i].Discs[c], holes[i].At[c] = roles[role], c; roles[role] == nil || len(roles[role].Loops) != 1 {
				return nil, ends, nil, fmt.Errorf("%w: a straight hole opens each end once", decaderr.ErrUnsupported)
			}
		}
		// A prism's start cap walks its rim as the wall does. Turned round, the rim opposes the wall, as openCaps expects.
		rim := holes[i].Discs[0].Loops[0]
		rim.CoEdges = topobuild.LoftLoopCoedges(rim.CoEdges, true)
	}
	return turned, ends, holes, nil
}

// BuildBored makes the turned part's body with the holes' walls in place of their discs.
func BuildBored(ctx context.Context, env topo.Env, p Bored) (*topo.Body, error) {
	body, ends, holes, err := p.Parts(ctx, env)
	if err != nil {
		return nil, err
	}
	for i, h := range holes {
		roles := topobuild.FacesByRole(h.Body)
		for s, names := range p.Walls[i] {
			wall := roles[fmt.Sprintf("side(0,%d)", s)]
			if wall == nil {
				return nil, fmt.Errorf("%w: a straight hole has no such wall", decaderr.ErrUnsupported)
			}
			wall.Origins, wall.Upstream = slices.Clone(names.Origins), slices.Clone(names.Upstream)
		}
	}
	// The faces carry the operands' names alone, as a faceted Boolean's do.
	own := func(r provenance.Ref) bool { return r.Producer == env.Ref }
	for _, face := range topobuild.Faces(body) {
		face.Origins = slices.DeleteFunc(slices.Clone(face.Origins), own)
	}
	covers := slices.Clone(ends[:])
	sewn, err := openCaps(env, body, covers, holes)
	if err != nil {
		return nil, err
	}
	for c, face := range covers {
		face.Origins, face.Upstream = ends[c].Origins, ends[c].Upstream
	}
	if err := sew(ctx, env.Alloc, body, holes, sewn); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}
