// Package revolveinset builds a straight prism less turned holes along its sweep
// (agent-docs/coplanar-contact-design.md §29.6).
package revolveinset

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Payload is the record of a prism with turned holes. Names are those of the faces the prism's walls and caps come from,
// by their role in the prism.
type Payload struct {
	revolveseat.Inset
	Names map[string]Names
	// built holds the bodies of the first Voids as an earlier Build made them, for a later Build to copy. Nothing writes to
	// them again.
	built []*topo.Body
}

// Names are one face's provenance.
type Names struct{ Origins, Upstream []provenance.Ref }

func namesOf(face *topo.Face) Names {
	return Names{Origins: slices.Clone(face.Origins), Upstream: slices.Clone(face.Upstream)}
}

// caps are the roles of a prism's caps in the order of revolveseat.Void.Discs.
var caps = [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}

// Transform returns the placement all parts share.
func (p Payload) Transform() r3.Transform { return p.Prism.Xform }

// Placed rebuilds the body under a rigid placement. The admission's facts are about the parts beside each other in
// their common coordinates, which the placement carries over unchanged.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Prism.Xform, p.Voids, p.built = composed, slices.Clone(p.Voids), nil
	for i := range p.Voids {
		p.Voids[i].Turned.Xform, p.Voids[i].Tool.Xform = composed, composed
	}
	return Build(ctx, env, p)
}

// Hole is one turned hole's own body with the discs it shares with the prism's caps.
type Hole struct {
	Body  *topo.Body
	Discs [2]*topo.Face
}

// Parts returns the prism and each hole's body, which other bodies share: a caller only reads the holes.
func (p Payload) Parts(ctx context.Context, env topo.Env) (*topo.Body, []Hole, error) {
	prism, err := prismrecord.Build(ctx, env, p.Prism, freeform.NewFreeformWork())
	if err != nil {
		return nil, nil, err
	}
	if len(prism.Lumps) != 1 || len(prism.Lumps[0].Shells) != 1 {
		return nil, nil, fmt.Errorf("%w: a prism with turned holes needs one shell", decaderr.ErrUnsupported)
	}
	holes := make([]Hole, len(p.Voids))
	for i, v := range p.Voids {
		if i < len(p.built) {
			holes[i].Body = p.built[i]
		} else if holes[i].Body, err = revolveplan.Build(ctx, env, v.Turned, freeform.NewFreeformWork()); err != nil {
			return nil, nil, err
		}
		faces := topobuild.FacesByRole(holes[i].Body)
		for c, seg := range v.Discs {
			if seg < 0 {
				continue
			}
			disc := faces[fmt.Sprintf("side(0,%d)", seg)]
			if disc == nil || len(disc.Loops) != 1 {
				return nil, nil, fmt.Errorf("%w: a turned hole opens a cap in one disc", decaderr.ErrUnsupported)
			}
			holes[i].Discs[c] = disc
		}
	}
	return prism, holes, nil
}

// Build makes the prism's body with the holes' faces in place of their discs. A disc's rim becomes a hole of the cap,
// shared with the turned face that leaves it.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	body, holes, err := p.Parts(ctx, env)
	if err != nil {
		return nil, err
	}
	p.built = make([]*topo.Body, len(holes))
	for i, h := range holes {
		p.built[i] = h.Body
		holes[i] = h.copied(env.Alloc)
	}
	faces := topobuild.FacesByRole(body)
	covers := [2]*topo.Face{faces[caps[0]], faces[caps[1]]}
	sewn, err := openCaps(env, body, &covers, holes)
	if err != nil {
		return nil, err
	}
	faces[caps[0]], faces[caps[1]] = covers[0], covers[1]
	for role, face := range faces {
		names := p.Names[role]
		face.Origins, face.Upstream = slices.Clone(names.Origins), slices.Clone(names.Upstream)
	}
	if err := sew(ctx, body, holes, sewn); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}

// openCaps takes the holes' discs out of the flat faces covers of body, whose one shell holds them. An opened face is
// replaced, in body and in covers, by a new one with the discs' rims as holes. It returns the edges of those rims.
func openCaps(env topo.Env, body *topo.Body, covers *[2]*topo.Face, holes []Hole) (map[*topo.Edge]struct{}, error) {
	sewn := make(map[*topo.Edge]struct{})
	shell := body.Lumps[0].Shells[0]
	for c, old := range covers {
		if old == nil {
			return nil, fmt.Errorf("%w: a body with holes has no such cap", decaderr.ErrUnsupported)
		}
		if !slices.ContainsFunc(holes, func(h Hole) bool { return h.Discs[c] != nil }) {
			continue
		}
		var discs []*topo.Face
		for _, h := range holes {
			disc := h.Discs[c]
			if disc == nil {
				continue
			}
			discs = append(discs, disc)
			for _, use := range disc.Loops[0].CoEdges {
				sewn[use.Edge] = struct{}{} // convex in the hole's body, and convex between the cap and the wall
			}
		}
		cover := topobuild.OpenFace(env.Alloc, body, old, discs, true)
		shell.Faces[slices.Index(shell.Faces, old)] = cover
		covers[c] = cover
	}
	return sewn, nil
}

// sew adds the holes' other faces to body, whose caps openCaps has opened, and takes the holes out of its measurements.
func sew(ctx context.Context, body *topo.Body, holes []Hole, sewn map[*topo.Edge]struct{}) error {
	shell := body.Lumps[0].Shells[0]
	// Seen from the body, each wall of a hole faces the other way and each edge between two of them bends the other way.
	for _, h := range holes {
		for _, edge := range topobuild.Edges(h.Body) {
			if _, seam := sewn[edge]; !seam {
				edge.Convex = !edge.Convex
			}
		}
		for _, face := range topobuild.Faces(h.Body) {
			if face == h.Discs[0] || face == h.Discs[1] {
				continue
			}
			stitchrecord.ReverseFaceOrientation(face)
			face.Body = body
			// The faces carry the operands' names alone, as a faceted Boolean's do, so either shape of the result has the same.
			face.Origins = slices.DeleteFunc(slices.Clone(face.Origins),
				func(r provenance.Ref) bool { return r.Producer == h.Body.Origin.Producer })
			shell.Faces = append(shell.Faces, face)
		}
	}
	if err := compositesweep.AuditBoundary(ctx, body, sewn); err != nil {
		return err
	}
	for _, edge := range topobuild.Edges(body) {
		if len(edge.Faces) != 2 {
			return fmt.Errorf("%w: the boundary of a body with holes is not closed", decaderr.ErrUnsupported)
		}
	}
	parts := make([]*topo.Body, len(holes))
	for i, h := range holes {
		parts[i] = h.Body
	}
	return revolvebore.Subtract(body, parts...)
}
