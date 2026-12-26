package revolveinset

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Across is a Boolean of a box and a full Revolve that enters or leaves it through a side wall. A box is a prism along each
// of its three axes, so it is read as the prism along one of the two that are not its own sweep
// (agent-docs/coplanar-contact-design.md §29.6 "A box read across its sweep"). Cut of the box and Union give Cut's answers.
// Intersect, and Cut of the box from the Revolve, give a Revolve where the box holds the Revolve's part between two faces.
func Across(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	box, tool := a, b
	if _, turned := a.Payload.(revolveplan.Payload); turned {
		box, tool = b, a
	}
	if _, turned := tool.Payload.(revolveplan.Payload); !turned {
		return nil, false, nil
	}
	for turn := range 2 {
		p, ok := acrossSweep(box, turn)
		if !ok {
			break // it is no box
		}
		var body *topo.Body
		var err error
		switch {
		case op == meshbool.OpUnion:
			p.Inset, ok, err = p.AddBoss(ctx, tool, p.origins)
			body, ok, err = p.built(ctx, env, ok, err)
		case op == meshbool.OpCut && box == a:
			p.Inset, ok, err = p.AddVoid(ctx, tool, p.origins)
			body, ok, err = p.built(ctx, env, ok, err)
		default:
			read := &topo.Body{Solid: box.Solid, Kind: box.Kind, Payload: p.Prism}
			if box == a {
				body, ok, err = p.turnedPart(ctx, op, env, read, tool)
			} else {
				body, ok, err = p.turnedPart(ctx, op, env, tool, read)
			}
		}
		if err != nil || ok {
			return body, ok, err
		}
	}
	return nil, false, ctx.Err()
}

// turnedPart builds the part of a Revolve that lies inside p's prism, or outside it, as a Revolve of its own. One of a and b
// is p's prism. An empty result is a miss: the mesh path refuses it.
func (p Payload) turnedPart(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	part, ok, empty, err := revolveseat.SectionNamed(ctx, op, a, b, p.origins)
	if err != nil || !ok || empty {
		return nil, false, err
	}
	body, err := revolveplan.Build(ctx, env, part, freeform.NewFreeformWork())
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// acrossSweep reads box as the record of the same box swept along its section's U, or its V where turn is 1. Both frames
// have the same origin and the same three axes, and every number of the new section and levels is one of the old ones. Each
// face keeps the names it had. ok is false where box is no exact box.
func acrossSweep(box *topo.Body, turn int) (Payload, bool) {
	pp, ok := box.Payload.(prismrecord.Payload)
	if !ok || !revolveseat.ExactPrism(pp) {
		return Payload{}, false
	}
	rect, ok := momentinput.AxisRectangle(pp.Profile)
	if !ok {
		return Payload{}, false
	}
	axes := [3]r3.Vec{pp.Frame.U(), pp.Frame.V(), pp.Frame.N()}
	// Axis k of the new frame is axis from(k) of the old one.
	from := func(k int) int { return (k + 1 + turn) % 3 }
	frame, err := r3.NewFrame(pp.Frame.Origin(), axes[from(0)], axes[from(1)])
	if err != nil {
		return Payload{}, false
	}
	size, ok := pp.ExactBoxInFrame(frame)
	if !ok {
		return Payload{}, false
	}
	// was holds the role of the old face at the low and the high end of each old axis.
	was := [3][2]string{2: caps}
	for i, seg := range pp.Profile.Outer.Segments {
		line, _ := seg.(sectionrecord.LineSeg) // AxisRectangle takes no other kind
		axis, high := 0, line.Start.U == rect.U1
		if line.Start.U != line.End.U {
			axis, high = 1, line.Start.V == rect.V1
		}
		end := 0
		if high {
			end = 1
		}
		was[axis][end] = fmt.Sprintf("side(0,%d)", i)
	}
	old, ok := recordOf(box, nil) // a prism, so no tool is read
	if !ok {
		return Payload{}, false
	}
	turned := prismrecord.Payload{Profile: prismplacement.BoxProfile(size), Frame: frame, Xform: pp.Xform, Z0: size.Lo[2], Z1: size.Hi[2]}
	out := Payload{Prism: turned, Names: make(map[string]Names, len(old.Names))}
	// BoxProfile walks the low V wall, the high U wall, the high V wall and the low U wall.
	for role, at := range map[string][2]int{"side(0,0)": {1, 0}, "side(0,1)": {0, 1}, "side(0,2)": {1, 1}, "side(0,3)": {0, 0},
		caps[0]: {2, 0}, caps[1]: {2, 1}} {
		if out.Names[role], ok = old.Names[was[from(at[0])][at[1]]]; !ok {
			return Payload{}, false
		}
	}
	return out, true
}
