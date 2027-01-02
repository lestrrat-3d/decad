// Package conedprism states a straight prism whose ends coaxial cones cut as exact faces: the corners a cone takes off a
// hexagon or any other outline, and a countersink that runs out over a side (agent-docs/coned-prism-design.md).
package conedprism

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/chamferarea"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// iv is an outward-rounded float interval.
type iv = intervaljet.Interval

// names are what a face of the result takes from the operand's face it lies in.
type names struct{ origins, upstream []provenance.Ref }

func namesOf(f *topo.Face) names { return names{origins: f.Origins, upstream: f.Upstream} }

// Tool is the turned solid that one cone was cut with, and its faces as the cut took them.
type Tool struct {
	Turned revolveplan.Payload
	faces  []names
	// cone is the surface of the cut's face, in the world.
	cone wall
}

// wall is the cone of a tool as its face states it.
type wall struct {
	surface  surfacegeom.Cone
	reversed bool
	normal   *topo.NormalRef
}

// Payload is a straight prism less the tools of its cones, in the order they were cut. Of and Moved prove that each of
// them is in the class.
type Payload struct {
	Prism prismrecord.Payload
	Tools []Tool
	// Joins are the round solids joined to its ends afterward.
	Joins []Join
	// prism names the prism's faces.
	prism []names
	// proven is the layout that Of or Moved proved, which the mesh reads.
	proven *Layout
	// exact states the area to the last place, or is nil where the record is outside the class of internal/chamferarea.
	exact *facetedrecord.ChamferAreaRecord
}

// RecordsBoolean marks the record as the exact result of a Boolean over the operands its producer names.
func (Payload) RecordsBoolean() {}

// Layout is the faces, corners and edges that Build stated.
func (p Payload) Layout() *Layout { return p.proven }

// Transform returns the prism's accumulated placement.
func (p Payload) Transform() r3.Transform { return p.Prism.Xform }

// Placed refuses: the public body is moved by Moved, or reads its second shape for a placement.
func (p Payload) Placed(context.Context, topo.Env, r3.Transform) (*topo.Body, error) {
	return nil, fmt.Errorf(`%w: a prism with coned ends is placed by its own record`, decaderr.ErrUnsupported)
}

// errMiss is the refusal of a pair outside the class.
var errMiss = fmt.Errorf(`%w: not a straight prism whose ends a coaxial cone cuts`, decaderr.ErrUnsupported)

// Of reads the record of cutting tool from target: a straight prism of whole lines and round holes, or one with such cones
// already, and a full turn whose one slanted wall crosses an end of it. ok is false for any other pair, and for a cone that
// stays inside every side, which other exact routes state.
func Of(target, tool *topo.Body) (Payload, bool) {
	turned, ok := tool.Payload.(revolveplan.Payload)
	if !ok || !oneShell(tool) {
		return Payload{}, false
	}
	var p Payload
	switch held := target.Payload.(type) {
	case Payload:
		if len(held.Joins) > 0 { // the tool could take a part of a joined solid beyond the end
			return Payload{}, false
		}
		p = Payload{Prism: held.Prism, Tools: slices.Clip(held.Tools), prism: held.prism}
		if held.exact != nil {
			p.exact, _ = chamferarea.Next(held.exact, nil, turned)
		}
	case prismrecord.Payload:
		if !oneShell(target) || !straight(held) {
			return Payload{}, false
		}
		p.Prism = held
		for _, f := range topobuild.Faces(target) {
			p.prism = append(p.prism, namesOf(f))
		}
	default:
		return Payload{}, false
	}
	next := Tool{Turned: turned}
	for _, f := range topobuild.Faces(tool) {
		next.faces = append(next.faces, namesOf(f))
	}
	p.Tools = append(p.Tools, next)
	l, ok := p.layout()
	if !ok || !l.meetsSide() {
		return Payload{}, false
	}
	p.proven = l
	return p, p.readCone(topobuild.Faces(tool), len(p.Tools)-1)
}

func oneShell(b *topo.Body) bool {
	return b.Solid && b.Kind == topo.BodySolid && len(b.Lumps) == 1 && len(b.Lumps[0].Shells) == 1
}

// readCone takes the surface of tool i's cone from faces, those of the turned solid.
func (p *Payload) readCone(faces []*topo.Face, i int) bool {
	c := p.proven.coneOf(i)
	role := fmt.Sprintf("side(%d,%d)", c.loop, c.seg)
	for at, f := range faces {
		if !slices.ContainsFunc(f.Origins, func(o provenance.Ref) bool { return o.Role == role }) {
			continue
		}
		surface, round := f.Surface.(surfacegeom.Cone)
		if !round || at >= len(p.Tools[i].faces) {
			return false
		}
		p.Tools[i].cone = wall{surface: surface, reversed: !f.Reversed, normal: f.NormalRecord}
		p.proven.setFace(i, at)
		return true
	}
	return false
}

// Moved builds the body of p under motion, which follows the record's own placement. All operands take one shared placement,
// so the moved record denotes the image of the same local solid. ok is false for a reflection, and where the operands do not
// share their placement or the class is not proven again.
func Moved(ctx context.Context, env topo.Env, p Payload, motion r3.Transform) (*topo.Body, bool) {
	if motion != r3.Identity() {
		to, err := p.Prism.Xform.Then(motion)
		if err != nil || motion.IsReflection() {
			return nil, false
		}
		from := p.Prism.Xform
		p.Prism.Xform, p.proven, p.Tools, p.Joins = to, nil, slices.Clone(p.Tools), slices.Clone(p.Joins)
		for i := range p.Joins {
			at := &p.Joins[i].Turned.Xform
			if p.Joins[i].Straight {
				at = &p.Joins[i].Bar.Xform
			}
			if *at != from {
				return nil, false
			}
			*at = to
		}
		for i := range p.Tools {
			if p.Tools[i].Turned.Xform != from {
				return nil, false
			}
			p.Tools[i].Turned.Xform = to
		}
		l, ok := p.layout()
		if !ok {
			return nil, false
		}
		p.proven = l
		for i := range p.Tools {
			tool, err := p.Tools[i].Turned.Placed(ctx, env, to)
			if err != nil || !p.readCone(topobuild.Faces(tool), i) {
				return nil, false
			}
		}
	}
	body, err := Build(ctx, env, p)
	return body, err == nil
}
