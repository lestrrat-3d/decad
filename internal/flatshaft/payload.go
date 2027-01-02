// Package flatshaft states a turned shaft with flats cut beside its axis as exact faces (agent-docs/flat-shaft-design.md).
package flatshaft

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// iv is an outward-rounded float interval.
type iv = intervaljet.Interval

// names are what a face of the result takes from the operand's face it lies in.
type names struct{ origins, upstream []provenance.Ref }

// Tool is the prism of one flat and its faces by role.
type Tool struct {
	Prism prismrecord.Payload
	faces map[string]plane
}

// plane is a flat face of a tool.
type plane struct {
	names
	surface  surfacegeom.Plane
	reversed bool
	normal   *topo.NormalRef
	truth    *topo.TruePlane
	cap      *topo.CapRecord
	delta    float64
	hasDelta bool
}

// Payload is a turned shaft less the tools of its flats, in the order they were cut. Build proves again that each flat is
// in the class and apart from the others along the axis.
type Payload struct {
	Shaft revolveplan.Payload
	Tools []Tool
	shaft []hostFace
	// proven is the layout Build proved, which the mesh reads.
	proven *Layout
}

// hostFace is a face of the shaft as the cut took it.
type hostFace struct {
	names
	surface surfacegeom.Surface
}

// RecordsBoolean marks the record as the exact result of a Boolean over the operands its producer names.
func (Payload) RecordsBoolean() {}

// Layout is the faces, corners and edges that Build stated. It is nil for a record that no body holds.
func (p Payload) Layout() *Layout { return p.proven }

// Transform returns the shaft's accumulated placement.
func (p Payload) Transform() r3.Transform { return p.Shaft.Xform }

// Placed refuses: the public body reads its second shape for a placement.
func (p Payload) Placed(context.Context, topo.Env, r3.Transform) (*topo.Body, error) {
	return nil, fmt.Errorf(`%w: a shaft with exact flats is placed through its mesh`, decaderr.ErrUnsupported)
}

// errMiss is the refusal of a pair outside the class.
var errMiss = fmt.Errorf(`%w: not a turned shaft with separate flats beside its axis`, decaderr.ErrUnsupported)

// Of reads the record of cutting tool from target: a turned solid, or one with such flats already, and a prism of whole lines
// or several that are apart. ok is false for any other pair, and for one whose flats another exact route states. Build proves
// the record.
func Of(target, tool *topo.Body) (Payload, bool) {
	var p Payload
	switch held := target.Payload.(type) {
	case Payload:
		p = Payload{Shaft: held.Shaft, Tools: held.Tools[:len(held.Tools):len(held.Tools)], shaft: held.shaft}
	case revolveplan.Payload:
		if len(target.Lumps) != 1 || len(target.Lumps[0].Shells) != 1 {
			return Payload{}, false
		}
		p.Shaft = held
		for _, f := range topobuild.Faces(target) {
			p.shaft = append(p.shaft, hostFace{surface: f.Surface, names: names{f.Origins, f.Upstream}})
		}
	default:
		return Payload{}, false
	}
	switch held := tool.Payload.(type) {
	case prismrecord.Payload:
		next, ok := toolOf(held, topobuild.Faces(tool))
		if !ok {
			return Payload{}, false
		}
		p.Tools = append(p.Tools, next)
	case apartrecord.Payload:
		parts := held.Parts()
		if len(parts) != len(tool.Lumps) {
			return Payload{}, false
		}
		for i, part := range parts {
			prism, ok := part.Record.(prismrecord.Payload)
			if !ok || len(tool.Lumps[i].Shells) != 1 {
				return Payload{}, false
			}
			next, ok := toolOf(prism, tool.Lumps[i].Shells[0].Faces)
			if !ok {
				return Payload{}, false
			}
			p.Tools = append(p.Tools, next)
		}
	default:
		return Payload{}, false
	}
	l, ok := p.layout()
	if !ok || l.plain() {
		return Payload{}, false
	}
	p.proven = l
	return p, true
}

// Stepped reports one tool of level flats beside the axis of a shaft of cylinders only. The pair of most such tools has an exact
// record already (agent-docs/prism-boolean-design.md Part G §3 "Revolved shaft as a prism"), and keeps it. It reads only the
// tool's outline, so Of may still refuse the pair.
func Stepped(target, tool *topo.Body) bool {
	record, ok := target.Payload.(revolveplan.Payload)
	prism, one := tool.Payload.(prismrecord.Payload)
	if !ok || !one {
		return false
	}
	if _, ok := record.CylinderSteps(); !ok {
		return false
	}
	s, ok := shaftOf(record)
	if !ok {
		return false
	}
	o, ok := outlineOf(s.frame, prism, s.widest(-1e300, 1e300))
	if !ok {
		return false
	}
	for i, a := range o.corners {
		b := o.corners[(i+1)%len(o.corners)]
		if apart(a.u, b.u) != 0 && apart(a.z, b.z) != 0 {
			return false // a ramp, which no other exact route states
		}
	}
	return true
}

// toolOf reads the faces that the build of the prism lists: its walls in the order of their segments, and then its start and
// its end. ok is false where a face does not lie where that order puts it.
func toolOf(prism prismrecord.Payload, faces []*topo.Face) (Tool, bool) {
	n := len(prism.Profile.Outer.Segments)
	if len(prism.Profile.Holes) != 0 || len(faces) != n+2 {
		return Tool{}, false
	}
	t := Tool{Prism: prism, faces: map[string]plane{}}
	for i, f := range faces {
		s, flat := f.Surface.(surfacegeom.Plane)
		if !flat {
			return Tool{}, false
		}
		role := sideRole(i)
		var on [3]r3.Vec // places of the face, not all on one line
		switch {
		case i < n:
			l, ok := prism.Profile.Outer.Segments[i].(sectionrecord.LineSeg)
			if !ok {
				return Tool{}, false
			}
			on = [3]r3.Vec{prism.Point(l.Start.U, l.Start.V, prism.Z0), prism.Point(l.End.U, l.End.V, prism.Z0),
				prism.Point(l.Start.U, l.Start.V, prism.Z1)}
		default:
			z := prism.Z0
			if role = provenance.RoleCapStart; i == n+1 {
				role, z = provenance.RoleCapEnd, prism.Z1
			}
			at := prism.Point(0, 0, z)
			on = [3]r3.Vec{at, at.Add(prism.Dir(1, 0, 0)), at.Add(prism.Dir(0, 1, 0))}
		}
		normal := s.Frame.N()
		for _, p := range on {
			if d := p.Sub(s.Frame.Origin()); !(math.Abs(d.Dot(normal)) <= square*(1+d.Len()+p.Len())) {
				return Tool{}, false
			}
		}
		// The tool's own corners prove where its faces' planes lie. A flat's corners on a round wall are rounded and would not.
		truth := f.TruePlane
		if truth == nil && f.AxialDelta == 0 && f.ExtentDelta == 0 && f.NormalBound == 0 {
			truth = facetedrecord.FaceTruePlane(s, f).WithDrawn(f.Truth().Drawn)
		}
		t.faces[role] = plane{names: names{f.Origins, f.Upstream}, surface: s, reversed: f.Reversed, normal: f.NormalRecord,
			truth: truth, cap: f.CapRecord, delta: f.AxialDelta, hasDelta: f.HasAxialDelta}
	}
	return t, true
}
