package boredshaft

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// tube is a shaft with a round hole about its own axis (agent-docs/bored-shaft-design.md §7). record is its prism, and
// radius the hole's. The Shaft of its Payload is the same prism without the hole.
type tube struct {
	record prismrecord.Payload
	radius float64
}

// Drilled is the record of a pipe with bores through both walls. Each bore has one wall on each side of the hollow, with
// the same origins, which the record tells apart (cutshape.Pieces).
type Drilled struct{ Payload }

// ThroughBorePrisms returns the outer shaft and the drill of a pipe with one
// through bore, as used by Verify's cylinder separator.
func (p Drilled) ThroughBorePrisms() (shaft, tool prismrecord.Payload, ok bool) {
	if len(p.Tools) != 1 {
		return prismrecord.Payload{}, prismrecord.Payload{}, false
	}
	return p.Shaft, p.Tools[0].Prism, true
}

// Piece numbers a bore's two walls by the side of the pipe each lies on. Every point of a wall lies on that side of the
// plane past reads, so the mean of its edges' ends does too.
func (p Drilled) Piece(f *topo.Face) int {
	i := -1
	for k, tool := range p.Tools {
		if topobuild.SameOrigins(tool.Origins, f.Origins) && (i < 0 || tool.Surface == f.Surface) {
			i = k
		}
	}
	if i < 0 {
		return -1 // a face of the pipe's own
	}
	var mean r3.Vec
	ends := 0.0
	for _, loop := range f.Loops {
		for _, c := range loop.CoEdges {
			mean = mean.Add(c.Edge.Start.Position)
			ends++
		}
	}
	cu, cv, _, _ := circle(p.Shaft)
	shaft := axesOf(p.Shaft, cu, cv)
	x := surfacegeom.CylinderCrossing3{Shaft: surfacegeom.Cylinder{Origin: shaft.Origin, Axis: shaft.Z}, Bore: p.Tools[i].Surface}
	if past(x, mean.Scale(1/max(ends, 1))) {
		return 2*i + 1
	}
	return 2 * i
}

// tubeOf reads cutting next from a pipe: a prism whose section is one whole circle with one whole circle about the same
// centre as its hole.
func tubeOf(held prismrecord.Payload, origins map[string][]provenance.Ref, next Tool) (Payload, bool) {
	if len(held.Profile.Holes) != 1 || len(held.Profile.Holes[0].Segments) != 1 || len(held.Profile.Outer.Segments) != 1 {
		return Payload{}, false
	}
	outer, isOuter := held.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	inner, isInner := held.Profile.Holes[0].Segments[0].(sectionrecord.CircleSeg)
	if !isOuter || !isInner || inner.Center != outer.Center {
		return Payload{}, false
	}
	shaft := held
	shaft.Profile.Holes = nil
	radius := inner.Radius.Base()
	if !plain(shaft) || !(radius > 0) || !(radius < radiusOf(shaft)) {
		return Payload{}, false
	}
	return Payload{Shaft: shaft, Origins: origins, tube: &tube{record: held, radius: radius}}.with(next), true
}

// turnedTubeOf restates a plain revolved tube with its original face names for tubeOf.
func turnedTubeOf(target *topo.Body, turned revolveplan.Payload, next Tool) (Payload, bool) {
	if len(turned.Profile.Outer.Segments) != 4 {
		return Payload{}, false
	}
	steps, segments, ok := turned.TubeSteps()
	if !ok || len(steps) != 1 {
		return Payload{}, false
	}
	faces := topobuild.FacesByRole(target)
	origins := map[string][]provenance.Ref{}
	for _, face := range []struct {
		role    string
		segment int
	}{
		{"side(0,0)", segments.Outer[0]},
		{"side(1,0)", segments.Bore},
		{provenance.RoleCapStart, segments.Flat[0]},
		{provenance.RoleCapEnd, segments.Flat[1]},
	} {
		source := faces[fmt.Sprintf("side(0,%d)", face.segment)]
		if source == nil || len(source.Origins) == 0 {
			return Payload{}, false
		}
		origins[face.role] = source.AllOrigins()
	}
	return tubeOf(steps[0], origins, next)
}

// hollows measures what each of cuts takes from the hole's cylinder, which the shaft's own measure counts and the pipe does
// not have. It is nil for a solid shaft. Measure proves that the bore's whole section passes inside the hole's radius,
// so a bore that grazes, misses or touches the hollow is outside the class.
func (p Payload) hollows(cuts []Cut) ([]Cut, error) {
	if p.tube == nil {
		return nil, nil
	}
	s, ok := seatOf(p.Shaft)
	if !ok {
		return nil, errMiss
	}
	radius := wide(p.tube.radius, 4*s.defect)
	out := make([]Cut, len(cuts))
	for i := copy(out, p.inner); i < len(out); i++ {
		bore, _, ok := s.hold(p.Tools[i].Prism)
		if !ok {
			return nil, errMiss
		}
		if out[i], ok = Measure(radius, bore); !ok {
			return nil, errMiss
		}
	}
	return out, nil
}

// rebuildTube builds the pipe's prism and returns its outer and inner walls. Its faces keep the origins the pipe had.
func (p Payload) rebuildTube(ctx context.Context, env topo.Env) (body *topo.Body, wall, hole *topo.Face, err error) {
	body, err = prismrecord.Build(ctx, env, p.tube.record, freeform.NewFreeformWork())
	if err != nil {
		return nil, nil, nil, err
	}
	for _, f := range topobuild.Faces(body) {
		if c, round := f.Surface.(surfacegeom.Cylinder); round {
			if c.Radius.Base() == p.tube.radius {
				hole = f
			} else {
				wall = f
			}
		}
		for _, o := range f.Origins {
			if was, ok := p.Origins[o.Role]; ok && o.Producer == env.Ref {
				f.Origins = was
				break
			}
		}
	}
	if wall == nil || hole == nil || len(body.Lumps) != 1 || len(body.Lumps[0].Shells) != 1 {
		return nil, nil, nil, errMiss
	}
	// The prism states the hollow's rims concave. The mesh Boolean of the same cut states them convex.
	for _, loop := range hole.Loops {
		for _, use := range loop.CoEdges {
			use.Edge.Convex = true
		}
	}
	return body, wall, hole, nil
}

// Models reads the two walls of a bored pipe: outer is the pipe's own wall with the bores as they cross it, and inner the
// hollow with the same bores as they cross that. An inner bore stops where its outer one does.
func (p Drilled) Models() (outer, inner Model, err error) {
	if outer, err = p.model(); err != nil {
		return Model{}, Model{}, err
	}
	cuts, err := p.hollows(outer.Cuts)
	if err != nil {
		return Model{}, Model{}, err
	}
	for i := range cuts {
		cuts[i].Ends, cuts[i].Stops = outer.Cuts[i].Ends, outer.Cuts[i].Stops
	}
	s, ok := seatOf(p.Shaft)
	if !ok {
		return Model{}, Model{}, errMiss
	}
	inner = outer
	inner.Radius, inner.Cuts = wide(p.tube.radius, 4*s.defect), cuts
	return outer, inner, nil
}

// Hollow is the radius of the pipe's hole as its own face states it.
func (p Drilled) Hollow() float64 { return p.tube.radius }
