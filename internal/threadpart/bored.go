package threadpart

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Bore is a plain prism with one wall to thread, beside the walls it has threads on.
type Bore struct {
	Part   *topo.Body
	Wall   *topo.Face
	Names  [][]provenance.Ref // as Request.Names
	Walls  []Wall
	Length float64
}

// addHole adds a hole of the given radius about the V axis of frame to stock, a plain prism, and returns the new part with
// the hole's wall. The section gains the hole's circle as it is, because a thread is built only where every other wall
// stands clear of it (§4, rule 4). It returns no part where the hole does not run along the prism.
func addHole(ctx context.Context, work *proofbound.WorkBudget, env topo.Env, stock *topo.Body, frame r3.Frame, radius float64) (part *topo.Body, wall int, length float64, err error) {
	pp, ok := plain(stock)
	if !ok || !(frame.V().Cross(pp.Xform.ApplyDir(pp.Frame.N())).Len() <= 1e-9) {
		return nil, 0, 0, nil
	}
	back, err := pp.Xform.Inverse()
	if err != nil {
		return nil, 0, 0, err
	}
	// How far these floats put the circle off the axis is part of the thread's bound (site.input, Slip).
	at := pp.Frame.ToLocal(back.Apply(frame.Origin()))
	// Each list of the section and each face of the part, with a side's four corners and edges.
	size := 1 + len(pp.Profile.Outer.Segments) + len(pp.Profile.Holes)
	if err := take(work, size); err != nil {
		return nil, 0, 0, err
	}
	for _, l := range pp.Profile.Holes {
		size += len(l.Segments)
	}
	if err := take(work, 16*size); err != nil {
		return nil, 0, 0, err
	}
	circle := sectionrecord.CircleSeg{Center: sectionrecord.Point2{U: at.X, V: at.Y}, Radius: units.Millimeters(radius), TStart: 1}
	holes := append([]sectionrecord.LoopRecord(nil), pp.Profile.Holes...)
	holes = append(holes, sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}})
	part, err = prismrecord.Build(ctx, env, prismrecord.Payload{Profile: momentinput.Profile{Outer: pp.Profile.Outer, Holes: holes},
		Frame: pp.Frame, Xform: pp.Xform, Z0: pp.Z0, Z1: pp.Z1, Z0Denoted: pp.Z0Denoted, Z1Denoted: pp.Z1Denoted}, freeform.NewFreeformWork())
	if err != nil {
		return nil, 0, 0, err
	}
	faces, err := topobuild.FacesWithin(work, part)
	if err != nil {
		return nil, 0, 0, err
	}
	for i, f := range faces {
		if loop, side, _ := displacedface.FaceLoop(f); side && loop == len(holes) {
			return part, i, pp.Z1 - pp.Z0, nil
		}
	}
	return nil, 0, 0, nil
}

// Bore adds a hole to the part r threads, or to a plain prism where r has no walls yet. The faces keep their names, as a
// Boolean that meets a mesh keeps them, and the hole's wall has the name given. It returns nil where the hole does not run
// along the prism.
func (r Request) Bore(ctx context.Context, work *proofbound.WorkBudget, env topo.Env, frame r3.Frame, radius float64, name []provenance.Ref) (*Bore, error) {
	part, wall, length, err := addHole(ctx, work, env, r.Part, frame, radius)
	if part == nil || err != nil {
		return nil, err
	}
	var lists [2][]*topo.Face
	for i, of := range [2]*topo.Body{r.Part, part} {
		if lists[i], err = topobuild.FacesWithin(work, of); err != nil {
			return nil, err
		}
		if err := topobuild.OriginsWithin(work, lists[i], 3); err != nil { // an index, its names, and the list of names kept
			return nil, err
		}
	}
	if err := take(work, 2*len(r.Walls)); err != nil {
		return nil, err
	}
	names := map[string][]provenance.Ref{}
	for i, f := range lists[0] {
		names[f.Origins[0].Role] = r.named(i, f)
	}
	faces, byRole := lists[1], topobuild.FacesByRole(part)
	b := &Bore{Part: part, Wall: faces[wall], Names: make([][]provenance.Ref, len(faces)), Length: length, Walls: slices.Clone(r.Walls)}
	for i, f := range faces {
		if b.Names[i] = names[f.Origins[0].Role]; i == wall {
			b.Names[i] = name
		}
		if len(b.Names[i]) == 0 {
			return nil, nil //nolint:nilnil // no bore of this kind
		}
	}
	for i, w := range b.Walls { // the new loop comes last, so every role keeps its wall
		if b.Walls[i].Face = byRole[w.Face.Origins[0].Role]; b.Walls[i].Face == nil {
			return nil, nil //nolint:nilnil // no bore of this kind
		}
	}
	return b, nil
}

// Head is a counterbore of the given radius and depth about the V axis of frame in the part r threads, with its wall's
// name and none for its floor. It returns nil where the recess does not run along the prism.
func (r Request) Head(ctx context.Context, work *proofbound.WorkBudget, env topo.Env, frame r3.Frame, radius, depth float64, wall []provenance.Ref) (*Head, error) {
	part, at, _, err := addHole(ctx, work, env, r.Part, frame, radius)
	if part == nil || err != nil {
		return nil, err
	}
	faces, err := topobuild.FacesWithin(work, part)
	if err != nil {
		return nil, err
	}
	return &Head{Radius: radius, Depth: depth, Part: part, Face: faces[at], Wall: wall}, nil
}

// Plain is the wall of the part r threads that has the given origins and no thread, or nil. Its only error is one of work.
func (r Request) Plain(work *proofbound.WorkBudget, origins []provenance.Ref) (*Bore, error) {
	faces, err := topobuild.FacesWithin(work, r.Part)
	if err != nil {
		return nil, err
	}
	for i, f := range faces {
		if err := work.SpendWork(uint64(1 + len(origins))); err != nil {
			return nil, err
		}
		if !topobuild.SameOrigins(r.named(i, f), origins) {
			continue
		}
		if err := work.SpendWork(uint64(len(r.Walls))); err != nil {
			return nil, err
		}
		if !slices.ContainsFunc(r.Walls, func(w Wall) bool { return w.Face == f }) {
			return &Bore{Part: r.Part, Wall: f, Names: r.Names, Walls: r.Walls}, nil
		}
	}
	return nil, nil //nolint:nilnil // no such wall
}
