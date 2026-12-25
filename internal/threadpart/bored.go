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

// NewBore adds a hole to stock and takes the names of its faces from cut, which is the same part as a Boolean made it. It
// returns nil where the hole does not run along the prism, or where the faces of the two parts do not match.
func NewBore(ctx context.Context, work *proofbound.WorkBudget, env topo.Env, stock, cut *topo.Body, frame r3.Frame, radius float64) (*Bore, error) {
	part, wall, length, err := addHole(ctx, work, env, stock, frame, radius)
	if part == nil || err != nil {
		return nil, err
	}
	var lists [3][]*topo.Face
	for i, of := range [3]*topo.Body{cut, stock, part} {
		if lists[i], err = topobuild.FacesWithin(work, of); err != nil {
			return nil, err
		}
		if err := topobuild.OriginsWithin(work, lists[i], 3); err != nil { // an index, its names, and the list of names kept
			return nil, err
		}
	}
	left, byRole, faces := topobuild.NewFacesByOrigins(lists[0]), topobuild.FacesByRole(stock), lists[2]
	b := &Bore{Part: part, Wall: faces[wall], Names: make([][]provenance.Ref, len(faces)), Length: length}
	for i, f := range faces {
		if i == wall {
			continue
		}
		own := byRole[f.Origins[0].Role]
		if own == nil {
			return nil, nil //nolint:nilnil // no bore of this kind
		}
		named, err := left.TakeWithin(work, own.Origins)
		if err != nil {
			return nil, err
		}
		if named == nil {
			return nil, nil //nolint:nilnil // no bore of this kind
		}
		b.Names[i] = named.Origins
	}
	// What is left of the cut is the hole's own wall.
	if err := take(work, len(lists[0])); err != nil {
		return nil, err
	}
	rest := left.Rest()
	if len(rest) != 1 {
		return nil, nil //nolint:nilnil // no bore of this kind
	}
	b.Names[wall] = rest[0].Origins
	return b, nil
}

// Bore adds a hole to the part r threads. The faces keep their names, as a Boolean that meets a mesh keeps them, and the
// hole's wall has the name given.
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
		if err := topobuild.OriginsWithin(work, lists[i], 3); err != nil { // as in NewBore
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
