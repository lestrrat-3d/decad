package threadpart

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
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
func addHole(ctx context.Context, env topo.Env, stock *topo.Body, frame r3.Frame, radius float64) (part *topo.Body, wall int, length float64, err error) {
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
	circle := sectionrecord.CircleSeg{Center: sectionrecord.Point2{U: at.X, V: at.Y}, Radius: units.Millimeters(radius), TStart: 1}
	holes := append([]sectionrecord.LoopRecord(nil), pp.Profile.Holes...)
	holes = append(holes, sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}})
	part, err = prismrecord.Build(ctx, env, prismrecord.Payload{Profile: momentinput.Profile{Outer: pp.Profile.Outer, Holes: holes},
		Frame: pp.Frame, Xform: pp.Xform, Z0: pp.Z0, Z1: pp.Z1, Z0Denoted: pp.Z0Denoted, Z1Denoted: pp.Z1Denoted}, freeform.NewFreeformWork())
	if err != nil {
		return nil, 0, 0, err
	}
	for i, f := range topobuild.Faces(part) {
		if loop, side, _ := displacedface.FaceLoop(f); side && loop == len(holes) {
			return part, i, pp.Z1 - pp.Z0, nil
		}
	}
	return nil, 0, 0, nil
}

// NewBore adds a hole to stock and takes the names of its faces from cut, which is the same part as a Boolean made it. It
// returns nil where the hole does not run along the prism, or where the faces of the two parts do not match.
func NewBore(ctx context.Context, env topo.Env, stock, cut *topo.Body, frame r3.Frame, radius float64) (*Bore, error) {
	part, wall, length, err := addHole(ctx, env, stock, frame, radius)
	if part == nil || err != nil {
		return nil, err
	}
	left := topobuild.NewFacesByOrigins(topobuild.Faces(cut))
	byRole := topobuild.FacesByRole(stock)
	faces := topobuild.Faces(part)
	b := &Bore{Part: part, Wall: faces[wall], Names: make([][]provenance.Ref, len(faces)), Length: length}
	for i, f := range faces {
		if i == wall {
			continue
		}
		own := byRole[f.Origins[0].Role]
		if own == nil {
			return nil, nil //nolint:nilnil // no bore of this kind
		}
		named := left.Take(own.Origins)
		if named == nil {
			return nil, nil //nolint:nilnil // no bore of this kind
		}
		b.Names[i] = named.Origins
	}
	// What is left of the cut is the hole's own wall.
	rest := left.Rest()
	if len(rest) != 1 {
		return nil, nil //nolint:nilnil // no bore of this kind
	}
	b.Names[wall] = rest[0].Origins
	return b, nil
}

// Bore adds a hole to the part r threads. The faces keep their names, as a Boolean that meets a mesh keeps them, and the
// hole's wall has the name given.
func (r Request) Bore(ctx context.Context, env topo.Env, frame r3.Frame, radius float64, name []provenance.Ref) (*Bore, error) {
	part, wall, length, err := addHole(ctx, env, r.Part, frame, radius)
	if part == nil || err != nil {
		return nil, err
	}
	names := map[string][]provenance.Ref{}
	for i, f := range topobuild.Faces(r.Part) {
		names[f.Origins[0].Role] = r.named(i, f)
	}
	faces, byRole := topobuild.Faces(part), topobuild.FacesByRole(part)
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

// Plain is the wall of the part r threads that has the given origins and no thread, or nil.
func (r Request) Plain(origins []provenance.Ref) *Bore {
	for i, f := range topobuild.Faces(r.Part) {
		if topobuild.SameOrigins(r.named(i, f), origins) &&
			!slices.ContainsFunc(r.Walls, func(w Wall) bool { return w.Face == f }) {
			return &Bore{Part: r.Part, Wall: f, Names: r.Names, Walls: r.Walls}
		}
	}
	return nil
}
