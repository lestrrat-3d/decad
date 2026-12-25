package threadpart

import (
	"context"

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

// Bore is a plain prism with one round hole through it.
type Bore struct {
	Part   *topo.Body
	Wall   *topo.Face
	Names  [][]provenance.Ref // as Request.Names
	Length float64
}

// NewBore adds a hole of the given radius about the V axis of frame to stock, a plain prism, and takes the names of its
// faces from cut, which is the same part as a Boolean made it. The section gains the hole's circle as it is, because a
// thread is built only where every other wall stands clear of it (§4, rule 4). It returns nil where the hole does not run
// along the prism, or where the faces of the two parts do not match.
func NewBore(ctx context.Context, env topo.Env, stock, cut *topo.Body, frame r3.Frame, radius float64) (*Bore, error) {
	pp, ok := plain(stock)
	if !ok || !(frame.V().Cross(pp.Xform.ApplyDir(pp.Frame.N())).Len() <= 1e-9) {
		return nil, nil //nolint:nilnil // no bore of this kind
	}
	back, err := pp.Xform.Inverse()
	if err != nil {
		return nil, err
	}
	// How far these floats put the circle off the axis is part of the thread's bound (site.input, Slip).
	at := pp.Frame.ToLocal(back.Apply(frame.Origin()))
	circle := sectionrecord.CircleSeg{Center: sectionrecord.Point2{U: at.X, V: at.Y}, Radius: units.Millimeters(radius), TStart: 1}
	holes := append([]sectionrecord.LoopRecord(nil), pp.Profile.Holes...)
	holes = append(holes, sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}})
	part, err := prismrecord.Build(ctx, env, prismrecord.Payload{Profile: momentinput.Profile{Outer: pp.Profile.Outer, Holes: holes},
		Frame: pp.Frame, Xform: pp.Xform, Z0: pp.Z0, Z1: pp.Z1, Z0Denoted: pp.Z0Denoted, Z1Denoted: pp.Z1Denoted}, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	b := &Bore{Part: part, Length: pp.Z1 - pp.Z0}
	left := topobuild.NewFacesByOrigins(topobuild.Faces(cut))
	byRole := topobuild.FacesByRole(stock)
	faces := topobuild.Faces(part)
	wall := -1
	b.Names = make([][]provenance.Ref, len(faces))
	for i, f := range faces {
		if loop, side, _ := displacedface.FaceLoop(f); side && loop == len(holes) {
			wall = i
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
	if wall < 0 || len(rest) != 1 {
		return nil, nil //nolint:nilnil // no bore of this kind
	}
	b.Wall, b.Names[wall] = faces[wall], rest[0].Origins
	return b, nil
}
