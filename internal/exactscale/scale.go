// Package exactscale maps a prism or BRep record under a positive uniform scale
// about a point, only where every recorded number of the image is exact
// (agent-docs/evaluator-design.md "Positive uniform scale"). It never rounds:
// one inexact number refuses the whole record.
package exactscale

import (
	"math"
	"reflect"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// scaler is the map x -> anchor + s*(x - anchor). A plane-local coordinate and
// a level along a frame's normal are measured from the frame's origin, which
// takes the whole map, so each of them is only multiplied by s. exact falls to
// false at the first number that the map would round.
type scaler struct {
	anchor r3.Vec
	s      float64
	exact  bool
}

// mul is s*x.
func (m *scaler) mul(x float64) float64 {
	p := m.s * x
	// Below 2^-900 the fused residual itself can underflow.
	if x != 0 && (math.IsInf(p, 0) || !(math.Abs(p) >= 0x1p-900) || math.FMA(m.s, x, -p) != 0) {
		m.exact = false
	}
	return p
}

// around is c + s*(o - c).
func (m *scaler) around(c, o float64) float64 {
	d := o - c
	if proof.AddRoundError(o, -c, d) != 0 {
		m.exact = false
	}
	p := m.mul(d)
	q := c + p
	if proof.AddRoundError(c, p, q) != 0 {
		m.exact = false
	}
	return q
}

// frame moves f's origin and keeps its axes, which a uniform scale keeps.
func (m *scaler) frame(f r3.Frame) r3.Frame {
	o := f.Origin()
	moved, err := r3.NewFrame(r3.NewVec(m.around(m.anchor.X, o.X), m.around(m.anchor.Y, o.Y), m.around(m.anchor.Z, o.Z)),
		f.U(), f.V())
	if err != nil || moved.U() != f.U() || moved.V() != f.V() || moved.N() != f.N() {
		m.exact = false
	}
	return moved
}

func (m *scaler) point(p sectionrecord.Point2) sectionrecord.Point2 {
	return sectionrecord.Point2{U: m.mul(p.U), V: m.mul(p.V)}
}

func (m *scaler) points(in []sectionrecord.Point2) []sectionrecord.Point2 {
	if in == nil {
		return nil
	}
	out := make([]sectionrecord.Point2, len(in))
	for i, p := range in {
		out[i] = m.point(p)
	}
	return out
}

// segment maps a line, circle or arc. Its parameter range is unchanged: the
// map commutes with the parameterisation. Any other kind is refused.
func (m *scaler) segment(segment sectionrecord.CurveSegment) sectionrecord.CurveSegment {
	switch s := segment.(type) {
	case sectionrecord.LineSeg:
		s.Start, s.End = m.point(s.Start), m.point(s.End)
		return s
	case sectionrecord.CircleSeg:
		radius := s.Radius.Base()
		if s.Radius != units.Millimeters(radius) {
			m.exact = false
		}
		s.Center, s.Radius = m.point(s.Center), units.Millimeters(m.mul(radius))
		return s
	case sectionrecord.ArcSeg:
		s.Center, s.Start, s.End = m.point(s.Center), m.point(s.Start), m.point(s.End)
		return s
	}
	m.exact = false
	return segment
}

func (m *scaler) loop(loop sectionrecord.LoopRecord) sectionrecord.LoopRecord {
	out := sectionrecord.LoopRecord{Segments: make([]sectionrecord.CurveSegment, len(loop.Segments))}
	for i, s := range loop.Segments {
		out.Segments[i] = m.segment(s)
	}
	return out
}

func (m *scaler) profile(p momentinput.Profile) momentinput.Profile {
	out := momentinput.Profile{Outer: m.loop(p.Outer)}
	for _, hole := range p.Holes {
		out.Holes = append(out.Holes, m.loop(hole))
	}
	return out
}

// place maps a frame and its placement. An unplaced frame's origin takes the
// whole map. A placed one keeps its rotation: the origin is only multiplied by s
// and the translation takes the rest.
func (m *scaler) place(f r3.Frame, x r3.Transform) (r3.Frame, r3.Transform) {
	if x == r3.Identity() {
		return m.frame(f), x
	}
	origin := &scaler{s: m.s, exact: true}
	moved := origin.frame(f)
	t := x.Translation()
	want := r3.NewVec(m.around(m.anchor.X, t.X), m.around(m.anchor.Y, t.Y), m.around(m.anchor.Z, t.Z))
	shift, err := r3.Translation(want.Sub(t))
	if err != nil {
		m.exact = false
		return f, x
	}
	out, err := x.Then(shift)
	if err != nil || out.Basis() != x.Basis() || out.Translation() != want || !origin.exact {
		m.exact = false
	}
	return moved, out
}

// level maps an undisplaced level. A denotation it carries must name the held
// float itself, and the image names the mapped float.
func (m *scaler) level(z float64, denoted prismplacement.LevelDenotation) (float64, prismplacement.LevelDenotation) {
	out := m.mul(z)
	if denoted == (prismplacement.LevelDenotation{}) {
		return out, denoted
	}
	held := proof.FloatRat(z)
	if exact := prismplacement.DenotedLevel(z, 0, denoted); held == nil || exact == nil || exact.Cmp(held) != 0 {
		m.exact = false
		return out, prismplacement.LevelDenotation{}
	}
	return out, prismplacement.DenoteLevel(proof.FloatRat(out), out, 0)
}

// Prism is the image of an undisplaced solid prism whose section has
// a circle or an arc and only whole lines, circles and arcs. A section of lines
// alone keeps the faceted image, which operations on meshes without a vertex
// bound accept. The image states no Upstream roles; the caller sets them.
func Prism(pp prismrecord.Payload, anchor r3.Vec, s float64) (prismrecord.Payload, bool) {
	if pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 || !pp.Xform.IsValid() ||
		pp.BlendSegs != nil || pp.BlendKind != "" || pp.ExactCarriers != nil || pp.Carriers != nil ||
		pp.BlendCarriers != nil || pp.Rounded != nil || pp.InsetBlend {
		return prismrecord.Payload{}, false
	}
	if curved, eligible := prismcells.ScaleSourceProfile(pp.Profile, false); !curved || !eligible {
		return prismrecord.Payload{}, false
	}
	m := &scaler{anchor: anchor, s: s, exact: true}
	out := prismrecord.Payload{Profile: m.profile(pp.Profile)}
	out.Frame, out.Xform = m.place(pp.Frame, pp.Xform)
	out.Z0, out.Z0Denoted = m.level(pp.Z0, pp.Z0Denoted)
	out.Z1, out.Z1Denoted = m.level(pp.Z1, pp.Z1Denoted)
	return out, m.exact
}

// BRep is the image of an unplaced, undisplaced BRep with a round wall or a
// curved face boundary and no blend face, loop band, shell or stack. The image
// states no Upstream roles; the caller sets them.
func BRep(bp breprecord.Payload, anchor r3.Vec, s float64) (breprecord.Payload, bool) {
	if len(bp.Faces) == 0 || bp.Xform != r3.Identity() || bp.InsetRim || bp.Stack != nil || bp.SlabCut || bp.GridEdgeBlend ||
		bp.RoundedTubeSlot || bp.CarrierCharge != 0 || bp.SectionPair != nil || len(bp.LoopBands) != 0 ||
		len(bp.Junctions) != 0 || bp.BossShell != nil || bp.PocketShell != nil || bp.SidePocket != nil ||
		bp.BoxBevel != nil || len(bp.LoopPatches) != 0 {
		return breprecord.Payload{}, false
	}
	m := &scaler{anchor: anchor, s: s, exact: true}
	// The mesh chord is a request and denotes no geometry, so its product needs no exactness.
	out := breprecord.Payload{Xform: bp.Xform, Faces: make([]breprecord.Face, len(bp.Faces)), MeshChord: bp.MeshChord * s}
	// Two faces may share one region, and the image keeps them sharing it.
	regions := map[*momentinput.Profile]*momentinput.Profile{}
	curved := false
	for i, f := range bp.Faces {
		if f.InsetWall || f.Delta != 0 || f.Z0Delta != 0 || f.Z1Delta != 0 || f.Blend != "" || f.CarrierKnown ||
			f.CarrierDelta != 0 || f.WallLine != nil || f.WallCarrier != (brepgeom.CircleCarrier{}) || f.Rounded != nil {
			return breprecord.Payload{}, false
		}
		f.Frame = m.frame(f.Frame)
		f.Z0, f.Denoted = m.level(f.Z0, f.Denoted)
		f.Z1 = m.mul(f.Z1)
		if f.Region != nil {
			region, seen := regions[f.Region]
			if !seen {
				mapped := m.profile(*f.Region)
				region, regions[f.Region] = &mapped, &mapped
			}
			curved = curved || hasCurve(*region)
			f.Region = region
		}
		if f.Wall != nil {
			if _, line := f.Wall.(sectionrecord.LineSeg); !line {
				curved = true
			}
			f.Wall = m.segment(f.Wall)
		}
		f.Side0, f.Side1 = m.splits(f.Side0), m.splits(f.Side1)
		f.Rim0Cuts, f.Rim1Cuts = m.points(f.Rim0Cuts), m.points(f.Rim1Cuts)
		out.Faces[i] = f
	}
	return out, curved && m.exact
}

func (m *scaler) splits(in []brepgeom.Split) []brepgeom.Split {
	if in == nil {
		return nil
	}
	out := make([]brepgeom.Split, len(in))
	for i, split := range in {
		if split.ZDelta != 0 {
			m.exact = false
		}
		out[i] = brepgeom.Split{Z: m.mul(split.Z)}
	}
	return out
}

func hasCurve(p momentinput.Profile) bool {
	for _, loop := range append([]sectionrecord.LoopRecord{p.Outer}, p.Holes...) {
		for _, s := range loop.Segments {
			if _, line := s.(sectionrecord.LineSeg); !line {
				return true
			}
		}
	}
	return false
}

// CarryFaceRoles gives each face of image the roles of the face of source it is
// the image of, as Upstream roles keyed by the face's own role names, so a later
// Transform or Copy re-attaches them. It reports false where the two bodies do
// not correspond face for face.
func CarryFaceRoles(image, source *topo.Body) bool {
	from, to := topobuild.Faces(source), topobuild.Faces(image)
	if len(from) != len(to) {
		return false
	}
	table := make(topo.UpstreamRoles, len(to))
	for i, face := range to {
		if reflect.TypeOf(face.Surface) != reflect.TypeOf(from[i].Surface) {
			return false
		}
		var roles []string
		for _, ref := range face.Origins {
			roles = append(roles, ref.Role)
		}
		table[i] = topo.UpstreamEntry{Roles: roles, Origins: slices.Clip(from[i].AllOrigins())}
	}
	switch p := image.Payload.(type) {
	case prismrecord.Payload:
		p.Upstream = table
		image.Payload = p
	case breprecord.Payload:
		p.Upstream = table
		image.Payload = p
	case revolveplan.Payload:
		p.Upstream = table
		image.Payload = p
	default:
		return false
	}
	table.Apply(image)
	return true
}

// KeepsMesh reports that the image of source keeps the mesh a scale of it takes
// too: source is a Revolve, or a placed prism or BRep.
func KeepsMesh(source *topo.Body) bool {
	switch p := source.ReadPayload().(type) {
	case revolveplan.Payload:
		return true
	case prismrecord.Payload:
		return p.Xform != r3.Identity()
	case breprecord.Payload:
		return p.Xform != r3.Identity()
	}
	return false
}
