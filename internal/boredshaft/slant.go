package boredshaft

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Slant is a convex straight prism with one round hole right through its two caps at a slant
// (agent-docs/bored-shaft-design.md, "A slanted hole through a plate"). The hole meets each cap in a whole ellipse, so
// every measure is a closed form.
type Slant struct {
	Target prismrecord.Payload
	Tool   Tool
	faces  []hostFace
}

// RecordsBoolean marks the record as the exact result of a Boolean over the operands its producer names.
func (Slant) RecordsBoolean() {}

// Transform returns the target's accumulated placement.
func (p Slant) Transform() r3.Transform { return p.Target.Xform }

// Placed refuses: the public body reads its second shape for a placement.
func (p Slant) Placed(context.Context, topo.Env, r3.Transform) (*topo.Body, error) {
	return nil, errMiss
}

// Slanted is what a Slant record states about its hole, in the target's own coordinates: u and v of its section and w up
// from its start cap.
type Slanted struct {
	// Height is the target's, from its start cap to its end cap.
	Height float64
	// Center is the ellipse the hole cuts in each cap, and Lean how far its center moves for each millimetre of height.
	Center [2][2]intervaljet.Interval
	Lean   [2]intervaljet.Interval
	Radius intervaljet.Interval
	// Stretch is the ellipse's major semi-axis over the radius.
	Stretch intervaljet.Interval
	// Pad is how far a point stated in these coordinates may be from its place.
	Pad   float64
	frame axes
}

// World is the held world point of (u, v, w) and a bound on its distance from the true one.
func (s Slanted) World(u, v, w intervaljet.Interval) (r3.Vec, float64) {
	return s.frame.world([3]iv{u, v, w}, s.Pad)
}

// Local is the point p in the target's own coordinates.
func (s Slanted) Local(p r3.Vec) r3.Vec {
	d := p.Sub(s.frame.Origin)
	return r3.NewVec(d.Dot(s.frame.X), d.Dot(s.frame.Y), d.Dot(s.frame.Z))
}

// SlantOf reads the record of cutting tool from target: target is a convex prism of straight sides with no hole, and tool
// a round prism that leans against target's sweep and passes right through both caps inside its sides. ok is false for
// any other pair.
func SlantOf(target, tool *topo.Body) (Slant, bool) {
	pp, isPrism := target.Payload.(prismrecord.Payload)
	if !isPrism || len(target.Lumps) != 1 || len(target.Lumps[0].Shells) != 1 || !convex(pp) {
		return Slant{}, false
	}
	next, ok := toolOf(tool)
	if !ok {
		return Slant{}, false
	}
	p := Slant{Target: pp, Tool: next}
	if _, err := p.Read(); err != nil {
		return Slant{}, false
	}
	for _, f := range topobuild.Faces(target) {
		p.faces = append(p.faces, hostFace{surface: f.Surface, origins: f.Origins, upstream: f.Upstream})
	}
	return p, true
}

// convex reports whether pp's section is one convex outline of whole lines, held as recorded.
func convex(pp prismrecord.Payload) bool {
	if pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 || pp.Rounded != nil || pp.SurfaceResult || pp.Carriers != nil ||
		pp.ExactCarriers != nil || len(pp.BlendSegs) != 0 || pp.Xform.IsReflection() || !(pp.Z1 > pp.Z0) || len(pp.Profile.Holes) != 0 ||
		prismrecord.HasInset(pp) {
		return false
	}
	corners, ok := outlineOf(pp)
	if !ok {
		return false
	}
	// Every corner that a side does not end at lies strictly to that side's left, so the outline turns once.
	for i, a := range corners {
		b := corners[(i+1)%len(corners)]
		for j, c := range corners {
			if j == i || j == (i+1)%len(corners) {
				continue
			}
			across := new(big.Rat).Mul(new(big.Rat).Sub(b[0], a[0]), new(big.Rat).Sub(c[1], a[1]))
			across.Sub(across, new(big.Rat).Mul(new(big.Rat).Sub(b[1], a[1]), new(big.Rat).Sub(c[0], a[0])))
			if across.Sign() <= 0 {
				return false
			}
		}
	}
	return true
}

// outlineOf lists the corners of pp's outline as exact numbers. ok is false where a side is not one whole line or there
// are more than 64 of them.
func outlineOf(pp prismrecord.Payload) ([][2]*big.Rat, bool) {
	segments := pp.Profile.Outer.Segments
	if len(segments) < 3 || len(segments) > 64 {
		return nil, false
	}
	out := make([][2]*big.Rat, len(segments))
	for i, s := range segments {
		line, ok := s.(sectionrecord.LineSeg)
		if !ok || line.TStart != 0 || line.TEnd != 1 {
			return nil, false
		}
		out[i] = [2]*big.Rat{new(big.Rat).SetFloat64(line.Start.U), new(big.Rat).SetFloat64(line.Start.V)}
		if out[i][0] == nil || out[i][1] == nil {
			return nil, false
		}
	}
	return out, true
}

// Read proves the class and states the hole.
func (p Slant) Read() (Slanted, error) {
	var s Slanted
	cu, cv, r, ok := circle(p.Tool.Prism)
	if !ok {
		return s, errMiss
	}
	toolDefect, _, ok := lift(p.Tool.Prism, cu, cv)
	if !ok {
		return s, errMiss
	}
	defect, origin, ok := lift(p.Target, 0, 0)
	if !ok {
		return s, errMiss
	}
	s.frame = axesOf(p.Target, 0, 0)
	held := axesOf(p.Tool.Prism, cu, cv)
	length := p.Tool.Prism.Z1 - p.Tool.Prism.Z0
	s.Height = p.Target.Z1 - p.Target.Z0
	s.Radius = wide(r, 4*toolDefect)
	reach := held.Origin.Sub(s.frame.Origin)
	s.Pad = intervaljet.Up(origin + charge(p.Tool.Prism, held, s.Radius) + (frameSlack+4*(defect+toolDefect))*(reach.Len()+length))
	if !(s.Pad <= level*r) {
		return s, errMiss
	}
	at := s.frame.local(reach, s.Pad)
	dir := s.frame.local(held.Z, frameSlack+4*(defect+toolDefect))
	var square [2]iv
	for k := range s.Lean {
		if s.Lean[k], ok = dir[k].Div(dir[2]); !ok {
			return s, errMiss
		}
		square[k] = s.Lean[k].Sq()
	}
	tilt := square[0].Add(square[1])
	// A square hole has its own exact route, and one close to it keeps that route's answer.
	if !(tilt.Lo > 0x1p-20) || !(tilt.Hi < 1e4) {
		return s, errMiss
	}
	one := intervaljet.Point(1)
	if s.Stretch, ok = one.Add(tilt).Sqrt(); !ok {
		return s, errMiss
	}
	// Both ends of the tool lie wholly outside the two caps, one on each side: an end disk reaches half = r·|lean|/stretch
	// above and below its center.
	sin, ok := tilt.Sqrt()
	if !ok {
		return s, errMiss
	}
	half, ok := s.Radius.Mul(sin).Div(s.Stretch)
	if !ok {
		return s, errMiss
	}
	height := intervaljet.Point(s.Height)
	first, last := at[2], at[2].Add(intervaljet.Point(length).Mul(dir[2]))
	if last.Hi < first.Lo {
		first, last = last, first
	}
	if !(first.Add(half).Hi < 0 && last.Sub(half).Lo > height.Hi) {
		return s, errMiss
	}
	for side, w := range [2]iv{{}, height} {
		for k := range s.Center[side] {
			s.Center[side][k] = at[k].Add(w.Sub(at[2]).Mul(s.Lean[k]))
		}
	}
	// Each ellipse lies strictly inside every side. The section moves in a straight line with height, so it then does at
	// every height between.
	corners, ok := outlineOf(p.Target)
	if !ok {
		return s, errMiss
	}
	pad := iv{Lo: -s.Pad, Hi: s.Pad}
	for i := range corners {
		ax, _ := corners[i][0].Float64()
		ay, _ := corners[i][1].Float64()
		bx, _ := corners[(i+1)%len(corners)][0].Float64()
		by, _ := corners[(i+1)%len(corners)][1].Float64()
		// The inward normal, which need not be a unit vector.
		m := [2]iv{intervaljet.Point(ay).Sub(intervaljet.Point(by)), intervaljet.Point(bx).Sub(intervaljet.Point(ax))}
		need := s.Radius.Sq().Mul(m[0].Sq().Add(m[1].Sq()).Add(m[0].Mul(s.Lean[0]).Add(m[1].Mul(s.Lean[1])).Sq()))
		for _, c := range s.Center {
			inside := m[0].Mul(c[0].Add(pad).Sub(intervaljet.Point(ax))).Add(m[1].Mul(c[1].Add(pad).Sub(intervaljet.Point(ay))))
			if !(inside.Lo > 0 && inside.Sq().Lo > need.Hi) {
				return s, errMiss
			}
		}
	}
	return s, nil
}

// BuildSlant creates the target's topology with the hole's wall and its elliptic rim in each cap, and states volume, area
// and centroid from the target's own less what the hole takes. It builds no mesh.
func BuildSlant(ctx context.Context, env topo.Env, p Slant) (*topo.Body, error) {
	s, err := p.Read()
	if err != nil {
		return nil, err
	}
	body, err := p.Target.Placed(ctx, env, p.Target.Xform)
	if err != nil {
		return nil, err
	}
	faces := topobuild.Faces(body)
	if len(body.Lumps) != 1 || len(body.Lumps[0].Shells) != 1 || len(faces) != len(p.faces) {
		return nil, errMiss
	}
	var caps [2]*topo.Face
	for i, f := range faces {
		was := p.faces[i]
		if f.Surface != was.surface {
			return nil, errMiss
		}
		f.Origins, f.Upstream = was.origins, was.upstream
		plane, flat := f.Surface.(surfacegeom.Plane)
		if !flat || math.Abs(plane.Frame.N().Dot(s.frame.Z)) < 0.5 {
			continue
		}
		side := 0
		if plane.Frame.Origin().Sub(s.frame.Origin).Dot(s.frame.Z) > s.Height/2 {
			side = 1
		}
		if caps[side] != nil {
			return nil, errMiss
		}
		caps[side] = f
	}
	if caps[0] == nil || caps[1] == nil {
		return nil, errMiss
	}
	length, ok := p.rim(s)
	if !ok {
		return nil, errMiss
	}

	height := intervaljet.Point(s.Height)
	// The ellipse the hole cuts in a cap, and the area of its wall between the two.
	section := pi.Mul(s.Radius.Sq()).Mul(s.Stretch)
	wallArea := intervaljet.Point(2).Mul(pi).Mul(s.Radius).Mul(height).Mul(s.Stretch)
	area, areaBound := state(wallArea)
	wall := topobuild.NewFace(env.Alloc, topo.Face{Surface: p.Tool.Surface, NormalRecord: p.Tool.Normal, Origins: p.Tool.Origins,
		Reversed: true, Area: area, AreaBound: areaBound, Body: body})

	// The ellipse's major axis runs the way the hole leans. Each rim runs counterclockwise about the caps' sweep.
	lean := [2]float64{mid(s.Lean[0]), mid(s.Lean[1])}
	major, ok := s.frame.X.Scale(lean[0]).Add(s.frame.Y.Scale(lean[1])).Normalize()
	if !ok {
		return nil, errMiss
	}
	semi := s.Radius.Mul(s.Stretch)
	for side, w := range [2]iv{{}, height} {
		c := s.Center[side]
		center, _ := s.World(c[0], c[1], w)
		tilt, ok := s.Lean[0].Sq().Add(s.Lean[1].Sq()).Sqrt()
		if !ok {
			return nil, errMiss
		}
		var end [2]iv
		for k := range end {
			step, ok := semi.Mul(s.Lean[k]).Div(tilt)
			if !ok {
				return nil, errMiss
			}
			end[k] = c[k].Add(step)
		}
		at, bound := s.World(end[0], end[1], w)
		vertex := topobuild.NewVertex(env.Alloc, topo.Vertex{Position: at, Bound: units.Millimeters(bound)})
		held, heldBound := state(length)
		ring := topobuild.NewEdge(env.Alloc, topo.Edge{Curve: surfacegeom.Ellipse3{Center: center, Axis: s.frame.Z, Major: major,
			SemiMajor: units.Millimeters(mid(semi)), SemiMinor: units.Millimeters(mid(s.Radius))},
			Start: vertex, End: vertex, Length: held, LengthBound: heldBound, Convex: true, Faces: []*topo.Face{caps[side], wall}})
		wall.Loops = append(wall.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: side == 0,
			CoEdges: []topo.CoEdge{{Edge: ring, Forward: side == 1}}}))
		caps[side].Loops = append(caps[side].Loops, topobuild.NewLoop(env.Alloc, topo.Loop{
			CoEdges: []topo.CoEdge{{Edge: ring, Forward: side == 0}}}))
		caps[side].Area, caps[side].AreaBound = state(faceArea(caps[side]).Sub(section))
	}

	whole := section.Mul(height)
	volume := read(body.Volume).Sub(whole)
	total := read(body.Area).Add(wallArea).Sub(intervaljet.Point(2).Mul(section))
	centre := s.frame.local(body.Centroid.Value.Sub(s.frame.Origin), s.Pad)
	half := intervaljet.Point(0.5)
	var moment [3]iv
	for k := range moment {
		pad := body.Centroid.Bound.Base()
		moment[k] = centre[k].Add(iv{Lo: -pad, Hi: pad}).Mul(read(body.Volume))
		// What the hole takes has its own centroid half way up, halfway between the two ellipses' centers.
		taken := height.Mul(half)
		if k < 2 {
			taken = s.Center[0][k].Add(s.Center[1][k]).Mul(half)
		}
		moment[k] = moment[k].Sub(taken.Mul(whole))
	}
	shell := body.Lumps[0].Shells[0]
	shell.Faces = append(shell.Faces, wall)
	if !publish(body, s.frame, s.Pad, volume, total, moment) {
		return nil, errMiss
	}
	if err := chargeMap(body, []prismrecord.Payload{p.Target, p.Tool.Prism}); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, topobuild.ValidateAnalyticMeasurements(body)
}

// rim encloses the length of one elliptic rim: that of the tool's circle cut by a plane leaning as far as the hole does.
// It grows with the lean, so the two ends of the lean's enclosure enclose it.
func (p Slant) rim(s Slanted) (iv, bool) {
	tilt, ok := s.Lean[0].Sq().Add(s.Lean[1].Sq()).Sqrt()
	if !ok {
		return iv{}, false
	}
	seg, ok := p.Tool.Prism.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return iv{}, false
	}
	var out iv
	for i, slope := range [2]float64{tilt.Lo, tilt.Hi} {
		a := new(big.Rat).SetFloat64(slope)
		if a == nil {
			return iv{}, false
		}
		length, ok := slantend.End{A: a, B: new(big.Rat), C: new(big.Rat)}.Length(seg)
		if !ok {
			return iv{}, false
		}
		at := iv{Lo: proofbound.RatFloatDown(length.Lo), Hi: proofbound.RatFloatUp(length.Hi)}
		if i == 0 {
			out = at
		}
		out = out.Hull(at)
	}
	// The frames' defect stretches a length as it does a radius.
	spread := intervaljet.Up(s.Radius.Width() * 2 * math.Pi * s.Stretch.Hi)
	return out.Add(iv{Lo: -spread, Hi: spread}), true
}
