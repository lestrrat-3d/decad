package boredshaft

import (
	"context"
	"math"
	"math/big"
	"reflect"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Crossing is one pair of a new bore and the hole of the target that it crosses.
type Crossing struct {
	Tool Tool
	// Hole is the loop of the target's profile that the bore crosses.
	Hole int
}

// Holes is a prism with round holes, cut by a blind round bore that crosses one of them (agent-docs/bored-shaft-design.md,
// "A bore across another bore"). The bore takes the shaft's part of §3 and the hole the thinner bar's: what the cut removes is
// the bore as the target without that hole would lose it, less the two cylinders' common part.
type Holes struct {
	Target    prismrecord.Payload
	Crossings []Crossing
	faces     []hostFace
}

// RecordsBoolean marks the record as the exact result of a Boolean over the operands its producer names.
func (Holes) RecordsBoolean() {}

// Transform returns the target's accumulated placement.
func (p Holes) Transform() r3.Transform { return p.Target.Xform }

// Placed refuses: the public body reads its second shape for a placement.
func (p Holes) Placed(context.Context, topo.Env, r3.Transform) (*topo.Body, error) {
	return nil, errMiss
}

// drilling is what a Holes record states about its one crossing, read again from the record.
type drilling struct {
	bore   seat // the new bore from the face it enters to its floor, in the shaft's part
	hole   prismrecord.Payload
	cut    Cut
	entry  int // the face of the target that the bore enters
	wall   int // the crossed hole's wall
	mouth  r3.Vec
	floor  int // the tool's end that stays inside: zero at Z0, one at Z1
	radius iv
}

// HoleOf reads the record of cutting tool from target: target is a prism with round holes and tool a round prism that enters
// one straight side of it, crosses one hole and stops inside. ok is false for any other pair.
func HoleOf(target, tool *topo.Body) (Holes, bool) {
	pp, isPrism := target.Payload.(prismrecord.Payload)
	if !isPrism || len(target.Lumps) != 1 || len(target.Lumps[0].Shells) != 1 || !straight(pp) {
		return Holes{}, false
	}
	next, ok := toolOf(tool)
	if !ok {
		return Holes{}, false
	}
	p := Holes{Target: pp}
	faces := topobuild.Faces(target)
	for _, f := range faces {
		p.faces = append(p.faces, hostFace{surface: f.Surface, origins: f.Origins, upstream: f.Upstream})
	}
	for hole := range pp.Profile.Holes {
		p.Crossings = []Crossing{{Tool: next, Hole: hole}}
		if _, err := p.drilling(); err == nil {
			return p, true
		}
	}
	return Holes{}, false
}

// straight reports whether pp's outline is whole lines and each of its holes one whole circle, held as recorded.
func straight(pp prismrecord.Payload) bool {
	if pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 || pp.Rounded != nil || pp.SurfaceResult || pp.Carriers != nil ||
		pp.ExactCarriers != nil || len(pp.BlendSegs) != 0 || pp.Xform.IsReflection() || !(pp.Z1 > pp.Z0) || len(pp.Profile.Holes) == 0 ||
		prismrecord.HasInset(pp) {
		return false
	}
	for _, s := range pp.Profile.Outer.Segments {
		line, ok := s.(sectionrecord.LineSeg)
		if !ok || line.TStart != 0 || line.TEnd != 1 {
			return false
		}
	}
	for _, loop := range pp.Profile.Holes {
		if len(loop.Segments) != 1 {
			return false
		}
		if _, ok := loop.Segments[0].(sectionrecord.CircleSeg); !ok {
			return false
		}
	}
	return true
}

// holePrism is the cylinder of the crossed hole, over the target's own heights.
func holePrism(pp prismrecord.Payload, hole int) prismrecord.Payload {
	out := pp
	out.Profile = momentinput.Profile{Outer: pp.Profile.Holes[hole]}
	out.Walks, out.BlendSegs = nil, nil
	return out
}

// drilling proves the class. Every distance is read in the coordinates of the target's section, where the bore is a
// rectangle from the face it enters to its floor, its radius to each side.
func (p Holes) drilling() (drilling, error) {
	var d drilling
	if len(p.Crossings) != 1 {
		return d, errMiss
	}
	pp, x := p.Target, p.Crossings[0]
	if x.Hole < 0 || x.Hole >= len(pp.Profile.Holes) {
		return d, errMiss
	}
	tool := x.Tool.Prism
	cu, cv, radius, ok := circle(tool)
	if !ok || !plain(tool) {
		return d, errMiss
	}
	defect, origin, ok := lift(tool, cu, cv)
	if !ok {
		return d, errMiss
	}
	targetDefect := intervaljet.Up(pp.LiftFactor() - 1)
	bar := axesOf(tool, cu, cv)
	ex, ey, ez := pp.Dir(1, 0, 0), pp.Dir(0, 1, 0), pp.Dir(0, 0, 1)
	o := pp.Point(0, 0, 0)
	length := tool.Z1 - tool.Z0
	size := length + radius + bar.Origin.Sub(o).Len() + o.Len()
	// Every coordinate below is within pad of the one the two records denote.
	pad := intervaljet.Up((targetDefect+defect)*4*size + frameSlack*size + origin)
	if !(targetDefect >= 0 && targetDefect <= 0x1p-20 && pad <= level*radius) {
		return d, errMiss
	}
	// The bore lies in the section's plane.
	if !(math.Abs(bar.Z.Dot(ez)) <= level) {
		return d, errMiss
	}
	in := func(q r3.Vec) (u, v float64) { return q.Sub(o).Dot(ex), q.Sub(o).Dot(ey) }
	au, av := in(bar.Origin)
	du, dv := bar.Z.Dot(ex), bar.Z.Dot(ey)
	// The bore's span of heights must clear both caps.
	height := bar.Origin.Sub(o).Dot(ez)
	if !(height-radius-pad > pp.Z0 && height+radius+pad < pp.Z1) {
		return d, errMiss
	}
	// The one side that the bore's axis passes through, square to it.
	n := len(pp.Profile.Outer.Segments)
	enter, reach := -1, 0.0
	for i := range n {
		line, ok := pp.Profile.Outer.Segments[i].(sectionrecord.LineSeg)
		if !ok {
			return d, errMiss
		}
		su, sv := line.End.U-line.Start.U, line.End.V-line.Start.V
		long := math.Hypot(su, sv)
		if !(long > 0) || !(math.Abs(du*su+dv*sv) <= level*long) {
			continue
		}
		// Where the axis meets the side's line.
		s := ((line.Start.U-au)*sv - (line.Start.V-av)*su) / (du*sv - dv*su)
		across := ((au+s*du-line.Start.U)*su + (av+s*dv-line.Start.V)*sv) / long
		if !(s > pad && s < length-pad && across > radius+pad && across < long-radius-pad) {
			continue
		}
		if enter >= 0 {
			return d, errMiss
		}
		enter, reach = i, s
	}
	// The bore's rim in the face is published as a circle and its wall meets the hole's as two cylinders at right angles,
	// which holds only where the bore is exactly square to the side and exactly in the section's plane.
	if enter < 0 || !square(pp, tool, pp.Profile.Outer.Segments[enter]) {
		return d, errMiss
	}
	// The end past the side is outside the target, and the other one is the floor.
	line, ok := pp.Profile.Outer.Segments[enter].(sectionrecord.LineSeg)
	if !ok {
		return d, errMiss
	}
	outward := du*(line.End.V-line.Start.V) - dv*(line.End.U-line.Start.U)
	if !(signedArea(pp.Profile.Outer) > 0) {
		outward = -outward
	}
	// from and to are the ends of the bore as distances along the tool's axis from its Z0 end, where bar starts. Every
	// length here is such a distance; only the shaft below takes levels of the tool's sketch.
	from, to := reach, length
	d.floor = 1
	if outward > 0 { // the axis leaves by this side, so it enters from the floor
		from, to, d.floor = 0, reach, 0
	}
	// The other sides and holes stay clear of the rectangle that the bore covers, from the face to the floor.
	local := func(u, v float64) (along, off float64) {
		return (u-au)*du + (v-av)*dv, (v-av)*du - (u-au)*dv
	}
	lo, hi := from-pad, to+pad
	wide := radius + pad
	for i := range n {
		if i == enter {
			continue
		}
		side, ok := pp.Profile.Outer.Segments[i].(sectionrecord.LineSeg)
		if !ok {
			return d, errMiss
		}
		sa, so := local(side.Start.U, side.Start.V)
		ta, to2 := local(side.End.U, side.End.V)
		// A side that only meets the entry side at a corner stays outside the rectangle, past the face.
		if max(sa, ta) < lo+2*pad+0x1p-40*size || min(sa, ta) > hi || max(so, to2) < -wide || min(so, to2) > wide {
			continue
		}
		return d, errMiss
	}
	for i, loop := range pp.Profile.Holes {
		circle, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		if !ok {
			return d, errMiss
		}
		ha, ho := local(circle.Center.U, circle.Center.V)
		r := circle.Radius.Base() + pad
		if i == x.Hole {
			// The crossed hole lies wholly between the face and the floor.
			if !(ha-r > lo && ha+r < hi) {
				return d, errMiss
			}
			continue
		}
		gap := math.Hypot(max(lo-ha, 0, ha-hi), max(math.Abs(ho)-wide, 0))
		if !(gap > r) {
			return d, errMiss
		}
	}
	// The bore from the face to the floor is the shaft of §3, and the hole its bore.
	shaft := tool
	shaft.Z0, shaft.Z1 = tool.Z0+from, tool.Z0+to
	if d.floor == 1 {
		shaft.Z0Delta = pad
	} else {
		shaft.Z1Delta = pad
	}
	s, ok := seatOf(shaft)
	if !ok {
		return d, errMiss
	}
	s.height = give(s.height, pad)
	d.hole = holePrism(pp, x.Hole)
	cut, ok := s.place(d.hole)
	if !ok || cut.Stops[0] || cut.Stops[1] || !cut.integrate(s.radius) {
		return d, errMiss
	}
	d.bore, d.cut, d.radius = s, cut, s.radius
	d.mouth = bar.Origin.Add(bar.Z.Scale(reach))
	// The faces the cut touches.
	d.entry, d.wall = -1, -1
	crossed, ok := pp.Profile.Holes[x.Hole].Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return d, errMiss
	}
	center := crossed.Center
	axis := pp.Point(center.U, center.V, pp.Z0)
	hr := radiusOf(d.hole)
	for i, f := range p.faces {
		switch surface := f.surface.(type) {
		case surfacegeom.Plane:
			normal := surface.Frame.N()
			if math.Abs(normal.Dot(bar.Z)) > 0.5 && math.Abs(d.mouth.Sub(surface.Frame.Origin()).Dot(normal)) <= 4*pad {
				if d.entry >= 0 {
					return d, errMiss
				}
				d.entry = i
			}
		case surfacegeom.Cylinder:
			off := surface.Origin.Sub(axis)
			if surface.Radius.Base() == hr && off.Sub(ez.Scale(off.Dot(ez))).Len() <= 4*pad {
				d.wall = i
			}
		}
	}
	if d.entry < 0 || d.wall < 0 {
		return d, errMiss
	}
	return d, nil
}

// BuildHole creates the target's topology with the bore's wall and floor, the mouth in the side it enters and the two mouths
// in the crossed hole's wall, which parts it in two. It states volume, area and centroid from the target's own less what
// the bore takes. It builds no mesh.
func BuildHole(ctx context.Context, env topo.Env, p Holes) (*topo.Body, error) {
	d, err := p.drilling()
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
	for i, f := range faces {
		was := p.faces[i]
		if f.Surface != was.surface {
			return nil, errMiss
		}
		f.Origins, f.Upstream = was.origins, was.upstream
	}
	shell := body.Lumps[0].Shells[0]
	tool, cut, frame, radius := p.Crossings[0].Tool, d.cut, d.bore.frame, d.radius
	entry, hole := faces[d.entry], faces[d.wall]
	holeSurface, ok := hole.Surface.(surfacegeom.Cylinder)
	if !ok || len(hole.Loops) != 2 {
		return nil, errMiss
	}
	defect, _, _ := lift(d.bore.prism, 0, 0)
	scale := intervaljet.Up(charge(d.bore.prism, frame, radius) + (frameSlack+4*defect)*body.Centroid.Value.Sub(frame.Origin).Len())

	// The bore runs height from the face to the floor. It takes a whole cylinder of the solid without the hole, less the two
	// cylinders' common part, which the hole took already.
	height := d.bore.height
	disc := pi.Mul(radius.Sq())
	whole := disc.Mul(height)
	volume := read(body.Volume).Sub(whole).Add(cut.Volume)
	area := read(body.Area).Add(intervaljet.Point(2).Mul(pi).Mul(radius).Mul(height)).Sub(cut.ShaftArea).Sub(cut.BoreArea)
	centre := frame.local(body.Centroid.Value.Sub(frame.Origin), scale)
	lever, ok := cut.Moment.Div(cut.Volume)
	if !ok {
		return nil, errMiss
	}
	var moment [3]iv
	half := intervaljet.Point(0.5)
	for k := range moment {
		pad := body.Centroid.Bound.Base()
		moment[k] = centre[k].Add(iv{Lo: -pad, Hi: pad}).Mul(read(body.Volume)).
			Add(cut.Foot[k].Add(lever.Mul(cut.Normal[k])).Mul(cut.Volume))
	}
	// The frame's origin is the end of the bore nearer its tool's Z0.
	moment[2] = moment[2].Sub(whole.Mul(height).Mul(half))

	face := func(area iv, like topo.Face) *topo.Face {
		like.Area, like.AreaBound = state(area)
		like.Body = body
		return topobuild.NewFace(env.Alloc, like)
	}
	// The material is outside both walls.
	boreArea := intervaljet.Point(2).Mul(pi).Mul(radius).Mul(height).Sub(cut.ShaftArea)
	bore := face(boreArea, topo.Face{Surface: tool.Surface, NormalRecord: tool.Normal, Origins: tool.Origins, Reversed: true})
	floor, err := floorOf(ctx, env, tool, Cut{Stops: [2]bool{d.floor == 0, d.floor == 1}}, bore)
	if err != nil {
		return nil, err
	}
	// The body lies on the other side of the floor and of its rim than the tool does.
	rim := floor.Loops[0].CoEdges[0].Edge
	rim.Convex = !rim.Convex && !rim.Tangent
	for _, f := range [2]*topo.Face{bore, floor} {
		use := &f.Loops[0].CoEdges[0]
		use.Forward = !use.Forward
	}
	floor.Reversed, floor.Body = !floor.Reversed, body

	// The mouth on the entry side: the floor's circle moved to that side.
	mouthAt := [3]iv{radius, {}, {}}
	if d.floor == 0 {
		mouthAt[2] = height
	}
	held, bound := frame.world(mouthAt, scale)
	vertex := topobuild.NewVertex(env.Alloc, topo.Vertex{Position: held, Bound: units.Millimeters(bound)})
	round, isArc := rim.Curve.(surfacegeom.Circle3)
	if !isArc {
		return nil, errMiss
	}
	round.Center = d.mouth
	ring := topobuild.NewEdge(env.Alloc, topo.Edge{Curve: round, Start: vertex, End: vertex,
		Length: 2 * math.Pi * radiusOf(d.bore.prism), LengthBound: rim.LengthBound, Faces: []*topo.Face{entry, bore}})
	bore.Loops = append(bore.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true,
		CoEdges: []topo.CoEdge{{Edge: ring, Forward: !bore.Loops[0].CoEdges[0].Forward}}}))
	entry.Loops = append(entry.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{
		CoEdges: []topo.CoEdge{{Edge: ring, Forward: !bore.Loops[1].CoEdges[0].Forward}}}))
	entry.Area, entry.AreaBound = state(faceArea(entry).Sub(disc))

	// The crossed hole's wall parts in two, each its own length from the foot less half of what the bore takes of it.
	around := intervaljet.Point(2).Mul(pi).Mul(cut.Radius)
	var pieces [2]*topo.Face
	for m, long := range [2]iv{cut.Ends[0].Neg(), cut.Ends[1]} {
		pieces[m] = face(around.Mul(long).Sub(cut.BoreArea.Mul(half)), topo.Face{Surface: hole.Surface,
			NormalRecord: hole.NormalRecord, Origins: hole.Origins, Upstream: hole.Upstream, Reversed: true})
	}
	crossed, ok := p.Target.Profile.Holes[p.Crossings[0].Hole].Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return nil, errMiss
	}
	center := crossed.Center
	base, holeAxis := d.hole.Point(center.U, center.V, d.hole.Z0), d.hole.Dir(0, 0, 1)
	for _, loop := range hole.Loops {
		edge := loop.CoEdges[0].Edge
		// The end of the hole's wall nearer its Z1 goes to the piece on that side.
		m := 0
		if edge.Start.Position.Sub(base).Dot(holeAxis) > (d.hole.Z1-d.hole.Z0)/2 {
			m = 1
		}
		pieces[m].Loops = append(pieces[m].Loops, loop)
		for i, f := range edge.Faces {
			if f == hole {
				edge.Faces[i] = pieces[m]
			}
		}
	}
	for m, far := range [2]bool{false, true} {
		if len(pieces[m].Loops) != 1 {
			return nil, errMiss
		}
		edge, ok := mouthEdge(env.Alloc, frame, scale, radius, cut, far, false, mapsOf(p.Target, tool.Prism), tool.Surface, holeSurface, bore, pieces[m])
		if !ok {
			return nil, errMiss
		}
		bore.Loops = append(bore.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: []topo.CoEdge{{Edge: edge, Forward: far}}}))
		pieces[m].Loops = append(pieces[m].Loops, topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: []topo.CoEdge{{Edge: edge, Forward: !far}}}))
	}
	out := make([]*topo.Face, 0, len(faces)+3)
	for i, f := range shell.Faces {
		if i == d.wall {
			out = append(out, pieces[0], pieces[1])
			continue
		}
		out = append(out, f)
	}
	shell.Faces = append(out, bore, floor)
	if !publish(body, frame, scale, volume, area, moment) {
		return nil, errMiss
	}
	if err := chargeMap(body, []prismrecord.Payload{p.Target, tool.Prism}); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, topobuild.ValidateAnalyticMeasurements(body)
}

// Same reports whether p and q record one solid. The records hold an error beside their data, which vet's deepequalerrors
// check refuses; comparing it by value can only make two equal records read as different, and they then take the mesh test.
func (p Holes) Same(q Holes) bool {
	return reflect.DeepEqual(p.Target, q.Target) && reflect.DeepEqual(p.Crossings, q.Crossings) //nolint:govet // see above
}

// Piece tells the two pieces of the crossed hole's wall apart (cutshape.Pieces), by the side of the bore's axis each lies
// on along the hole. No point of a piece is on the other side, so the mean of its edges' ends is not either.
func (p Holes) Piece(f *topo.Face) int {
	tool := p.Crossings[0].Tool.Surface
	for _, was := range p.faces {
		hole, ok := was.surface.(surfacegeom.Cylinder)
		if !ok || !topobuild.SameOrigins(was.origins, f.Origins) {
			continue
		}
		var mean r3.Vec
		ends := 0.0
		for _, loop := range f.Loops {
			for _, c := range loop.CoEdges {
				mean = mean.Add(c.Edge.Start.Position)
				ends++
			}
		}
		if mean.Scale(1/max(ends, 1)).Sub(tool.Origin).Dot(hole.Axis) > 0 {
			return 1
		}
		return 0
	}
	return -1
}

// square reports whether the tool's axis is exactly in target's section plane and exactly square to side. Both are read
// from the recorded frames before their placement, which has to be the same for the two, so a part and its tool turned
// together stay square.
func square(target, tool prismrecord.Payload, side sectionrecord.CurveSegment) bool {
	line, ok := side.(sectionrecord.LineSeg)
	if !ok || !reflect.DeepEqual(target.Xform, tool.Xform) {
		return false
	}
	axis := tool.Frame.N()
	dot := func(a, b r3.Vec) *big.Rat {
		sum := new(big.Rat)
		for _, pair := range [3][2]float64{{a.X, b.X}, {a.Y, b.Y}, {a.Z, b.Z}} {
			x, y := new(big.Rat).SetFloat64(pair[0]), new(big.Rat).SetFloat64(pair[1])
			if x == nil || y == nil {
				return big.NewRat(1, 1) // not a number, so not zero
			}
			sum.Add(sum, x.Mul(x, y))
		}
		return sum
	}
	run := func(from, to float64) *big.Rat {
		return new(big.Rat).Sub(new(big.Rat).SetFloat64(to), new(big.Rat).SetFloat64(from))
	}
	along := dot(axis, target.Frame.U())
	along.Mul(along, run(line.Start.U, line.End.U))
	across := dot(axis, target.Frame.V())
	across.Mul(across, run(line.Start.V, line.End.V))
	return dot(axis, target.Frame.N()).Sign() == 0 && along.Add(along, across).Sign() == 0
}

// signedArea is twice the area within a loop of whole lines, positive where it runs counter-clockwise.
func signedArea(loop sectionrecord.LoopRecord) float64 {
	sum := 0.0
	for _, s := range loop.Segments {
		if line, ok := s.(sectionrecord.LineSeg); ok {
			sum += line.Start.U*line.End.V - line.End.U*line.Start.V
		}
	}
	return sum
}

// HoleDrilling is what the mesh of a Holes record is built from.
type HoleDrilling struct {
	// Model has the bore as its shaft, from the face it enters to its floor, and the crossed hole as its one bore.
	Model Model
	// Entry and Wall are the faces of the target that the bore enters by and that it crosses.
	Entry, Wall int
	// Floor is the end of the shaft that the floor is at: zero at its bottom, one at its top.
	Floor int
}

// Drilling reads the record again for its mesh.
func (p Holes) Drilling() (HoleDrilling, error) {
	d, err := p.drilling()
	if err != nil {
		return HoleDrilling{}, err
	}
	flats := flatsOf(flatsOf(nil, p.Target), p.Crossings[0].Tool.Prism)
	m := Model{Radius: d.radius, Height: d.bore.height, Cuts: []Cut{d.cut}, frame: d.bore.frame,
		scale: charge(d.bore.prism, d.bore.frame, d.radius), flats: flats}
	return HoleDrilling{Model: m, Entry: d.entry, Wall: d.wall, Floor: d.floor}, nil
}
