package massdispatch

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// facesOf reads a BRep's own faces and its blended rims, each a whole circle or a chamfered loop of straight sides
// (agent-docs/multibody-dynamics-design.md §8.9). A record with any other band, or with faces that Faces does not hold, is not read.
func facesOf(p breprecord.Payload) (massmoment.FacesRecord, bool) {
	refuse := massmoment.FacesRecord{}
	if len(p.Faces) == 0 || len(p.Junctions) != 0 || p.BossShell != nil || p.PocketShell != nil || p.InsetRim || p.BoxBevel != nil {
		return refuse, false
	}
	embeds, err := breprecord.Embeds(p.Faces)
	if err != nil {
		return refuse, false
	}
	out := massmoment.FacesRecord{Frame: p.Faces[0].Frame, Transform: p.Xform}
	delta := 0.0
	for i, f := range p.Faces {
		delta = math.Max(delta, proofbound.AbsSumUpper(f.Delta, f.Z0Delta, f.Z1Delta))
		out.Faces = append(out.Faces, massmoment.FaceRecord{Embed: embeds[i], Region: f.Region, Wall: f.Wall,
			Outward: f.Outward, Z0: f.Z0, Z1: f.Z1, Delta: f.Delta, Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta})
	}
	for _, b := range p.LoopBands {
		face := p.Faces[b.Face]
		capLoop := face.Region.Outer
		if b.Loop > 0 {
			capLoop = face.Region.Holes[b.Loop-1]
		}
		if b.Selected != nil || b.Motion.Shift != 0 || b.Motion.Volume != 0 {
			return refuse, false
		}
		sideZ, sideDelta := b.SideLevel(face)
		center, side, ok := wholeCircle(b.Orig)
		capCenter, capRadius, capOK := wholeCircle(capLoop)
		if !ok || !capOK || capCenter != center {
			rim, ok := straightRim(b, capLoop)
			if !ok {
				return refuse, false
			}
			rim.Embed, rim.CapZ, rim.SideZ = embeds[b.Face], face.Z0, sideZ
			rim.Delta = proofbound.AbsSumUpper(delta, sideDelta, b.Setback.DcDelta, proofbound.UlpOf(rim.Delta))
			out.PolyRims = append(out.PolyRims, rim.Counterclockwise())
			continue
		}
		out.Rims = append(out.Rims, massmoment.RimRecord{
			Embed: embeds[b.Face], Center: center, SideRadius: side, CapRadius: capRadius, SideZ: sideZ, CapZ: face.Z0,
			Round: b.Kind == breprecord.BandFillet,
			// The body holds the piece where its rim narrows away from the walls it stands on: at the outer rim of a
			// descending wall and at the foot of a boss, which is a hole of the face around it.
			Void:  (b.Loop == 0) != (b.Sigma < 0),
			Delta: proofbound.AbsSumUpper(delta, sideDelta, b.Setback.DcDelta, proofbound.UlpOf(capRadius)),
		})
	}
	return out, true
}

// straightRim reads a chamfer band whose loop and cap contour are straight edges, edge for edge. The rim's Delta holds the
// largest coordinate of its corners, whose ulp the caller charges.
func straightRim(b breprecord.LoopBand, capLoop sectionrecord.LoopRecord) (massmoment.PolyRimRecord, bool) {
	refuse := massmoment.PolyRimRecord{}
	n := len(b.Orig.Segments)
	if b.Kind != breprecord.BandChamfer || len(capLoop.Segments) != n || n < 3 {
		return refuse, false
	}
	// The void rule is the circular rim's.
	out := massmoment.PolyRimRecord{Void: (b.Loop == 0) != (b.Sigma < 0)}
	for i := range n {
		side, ok := wholeLine(b.Orig.Segments[i])
		next, nextOK := wholeLine(b.Orig.Segments[(i+1)%n])
		top, topOK := wholeLine(capLoop.Segments[i])
		after, afterOK := wholeLine(capLoop.Segments[(i+1)%n])
		if !ok || !nextOK || !topOK || !afterOK || side.End != next.Start || top.End != after.Start {
			return refuse, false
		}
		// Reject a contour whose edge i does not run beside the loop's edge i at the setback.
		du, dv := side.End.U-side.Start.U, side.End.V-side.Start.V
		tu, tv := top.End.U-top.Start.U, top.End.V-top.Start.V
		length, other := math.Hypot(du, dv), math.Hypot(tu, tv)
		gap := math.Abs(du*(top.Start.V-side.Start.V)-dv*(top.Start.U-side.Start.U)) / length
		if !(du*tu+dv*tv > 0) || !(math.Abs(du*tv-dv*tu) <= 1e-9*length*other) ||
			!(math.Abs(gap-b.Setback.Dc) <= 1e-6*b.Setback.Dc) {
			return refuse, false
		}
		out.Side, out.Cap = append(out.Side, side.Start), append(out.Cap, top.Start)
		out.Delta = math.Max(out.Delta, math.Max(math.Max(math.Abs(side.Start.U), math.Abs(side.Start.V)),
			math.Max(math.Abs(top.Start.U), math.Abs(top.Start.V))))
	}
	return out, true
}

// wholeLine reads a whole line segment, walked either way, and states it from the walk's start to its end.
func wholeLine(segment sectionrecord.CurveSegment) (sectionrecord.LineSeg, bool) {
	line, ok := segment.(sectionrecord.LineSeg)
	if ok && line.TStart == 1 && line.TEnd == 0 {
		line.Start, line.End, line.TStart, line.TEnd = line.End, line.Start, 0, 1
	}
	return line, ok && line.TStart == 0 && line.TEnd == 1
}

// blendedPrismOf reads a chamfered prism whose chamfered rims are whole circles.
func blendedPrismOf(p capblend.Payload) (massmoment.BlendedPrism, bool) {
	refuse := massmoment.BlendedPrism{}
	if p.Draft || p.Fillet || p.LoftSource != nil || len(p.DraftKept) != 0 {
		return refuse, false
	}
	out := massmoment.BlendedPrism{Prism: massmoment.PrismRecord{Profile: p.Profile, Frame: p.Frame, Transform: p.Xform,
		Z0: p.Z0, Z1: p.Z1, Z0Delta: p.Z0Delta, Z1Delta: p.Z1Delta}}
	for li, loop := range p.Loops() {
		for _, start := range [2]bool{true, false} {
			setback, level, levelDelta, into := p.End, p.Z1, p.Z1Delta, -1.0
			chamfered := p.EndLoops[li]
			if start {
				setback, level, levelDelta, into = p.Start, p.Z0, p.Z0Delta, 1.0
				chamfered = p.StartLoops[li]
			}
			if !chamfered {
				continue
			}
			center, side, ok := wholeCircle(loop)
			if !ok {
				return refuse, false
			}
			capRadius := side - setback.Dc
			if li > 0 {
				capRadius = side + setback.Dc
			}
			sideZ := level + into*setback.Ds
			out.Rims = append(out.Rims, massmoment.RimRecord{
				Embed: massmoment.OwnAxes(), Center: center, SideRadius: side, CapRadius: capRadius, SideZ: sideZ, CapZ: level,
				Void: li > 0,
				Delta: proofbound.AbsSumUpper(levelDelta, setback.DcDelta, setback.DsDelta,
					proofbound.UlpOf(capRadius), proofbound.UlpOf(sideZ)),
			})
		}
	}
	return out, len(out.Rims) != 0
}

// taperedOf reads a draft whose sections are polygons around at least one whole circular hole the draft keeps upright.
// A draft with no such hole has flat faces only, and its mesh bounds it closer. A draft whose levels or sections carry
// displacements of their own is left to the mesh too.
func taperedOf(p draftrecord.Payload) (massmoment.TaperedRecord, bool) {
	refuse := massmoment.TaperedRecord{}
	if p.HasInset() || p.Rounded != nil || p.Z0Delta != 0 || p.Z1Delta != 0 || len(p.Far.Holes) != len(p.Profile.Holes) {
		return refuse, false
	}
	nearZ, _, farZ, _ := p.Levels()
	out := massmoment.TaperedRecord{Frame: p.Frame, Transform: p.Xform, NearZ: nearZ, FarZ: farZ, Delta: p.FarDelta,
		Near: []sectionrecord.LoopRecord{p.Profile.Outer}, Far: []sectionrecord.LoopRecord{p.Far.Outer}}
	for i, hole := range p.Profile.Holes {
		center, radius, ok := wholeCircle(hole)
		if _, kept := p.Kept[offset2d.DraftWall{Loop: i + 1}]; !ok || !kept {
			out.Near = append(out.Near, hole)
			out.Far = append(out.Far, p.Far.Holes[i])
			continue
		}
		// A radius held in another unit reaches millimetres rounded, so only a millimetre one is read here.
		if circle, ok := hole.Segments[0].(sectionrecord.CircleSeg); !ok || circle.Radius.Unit() != units.Millimeter {
			return refuse, false
		}
		out.Bores = append(out.Bores, massmoment.TaperedBore{Center: center, Radius: radius})
	}
	return out, len(out.Bores) != 0
}

// wholeCircle reads a loop that one whole circle draws.
func wholeCircle(loop sectionrecord.LoopRecord) (center sectionrecord.Point2, radius float64, ok bool) {
	if len(loop.Segments) != 1 {
		return center, 0, false
	}
	circle, ok := loop.Segments[0].(sectionrecord.CircleSeg)
	if !ok || math.Abs(circle.TEnd-circle.TStart) != 1 {
		return center, 0, false
	}
	radius, err := circle.Radius.In(units.Millimeter)
	return circle.Center, radius, err == nil && radius > 0
}

// RimsReadMesh says that b is a BRep whose blended rims are all chamfers and have no exact reading here, so that only a
// mesh reads its mass. A body with a filleted rim is left to the ladder.
func RimsReadMesh(b *topo.Body) bool {
	faces, ok := b.Payload.(breprecord.Payload)
	if !ok || len(faces.LoopBands) == 0 {
		return false
	}
	if _, proven := faces.ProvenShell(); proven {
		return false
	}
	for _, band := range faces.LoopBands {
		if band.Kind != breprecord.BandChamfer {
			return false
		}
	}
	_, ok = facesOf(faces)
	return !ok
}
