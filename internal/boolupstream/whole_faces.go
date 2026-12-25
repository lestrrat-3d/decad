package boolupstream

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// AttachWhole records on result, a union built as one stack, every origin of the
// source faces each of its faces lies on (agent-docs/prism-boolean-design.md
// Part G §3 "Names of displaced round prisms"). sources are the operands and
// partial unions of them. No outline may cut another, so a face of result has the
// whole outline of the source face it lies on. A swept face takes the origins of
// each source wall over the same recorded segment that spans its height, and a
// planar face those of each source face on its exact plane and side with the same
// outer outline.
//
// Outlines are compared by the points their records give, bit for bit and never by
// distance. ok=false attaches nothing: a face of result has no source, or a source
// wall has no face in result, as where a frame rounds the points of one outline
// differently. It returns ctx.Err() when ctx is canceled.
func AttachWhole(ctx context.Context, result *topo.Body, sources []*topo.Body) (bool, error) {
	bp, ok := result.Payload.(breprecord.Payload)
	if !ok {
		return false, nil
	}
	first := slices.IndexFunc(bp.Faces, func(f breprecord.Face) bool { return !flatWall(f) })
	if first < 0 {
		return false, nil
	}
	base := prismrecord.Payload{Frame: bp.Faces[first].Frame, Xform: bp.Xform}
	rims, levels, walls := map[rim][]*topo.Face{}, map[float64]struct{}{}, map[*topo.Face]bool{}
	for _, source := range sources {
		if err := ctx.Err(); err != nil {
			return false, err
		}
		for _, g := range facesOf(source) {
			if g.CapRecord == nil {
				walls[g] = false
			} else if g.CapRecord.Xform != base.Xform {
				return false, nil
			} else {
				levels[heightIn(base.Frame, g.CapRecord)] = struct{}{}
			}
			for _, loop := range g.Loops {
				for _, use := range loop.CoEdges {
					r, ok := edgeRim(use.Edge)
					if !ok {
						return false, nil
					}
					rims[r] = append(rims[r], g)
				}
			}
		}
	}
	faces := map[string]*topo.Face{}
	for _, f := range facesOf(result) {
		if len(f.Origins) == 1 {
			faces[f.Origins[0].Role] = f
		}
	}
	var table topo.UpstreamRoles
	for _, record := range bp.Faces {
		if err := ctx.Err(); err != nil {
			return false, err
		}
		f := faces[record.Role]
		if f == nil || !flatWall(record) && record.Frame != base.Frame {
			return false, nil
		}
		var on []*topo.Face
		switch {
		case flatWall(record):
			on, ok = sourceFlatWalls(f, rims)
		case record.Planar():
			on, ok = sourceCaps(base, record, f, rims)
		default:
			on, ok = sourceWalls(base, record, rims, levels)
		}
		if !ok || len(on) == 0 {
			return false, nil
		}
		entry := topo.UpstreamEntry{Roles: []string{record.Role}}
		for _, g := range on {
			if _, wall := walls[g]; wall {
				walls[g] = true
			}
			entry.Origins = append(entry.Origins, g.AllOrigins()...)
		}
		table = append(table, entry)
	}
	for _, met := range walls {
		if !met {
			return false, nil
		}
	}
	attach(result, table)
	return true, nil
}

// heightIn is the height of record's plane above ref's.
func heightIn(ref r3.Frame, record *topo.CapRecord) float64 {
	if record.Frame == ref {
		return record.Z
	}
	return ref.ToLocal(record.Frame.ToWorld(r3.Vec{Z: record.Z})).Z
}

// rim is one line, arc or whole circle by its points. from and to are the ends of
// a line, in a fixed order, or of an arc swept counter-clockwise about axis, so the
// two arcs of one circle between the same ends differ. centre and radius are a
// circle's or an arc's, and axis an arc's.
type rim struct {
	from, to, centre, axis r3.Vec
	radius                 float64
}

func before(a, b r3.Vec) bool {
	return a.X < b.X || a.X == b.X && (a.Y < b.Y || a.Y == b.Y && a.Z < b.Z)
}

func openRim(a, b r3.Vec) rim {
	if before(b, a) {
		a, b = b, a
	}
	return rim{from: a, to: b}
}

// arcRim is the arc from a to b counter-clockwise about axis. The same arc read
// from b to a about the opposite axis gives the same rim.
func arcRim(centre, axis r3.Vec, radius float64, a, b r3.Vec) rim {
	if before(axis, r3.Vec{}) {
		axis, a, b = axis.Scale(-1), b, a
	}
	return rim{from: a, to: b, centre: centre, axis: axis, radius: radius}
}

func edgeRim(e *topo.Edge) (rim, bool) {
	switch c := e.Curve.(type) {
	case surfacegeom.Circle3:
		return rim{centre: c.Center, radius: c.Radius.Base()}, true
	case surfacegeom.Line3:
		return openRim(e.Start.Position, e.End.Position), true
	case surfacegeom.Arc3:
		return arcRim(c.Center, c.Axis, c.Radius.Base(), e.Start.Position, e.End.Position), true
	default:
		return rim{}, false
	}
}

// segmentRim is the rim base states for a recorded line, whole arc or whole circle
// at z. An arc's radius is the one boundarywalk reads from its record.
func segmentRim(base prismrecord.Payload, segment sectionrecord.CurveSegment, z float64) (rim, bool) {
	switch s := segment.(type) {
	case sectionrecord.CircleSeg:
		return rim{centre: base.Point(s.Center.U, s.Center.V, z), radius: math.Abs(s.Radius.Base())}, true
	case sectionrecord.LineSeg:
		return openRim(base.Point(s.Start.U, s.Start.V, z), base.Point(s.End.U, s.End.V, z)), true
	case sectionrecord.ArcSeg:
		axis := base.Dir(0, 0, 1)
		if base.Reflected() {
			axis = axis.Scale(-1)
		}
		return arcRim(base.Point(s.Center.U, s.Center.V, z), axis, math.Hypot(s.Start.U-s.Center.U, s.Start.V-s.Center.V),
			base.Point(s.Start.U, s.Start.V, z), base.Point(s.End.U, s.End.V, z)), true
	default:
		return rim{}, false
	}
}

// sourceWalls lists the source walls over record's segment that span its height.
func sourceWalls(base prismrecord.Payload, record breprecord.Face, rims map[rim][]*topo.Face, levels map[float64]struct{}) ([]*topo.Face, bool) {
	type span struct{ lo, hi float64 }
	spans := map[*topo.Face]span{}
	var met []*topo.Face
	for z := range levels {
		r, ok := segmentRim(base, record.Wall, z)
		if !ok {
			return nil, false
		}
		for _, g := range rims[r] {
			if g.CapRecord != nil {
				continue
			}
			s, seen := spans[g]
			if !seen {
				s = span{lo: z, hi: z}
				met = append(met, g)
			}
			spans[g] = span{lo: min(s.lo, z), hi: max(s.hi, z)}
		}
	}
	var on []*topo.Face
	for _, g := range met {
		if s := spans[g]; s.lo <= record.Z0 && record.Z1 <= s.hi {
			on = append(on, g)
		}
	}
	return on, true
}

// sourceCaps lists the source faces on f's exact plane and side whose outer loop
// is record's.
func sourceCaps(base prismrecord.Payload, record breprecord.Face, f *topo.Face, rims map[rim][]*topo.Face) ([]*topo.Face, bool) {
	plane, ok := capplane.OfFace(f)
	if !ok {
		return nil, false
	}
	side, ok := outwardSense(plane, f)
	if !ok {
		return nil, false
	}
	outline := map[rim]struct{}{}
	var first rim
	for i, segment := range record.Region.Outer.Segments {
		r, ok := segmentRim(base, segment, record.Z0)
		if !ok {
			return nil, false
		}
		if i == 0 {
			first = r
		}
		outline[r] = struct{}{}
	}
	var on []*topo.Face
	for _, g := range rims[first] {
		own, ok := capplane.OfFace(g)
		if !ok || !own.Same(plane) || !outerIs(g, outline) {
			continue
		}
		if s, ok := outwardSense(plane, g); ok && s == side {
			on = append(on, g)
		}
	}
	return on, true
}

// flatWall reports whether record is a wall over a straight segment, which a
// stacked build records as a region in the wall's own frame.
func flatWall(record breprecord.Face) bool {
	return record.Planar() && record.Sweep != r3.Vec{}
}

// sourceFlatWalls lists the source walls whose outer loop is that of f, a flat
// wall. Two walls of one outline with their outer sides opposed would leave no
// face there in a union, so the outline settles the side too.
func sourceFlatWalls(f *topo.Face, rims map[rim][]*topo.Face) ([]*topo.Face, bool) {
	outline := map[rim]struct{}{}
	var first rim
	for _, loop := range f.Loops {
		if !loop.Outer {
			return nil, false
		}
		for _, use := range loop.CoEdges {
			r, ok := edgeRim(use.Edge)
			if !ok {
				return nil, false
			}
			if len(outline) == 0 {
				first = r
			}
			outline[r] = struct{}{}
		}
	}
	var on []*topo.Face
	for _, g := range rims[first] {
		if g.CapRecord == nil && outerIs(g, outline) {
			on = append(on, g)
		}
	}
	return on, true
}

// outerIs reports whether g's outer loop has the rims of outline and no other.
func outerIs(g *topo.Face, outline map[rim]struct{}) bool {
	for _, loop := range g.Loops {
		if !loop.Outer {
			continue
		}
		if len(loop.CoEdges) != len(outline) {
			return false
		}
		for _, use := range loop.CoEdges {
			r, ok := edgeRim(use.Edge)
			if _, in := outline[r]; !ok || !in {
				return false
			}
		}
		return true
	}
	return false
}
