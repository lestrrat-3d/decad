package boredshaft

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// KeepRim notes on out, the blend Rim describes of the bored shaft body, what a point query needs to read it exactly.
// It does nothing for any other pair.
func KeepRim(body, out *topo.Body, edge *topo.Edge, setback float64, round bool) {
	shaft, ok := body.Payload.(Payload)
	if !ok {
		return
	}
	payload, ok := out.Payload.(facetedrecord.Payload)
	if !ok {
		return
	}
	rim, ok := shaft.Rim(edge, setback, round)
	if !ok {
		return
	}
	rim.Owner = out
	payload.PointQueryRim = rim
	out.Payload = payload
}

// Rim describes the chamfer of setback, or with round the fillet of that radius, of edge, one of the shaft's end rims.
// ok is false unless p is a whole shaft with bores, edge is the circle where its wall meets one of its caps, and no
// bore's tool reaches the heights the blend cuts.
func (p Payload) Rim(edge *topo.Edge, setback float64, round bool) (*facetedrecord.RimShaft, bool) {
	cu, cv, radius, ok := circle(p.Shaft)
	if !ok || p.host != nil || p.tube != nil || p.joined || !plain(p.Shaft) || !(setback > 0) || !(setback < radius) ||
		!(setback < p.Shaft.Z1-p.Shaft.Z0) || edge == nil || len(edge.Faces) != 2 {
		return nil, false
	}
	held, ok := edge.Curve.(surfacegeom.Circle3)
	if !ok || held.Radius.Base() != radius {
		return nil, false
	}
	wall, cap := edge.Faces[0], edge.Faces[1]
	if _, round := wall.Surface.(surfacegeom.Cylinder); !round {
		wall, cap = cap, wall
	}
	if _, round := wall.Surface.(surfacegeom.Cylinder); !round || !sameOrigins(wall.Origins, p.Origins["side(0,0)"]) {
		return nil, false
	}
	var top bool
	switch {
	case sameOrigins(cap.Origins, p.Origins[provenance.RoleCapEnd]):
		top = true
	case sameOrigins(cap.Origins, p.Origins[provenance.RoleCapStart]):
	default:
		return nil, false
	}
	level := p.Shaft.Z0
	if top {
		level = p.Shaft.Z1
	}
	if held.Center.Sub(p.Shaft.Point(cu, cv, level)).Len() > radius*frameSlack {
		return nil, false
	}
	out := &facetedrecord.RimShaft{Shaft: p.Shaft, Top: top, Setback: setback, Round: round}
	for _, tool := range p.Tools {
		if !p.clearOfRim(tool.Prism, top, setback) {
			return nil, false
		}
		out.Tools = append(out.Tools, tool.Prism)
	}
	return out, true
}

func sameOrigins(a, b []provenance.Ref) bool { return len(a) != 0 && slices.Equal(a, b) }

// clearOfRim reports that tool stays farther than setback from the level of the shaft's end, along the shaft's axis. A
// tool's points lie within its radius of the segment between its two end centres.
func (p Payload) clearOfRim(tool prismrecord.Payload, top bool, setback float64) bool {
	cu, cv, radius, ok := circle(tool)
	su, sv, _, shaftOK := circle(p.Shaft)
	if !ok || !shaftOK {
		return false
	}
	toolDefect, toolOrigin, ok := lift(tool, cu, cv)
	defect, origin, shaftOK := lift(p.Shaft, su, sv)
	if !ok || !shaftOK {
		return false
	}
	base, axis := p.Shaft.Point(su, sv, p.Shaft.Z0), p.Shaft.Dir(0, 0, 1)
	end := p.Shaft.Z0 + setback
	if top {
		end = p.Shaft.Z1 - setback
	}
	for _, z := range [2]float64{tool.Z0, tool.Z1} {
		at := tool.Point(cu, cv, z)
		height := intervaljet.Point(p.Shaft.Z0)
		for _, x := range [3][3]float64{{at.X, base.X, axis.X}, {at.Y, base.Y, axis.Y}, {at.Z, base.Z, axis.Z}} {
			height = height.Add(intervaljet.Point(x[0]).Sub(intervaljet.Point(x[1])).Mul(intervaljet.Point(x[2])))
		}
		scale := math.Abs(at.X) + math.Abs(at.Y) + math.Abs(at.Z) + math.Abs(base.X) + math.Abs(base.Y) + math.Abs(base.Z) +
			math.Abs(z) + radius
		pad := intervaljet.Up(origin + toolOrigin + (defect+toolDefect+frameSlack)*scale + radius*(1+toolDefect))
		if top && !(height.Hi+pad < end) || !top && !(height.Lo-pad > end) {
			return false
		}
	}
	return true
}
