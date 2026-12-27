package breploop

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// EdgeBlendsMeet reports the first face that may meet what the straight edge blends change, among the faces their own
// audits do not read: every face but each edge's two sides and two ends (agent-docs/modify-design.md Part G §4.3a).
// What one blend changes lies in the triangle between its edge and its two feet, swept along the edge; a fillet changes
// only the part of it outside its circle.
func EdgeBlendsMeet(bp breprecord.Payload, topology *breprecord.Topology, blends []*breprecord.EdgeBlend) (int, bool) {
	read := map[int]struct{}{}
	wedges := make([]edgeWedge, 0, len(blends))
	scale := 0.0
	for _, eb := range blends {
		read[eb.Adj[0]], read[eb.Adj[1]] = struct{}{}, struct{}{}
		read[eb.End[0].Face], read[eb.End[1].Face] = struct{}{}, struct{}{}
		end, blend := eb.End[0], eb.Blend[0]
		face, embed := bp.Faces[end.Face], topology.Embeds[end.Face]
		w := edgeWedge{axis: eb.Axis, lo: math.Min(eb.V[0][eb.Axis], eb.V[1][eb.Axis]),
			hi: math.Max(eb.V[0][eb.Axis], eb.V[1][eb.Axis]), reach: proofbound.AbsSumUpper(face.Delta, face.Z0Delta, face.Z1Delta)}
		cross := func(p [3]float64) [2]float64 { return [2]float64{p[(eb.Axis+1)%3], p[(eb.Axis+2)%3]} }
		for i, end := range eb.End {
			f, e := bp.Faces[end.Face], topology.Embeds[end.Face]
			w.exactEnd[i] = e.Axis[2] == eb.Axis && f.Z0Delta == 0 && e.Canon(0, 0, f.Z0)[eb.Axis] == eb.V[i][eb.Axis]
		}
		if eb.V[0][eb.Axis] > eb.V[1][eb.Axis] {
			w.exactEnd[0], w.exactEnd[1] = w.exactEnd[1], w.exactEnd[0]
		}
		w.corner = cross(eb.V[0])
		for j := range 2 {
			foot, _ := breprecord.FootOf(end, blend, j)
			w.feet[j] = cross(embed.Canon(foot.U, foot.V, face.Z0))
		}
		if arc, ok := blend.Connector.(sectionrecord.ArcSeg); ok {
			w.round, w.center = true, cross(embed.Canon(arc.Center.U, arc.Center.V, face.Z0))
			w.radius = math.Hypot(w.feet[0][0]-w.center[0], w.feet[0][1]-w.center[1])
		}
		for _, v := range eb.V {
			scale = max(scale, math.Abs(v[0]), math.Abs(v[1]), math.Abs(v[2]))
		}
		wedges = append(wedges, w)
	}
	return firstMet(bp, topology, read, func(fi int, box refBox, moved float64, _ radialBounds, _ *sweptCircle) bool {
		face, embed := bp.Faces[fi], topology.Embeds[fi]
		for _, w := range wedges {
			// Section displacement is transverse to the sweep. Only exact levels
			// on the same axis can prove that a face merely touches a swept end.
			exactLevels := embed.Axis[2] == w.axis && face.Z0Delta == 0 && face.Z1Delta == 0
			if exactLevels && (w.exactEnd[0] && box.hi[w.axis] <= w.lo || w.exactEnd[1] && box.lo[w.axis] >= w.hi) {
				continue
			}
			if !w.clears(box, proofbound.AbsSumUpper(moved, w.reach, 1e-9*(1+scale))) {
				return false
			}
		}
		return true
	})
}

// edgeWedge is the corner one straight edge blend changes, in the plane across the edge.
type edgeWedge struct {
	axis     int
	lo, hi   float64
	corner   [2]float64
	feet     [2][2]float64
	round    bool
	center   [2]float64
	radius   float64
	reach    float64
	exactEnd [2]bool
}

// clears reports that nothing in box meets what the blend changes, by more than margin.
func (w edgeWedge) clears(box refBox, margin float64) bool {
	if box.hi[w.axis] < w.lo-margin || box.lo[w.axis] > w.hi+margin {
		return true
	}
	p, q := (w.axis+1)%3, (w.axis+2)%3
	poly := [][2]float64{{box.lo[p], box.lo[q]}, {box.hi[p], box.lo[q]}, {box.hi[p], box.hi[q]}, {box.lo[p], box.hi[q]}}
	tri := [3][2]float64{w.corner, w.feet[0], w.feet[1]}
	for i := range 3 {
		from, to, third := tri[i], tri[(i+1)%3], tri[(i+2)%3]
		du, dv := to[0]-from[0], to[1]-from[1]
		length := math.Hypot(du, dv)
		nu, nv := -dv/length, du/length
		side := nu*(third[0]-from[0]) + nv*(third[1]-from[1])
		if length <= margin || math.Abs(side) <= margin {
			return false
		}
		if side < 0 {
			nu, nv = -nu, -nv
		}
		poly = clipHalfPlane(poly, func(x [2]float64) float64 { return nu*(x[0]-from[0]) + nv*(x[1]-from[1]) + margin })
		if len(poly) == 0 {
			return true
		}
	}
	if !w.round {
		return false
	}
	for _, x := range poly {
		if !(math.Hypot(x[0]-w.center[0], x[1]-w.center[1]) < w.radius-margin) {
			return false
		}
	}
	return true
}

// clipHalfPlane keeps the part of poly where height is not negative.
func clipHalfPlane(poly [][2]float64, height func([2]float64) float64) [][2]float64 {
	var out [][2]float64
	for i, a := range poly {
		b := poly[(i+1)%len(poly)]
		ha, hb := height(a), height(b)
		if ha >= 0 {
			out = append(out, a)
		}
		if ha*hb < 0 {
			t := ha / (ha - hb)
			out = append(out, [2]float64{a[0] + t*(b[0]-a[0]), a[1] + t*(b[1]-a[1])})
		}
	}
	return out
}
