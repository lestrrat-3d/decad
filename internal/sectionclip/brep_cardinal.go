package sectionclip

import (
	"cmp"
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// CardinalBRep traces an exact section of an undisplaced rectilinear
// record away from vertex levels (section-design, Cardinal slices).
func CardinalBRep(ctx context.Context, bp breprecord.Payload, plane r3.Frame) ([]profileRecord, bool) {
	basis := bp.Xform.Basis()
	if !cardinalAxes(basis.EX, basis.EY, basis.EZ) || !cardinalAxes(plane.U(), plane.V(), plane.N()) ||
		bp.InsetRim || bp.CarrierCharge != 0 || len(bp.LoopBands) != 0 || bp.BoxBevel != nil || bp.BossShell != nil || bp.PocketShell != nil {
		return nil, false
	}
	budget := proofbound.NewWorkBudget(ctx)
	next := make(map[planePoint]planePoint)
	var starts []planePoint
	for _, f := range bp.Faces {
		if budget.Step() != nil || f.Delta != 0 || f.Z0Delta != 0 || f.Z1Delta != 0 || !cardinalAxes(f.Frame.U(), f.Frame.V(), f.Frame.N()) {
			return nil, false
		}
		hits, normal, ok := cardinalFaceHits(budget, f, bp.Xform, plane)
		if !ok || len(hits)%2 != 0 {
			return nil, false
		}
		if len(hits) == 0 {
			continue
		}
		tangent := plane.N().Cross(bp.Xform.ApplyDir(normal))
		if tangent == (r3.Vec{}) {
			return nil, false
		}
		du, dv := tangent.Dot(plane.U()), tangent.Dot(plane.V())
		slices.SortFunc(hits, func(a, b planePoint) int {
			if du != 0 {
				return cmp.Compare(du*a.U, du*b.U)
			}
			return cmp.Compare(dv*a.V, dv*b.V)
		})
		for i := 0; i < len(hits); i += 2 {
			a, b := hits[i], hits[i+1]
			if _, seen := next[a]; seen || a == b {
				return nil, false
			}
			next[a] = b
			starts = append(starts, a)
		}
	}
	var loops []loopRecord
	var polygons [][]r3.Vec
	for _, start := range starts {
		if _, ok := next[start]; !ok {
			continue
		}
		var loop loopRecord
		var polygon []r3.Vec
		for p := start; ; {
			q, ok := next[p]
			if !ok || budget.Step() != nil {
				return nil, false
			}
			delete(next, p)
			polygon = append(polygon, r3.Vec{X: p.U, Y: p.V})
			loop.Segments = append(loop.Segments, lineSeg{Start: p, End: q, TEnd: 1})
			if q == start {
				break
			}
			p = q
		}
		polygons = append(polygons, polygon)
		loops = append(loops, loop)
	}
	groups, err := meshslice.Regions(ctx, r3.Vec{}, r3.Vec{Z: 1}, r3.Vec{X: 1}, polygons)
	if err != nil || len(groups) == 0 {
		return nil, false
	}
	out := make([]profileRecord, len(groups))
	used := 0
	for i, g := range groups {
		out[i].Outer = loops[g.Outer]
		for _, h := range g.Holes {
			out[i].Holes = append(out[i].Holes, loops[h])
		}
		used += 1 + len(g.Holes)
	}
	return out, used == len(loops)
}

func cardinalAxes(u, v, n r3.Vec) bool {
	return sectionCardinalDirection(proof.DyVec(u)) && sectionCardinalDirection(proof.DyVec(v)) && sectionCardinalDirection(proof.DyVec(n))
}

// Each crossing edge has constant in-plane coordinates. A vertex on
// the plane or a rounded image leaves the section to another reader.
func cardinalFaceHits(budget *proofbound.WorkBudget, f breprecord.Face, tr r3.Transform, plane r3.Frame) ([]planePoint, r3.Vec, bool) {
	origin := proof.DvSub(proof.DvTransform(tr, proof.DyVec(f.Frame.Origin())), proof.DyVec(plane.Origin()))
	u, v, n := proof.DyVec(tr.ApplyDir(f.Frame.U())), proof.DyVec(tr.ApplyDir(f.Frame.V())), proof.DyVec(tr.ApplyDir(f.Frame.N()))
	point := func(p planePoint, z float64) proof.DyV3 {
		q := proof.DvAdd(origin, proof.DvScale(n, proof.DyOfFinite(z)))
		q = proof.DvAdd(q, proof.DvScale(u, proof.DyOfFinite(p.U)))
		return proof.DvAdd(q, proof.DvScale(v, proof.DyOfFinite(p.V)))
	}
	var hits []planePoint
	edge := func(a, b proof.DyV3) bool {
		axis := proof.DyVec(plane.N())
		x, y := proof.DvDot(a, axis).Sign(), proof.DvDot(b, axis).Sign()
		if x == 0 || y == 0 {
			return false
		}
		if x == y {
			return true
		}
		lu, eu := proof.DvDot(a, proof.DyVec(plane.U())).Float64()
		lv, ev := proof.DvDot(a, proof.DyVec(plane.V())).Float64()
		hits = append(hits, planePoint{U: lu, V: lv})
		return eu && ev
	}
	ends := func(seg curveSegment) (planePoint, planePoint, bool) {
		l, ok := seg.(lineSeg)
		if !ok || (l.Start.U == l.End.U) == (l.Start.V == l.End.V) {
			return planePoint{}, planePoint{}, false
		}
		if l.TStart == 1 && l.TEnd == 0 {
			return l.End, l.Start, true
		}
		return l.Start, l.End, l.TStart == 0 && l.TEnd == 1
	}
	if f.Region != nil {
		for _, loop := range append([]loopRecord{f.Region.Outer}, f.Region.Holes...) {
			for _, seg := range loop.Segments {
				a, b, ok := ends(seg)
				if !ok || budget.Step() != nil || !edge(point(a, f.Z0), point(b, f.Z0)) {
					return nil, r3.Vec{}, false
				}
			}
		}
		normal := f.Frame.N()
		if !f.Outward {
			normal = normal.Scale(-1)
		}
		return hits, normal, true
	}
	a, b, ok := ends(f.Wall)
	if !ok {
		return nil, r3.Vec{}, false
	}
	p, q, r, s := point(a, f.Z0), point(b, f.Z0), point(b, f.Z1), point(a, f.Z1)
	normal := f.Frame.U().Scale(float64(cmp.Compare(b.V, a.V))).Sub(f.Frame.V().Scale(float64(cmp.Compare(b.U, a.U))))
	ok = edge(p, q) && edge(q, r) && edge(r, s) && edge(s, p)
	return hits, normal, ok
}
