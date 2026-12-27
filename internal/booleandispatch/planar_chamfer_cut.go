package booleandispatch

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

type flatFace struct {
	source  *topo.Face
	surface surfacegeom.Plane
	ring    []r3.Vec
	plane   [3]proof.Xpt
	normal  proof.Xpt
}

func planarChamferCut(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if op != meshbool.OpCut || hooks.Ordinary || hooks.Partial == nil {
		return nil, false, nil
	}
	chamfer, ok := a.Payload.(capblend.Payload)
	if !ok || !chamfer.PlainChamfer() || len(chamfer.Profile.Holes) != 0 {
		return nil, false, nil
	}
	tool, ok := b.Payload.(prismrecord.Payload)
	if !ok || tool.SurfaceResult || len(tool.Profile.Holes) != 0 || tool.SectionDelta != 0 ||
		prismrecord.HasInset(tool) || !wholeStraightLoop(chamfer.Profile.Outer) || !wholeStraightLoop(tool.Profile.Outer) {
		return nil, false, nil
	}
	if !overlapsBevelBox(a, b) {
		return nil, false, nil
	}
	targetFaces := readConvexPlanes(a, true)
	if len(targetFaces) == 0 {
		return nil, false, nil
	}
	toolFaces := readConvexPlanes(b, false)
	if len(toolFaces) == 0 {
		return nil, false, nil
	}
	faces, ok := cutConvexPlanes(ctx, targetFaces, toolFaces)
	if !ok {
		return nil, false, ctx.Err()
	}
	body, err := stitchrecord.BuildPlanarBoundary(ctx, env, faces)
	if err != nil {
		return nil, false, ctx.Err()
	}
	*hooks.Partial = true
	return body, true, nil
}

// overlapsBevelBox skips exact clipping when the tool's exact box misses
// every bevel polygon. A tool with a rounded box takes the normal checks.
func overlapsBevelBox(target, tool *topo.Body) bool {
	box := topo.HeldBox(tool)
	if box.Bound.Base() != 0 {
		return true
	}
	for _, f := range topobuild.Faces(target) {
		if !f.FlatPatch || len(f.Loops) != 1 || len(f.Loops[0].CoEdges) == 0 {
			continue
		}
		walk := f.Loops[0].CoEdges
		lo := topobuild.CoEdgeStart(walk[0]).Position
		hi := lo
		for _, ce := range walk[1:] {
			v := topobuild.CoEdgeStart(ce).Position
			lo = r3.Vec{X: min(lo.X, v.X), Y: min(lo.Y, v.Y), Z: min(lo.Z, v.Z)}
			hi = r3.Vec{X: max(hi.X, v.X), Y: max(hi.Y, v.Y), Z: max(hi.Z, v.Z)}
		}
		if meshbool.BoxesOverlap([2]r3.Vec{lo, hi}, [2]r3.Vec{box.Min, box.Max}) {
			return true
		}
	}
	return false
}

func wholeStraightLoop(loop sectionrecord.LoopRecord) bool {
	return len(loop.Segments) <= 12 && !slices.ContainsFunc(loop.Segments, func(seg sectionrecord.CurveSegment) bool {
		line, ok := seg.(sectionrecord.LineSeg)
		return !ok || !prismcells.WholeSegmentRange(line.TStart, line.TEnd)
	})
}

// readConvexPlanes takes the planes through the exact corners of a convex
// polyhedron. Built chamfer patches state that their true boundaries are
// straight and planar even when their descriptive frame carries a tilt.
func readConvexPlanes(body *topo.Body, chamfer bool) []flatFace {
	lumps := body.ReadLumps()
	if len(lumps) != 1 || len(lumps[0].Shells) != 1 {
		return nil
	}
	shell := lumps[0].Shells[0]
	if shell.Open || len(shell.Faces) > 24 {
		return nil
	}
	var faces []flatFace
	corners := map[r3.Vec]proof.Xpt{}
	for _, f := range shell.Faces {
		tag, plane := f.Surface.(surfacegeom.Plane)
		if !plane || f.DenotationMayDiffer || f.InsetPlane || len(f.Loops) != 1 ||
			f.NormalBound != 0 && (!chamfer || !f.FlatPatch) {
			return nil
		}
		face := flatFace{source: f, surface: tag}
		for _, ce := range f.Loops[0].CoEdges {
			v := topobuild.CoEdgeStart(ce)
			if _, line := ce.Edge.Curve.(surfacegeom.Line3); !line || v.Bound.Base() != 0 {
				return nil
			}
			if _, found := corners[v.Position]; !found {
				corners[v.Position] = proof.XptOf(v.Position)
			}
			face.ring = append(face.ring, v.Position)
		}
		if len(face.ring) < 3 || len(face.ring) > 24 {
			return nil
		}
		for i := range face.plane {
			face.plane[i] = corners[face.ring[i]]
		}
		n := proof.Xcross(proof.Xsub(face.plane[1], face.plane[0]), proof.Xsub(face.plane[2], face.plane[0]))
		held := tag.Frame.N()
		if f.Reversed {
			held = held.Scale(-1)
		}
		if proof.XdotSign(n, proof.XptOf(held)) <= 0 {
			slices.Reverse(face.ring)
			face.plane[1], face.plane[2] = face.plane[2], face.plane[1]
			n = proof.Xcross(proof.Xsub(face.plane[1], face.plane[0]), proof.Xsub(face.plane[2], face.plane[0]))
		}
		if proof.XdotSign(n, proof.XptOf(held)) <= 0 {
			return nil
		}
		face.normal = n
		faces = append(faces, face)
	}
	for _, f := range faces {
		strict := false
		for _, x := range corners {
			sign := proof.XdotDiffSign(f.normal, x, f.plane[0])
			if sign > 0 {
				return nil
			}
			strict = strict || sign < 0
		}
		for i, p := range f.ring {
			q, r := f.ring[(i+1)%len(f.ring)], f.ring[(i+2)%len(f.ring)]
			turn := proof.Xcross(proof.Xsub(corners[q], corners[p]), proof.Xsub(corners[r], corners[q]))
			if proof.XdotSign(f.normal, turn) <= 0 ||
				proof.XdotDiffSign(f.normal, corners[p], f.plane[0]) != 0 {
				return nil
			}
		}
		if !strict {
			return nil
		}
	}
	return faces
}

func cutConvexPlanes(ctx context.Context, a, b []flatFace) ([]*topo.Face, bool) {
	var out []*topo.Face
	bevels := 0
	for _, f := range a {
		inside, ok := clipFlatFace(f, b)
		if !ok || ctx.Err() != nil {
			return nil, false
		}
		var rings [][]r3.Vec
		if len(inside) == 0 {
			rings = [][]r3.Vec{f.ring}
		} else {
			if f.source.FlatPatch {
				bevels++
				if bevels > 1 {
					return nil, false
				}
			}
			rings, ok = subtractConvexRing(f.ring, inside)
			if !ok {
				return nil, false
			}
		}
		for _, ring := range rings {
			face, ok := f.build(ring, false)
			if !ok {
				return nil, false
			}
			out = append(out, face)
		}
	}
	if bevels != 1 {
		return nil, false
	}
	before := len(out)
	for _, f := range b {
		inside, ok := clipFlatFace(f, a)
		if !ok || ctx.Err() != nil {
			return nil, false
		}
		if len(inside) != 0 {
			face, ok := f.build(inside, true)
			if !ok {
				return nil, false
			}
			out = append(out, face)
		}
	}
	return out, len(out) > before
}

// clipFlatFace intersects a convex polygon with 3D half-spaces. Exact
// homogeneous crossings give the same corner to both incident faces, without
// a weld tolerance. Coplanar faces and non-representable corners keep the
// ordinary cut.
func clipFlatFace(face flatFace, solid []flatFace) ([]r3.Vec, bool) {
	ring := make([]proof.Xpt, len(face.ring))
	for i, v := range face.ring {
		ring[i] = proof.XptOf(v)
	}
	for _, bound := range solid {
		if len(ring) == 0 {
			return nil, true
		}
		if proof.XdotDiffSign(bound.normal, face.plane[0], bound.plane[0]) == 0 &&
			zeroPoint(proof.Xcross(face.normal, bound.normal)) {
			return nil, false
		}
		var next []proof.Xpt
		prev := ring[len(ring)-1]
		prevValue := planeValue(bound, prev)
		for _, x := range ring {
			value := planeValue(bound, x)
			if prevValue.Sign()*value.Sign() < 0 {
				crossing := proof.XplaneCrossing(prev, x, prevValue, value)
				next = append(next, proof.Xpt(proof.XhpCanon(proof.Xhp(crossing))))
			}
			if value.Sign() <= 0 {
				next = append(next, x)
			}
			prev, prevValue = x, value
		}
		ring = next
	}
	if len(ring) == 0 {
		return nil, true
	}
	if len(ring) < 3 {
		return nil, false
	}
	points := make([]r3.Vec, len(ring))
	for i, x := range ring {
		v := x.Vec()
		if !proofbound.FiniteVec(v) || !proof.XptDenotes(x, v) {
			return nil, false
		}
		points[i] = v
	}
	return points, true
}

func planeValue(f flatFace, p proof.Xpt) *big.Int {
	value := proof.XdotNum(f.normal, p)
	value.Mul(value, f.plane[0].W)
	base := proof.XdotNum(f.normal, f.plane[0])
	return value.Sub(value, base.Mul(base, p.W))
}

func zeroPoint(p proof.Xpt) bool {
	return p.X.Sign() == 0 && p.Y.Sign() == 0 && p.Z.Sign() == 0
}

// subtractConvexRing cancels oriented edges of a face and the reversed
// boundary of its contained clipping. Splitting the outer edges at the
// already constructed 3D corners makes shared spans cancel exactly. Each
// returned ring surrounds one surviving face piece.
func subtractConvexRing(outer, inner []r3.Vec) ([][]r3.Vec, bool) {
	type edge struct{ from, to r3.Vec }
	edges := make([]edge, 0, len(outer)+len(inner))
	for i, p := range outer {
		q := outer[(i+1)%len(outer)]
		at := []r3.Vec{p}
		for _, v := range inner {
			if strictlyOnSegment(p, q, v) {
				at = append(at, v)
			}
		}
		dir := proof.Xsub(proof.XptOf(q), proof.XptOf(p))
		slices.SortFunc(at, func(a, b r3.Vec) int {
			return proof.XdotDiffSign(dir, proof.XptOf(a), proof.XptOf(b))
		})
		at = append(at, q)
		for j := 1; j < len(at); j++ {
			edges = append(edges, edge{at[j-1], at[j]})
		}
	}
	for i, p := range inner {
		q := inner[(i+1)%len(inner)]
		if shared := slices.Index(edges, edge{p, q}); shared >= 0 {
			edges = slices.Delete(edges, shared, shared+1)
			continue
		}
		edges = append(edges, edge{q, p})
	}
	next := make(map[r3.Vec]r3.Vec, len(edges))
	for _, e := range edges {
		if _, repeated := next[e.from]; repeated || e.from == e.to {
			return nil, false
		}
		next[e.from] = e.to
	}
	var rings [][]r3.Vec
	for _, e := range edges {
		start := e.from
		p := start
		if _, pending := next[p]; !pending {
			continue
		}
		var ring []r3.Vec
		for {
			q, exists := next[p]
			if !exists {
				return nil, false
			}
			delete(next, p)
			ring = append(ring, p)
			p = q
			if p == start {
				break
			}
		}
		rings = append(rings, ring)
	}
	return rings, true
}

func strictlyOnSegment(a, b, p r3.Vec) bool {
	x, y, v := proof.XptOf(a), proof.XptOf(b), proof.XptOf(p)
	ab, ax := proof.Xsub(y, x), proof.Xsub(v, x)
	return zeroPoint(proof.Xcross(ab, ax)) && proof.XdotSign(ab, ax) > 0 &&
		proof.XdotDiffSign(ab, v, y) < 0
}

func (f flatFace) build(ring []r3.Vec, flip bool) (*topo.Face, bool) {
	if len(ring) < 3 {
		return nil, false
	}
	var twiceArea big.Rat
	for i, p := range ring {
		q := ring[(i+1)%len(ring)]
		cross := proof.Xcross(proof.XptOf(p), proof.XptOf(q))
		twiceArea.Add(&twiceArea, proof.XdotRat(cross, f.normal))
	}
	if twiceArea.Sign() <= 0 {
		// A separately enclosed hole lies on a reversed ring.
		return nil, false
	}
	areaSquared := new(big.Rat).Mul(&twiceArea, &twiceArea)
	normalSquared := proof.XdotRat(f.normal, f.normal)
	areaSquared.Quo(areaSquared, normalSquared.Mul(normalSquared, big.NewRat(4, 1)))
	low, high := proofbound.RatSqrtDown(areaSquared), proofbound.RatSqrtUp(areaSquared)
	if !(low > 0) || math.IsInf(high, 0) {
		return nil, false
	}
	plane := f.surface
	if !zeroPoint(proof.Xcross(f.normal, proof.XptOf(plane.Frame.N()))) ||
		proof.XdotDiffSign(f.normal, proof.XptOf(plane.Frame.Origin()), f.plane[0]) != 0 {
		return nil, false
	}
	areaBound := proofbound.RatFloatUp(new(big.Rat).Sub(proof.FloatRat(high), proof.FloatRat(low)))
	face := &topo.Face{Surface: plane, Area: low, AreaBound: areaBound,
		Reversed: f.source.Reversed != flip, Origins: f.source.Origins, Upstream: f.source.Upstream}
	vertices := make([]*topo.Vertex, len(ring))
	for i, p := range ring {
		vertices[i] = &topo.Vertex{Position: p}
	}
	uses := make([]topo.CoEdge, len(ring))
	for i, p := range ring {
		j := (i + 1) % len(ring)
		length, bound := loftmesh.EdgeLength(p, ring[j], 0)
		if !(length > 0) || math.IsInf(bound, 0) {
			return nil, false
		}
		edge := &topo.Edge{Start: vertices[i], End: vertices[j], Curve: surfacegeom.Line3{},
			Length: length, LengthBound: bound, Faces: []*topo.Face{face}}
		uses[i] = topo.CoEdge{Edge: edge, Forward: true}
	}
	face.Loops = []*topo.Loop{{Outer: true, CoEdges: topobuild.LoftLoopCoedges(uses, flip)}}
	return face, true
}
