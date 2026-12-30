package loftrecord

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file adapts the flat-triangle assembly in internal/loftmesh and builds
// the Body topology over it.
//
// loftmesh.Assemble produces the vertex and triangle sets — two triangles per
// wall cell, plus a triangulated cap at each end — and BuildTopology turns
// them into faces, loops, coedges and edges. Every face here is planar
// BECAUSE the triangles are the thing actually built: the curved solid the
// paired sections denote is reached through the payload's proven
// displacement, never by publishing a ruled patch nothing constructed. See
// agent-docs/loft-design.md §5.1 and §7.

// buildWallFace builds one wall triangle's Face (§7's lower/upper wall
// triangle row): its own Plane, its own proven area bracket
// (internal/loftmesh/loft_moments.go's loftmesh.WallTriangleArea, the identical bracket the mass
// accumulator sums), and its side(i,j,k) role. A placed triangle (delta > 0,
// §12 PR 2a) widens that bracket by internal/proofbound/bounds.go's proofbound.PerturbedTriangleAreaAllow,
// the same per-triangle correction the mass accumulator sums into Area's own
// bound.
func buildWallFace(env topo.Env, body *topo.Body, verts []r3.Vec, tri [3]int, i, j, side int, delta float64, area *loftmesh.WallArea) (*topo.Face, error) {
	surf, err := topobuild.PlaneFromTriangle(verts, tri)
	if err != nil {
		return nil, err
	}
	a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
	u := proofarith.Xsub(proofarith.XptOf(b), proofarith.XptOf(a))
	v := proofarith.Xsub(proofarith.XptOf(c), proofarith.XptOf(a))
	lo, hi := loftmesh.WallTriangleArea(u, v)
	if area != nil {
		*area = loftmesh.WallArea{Lo: lo, Hi: hi}
	}
	areaBound := proofbound.UpRound(hi - lo)
	if delta > 0 {
		areaBound = proofbound.AbsSumUpper(areaBound, proofbound.PerturbedTriangleAreaAllow(a, b, c, delta))
	}
	return topobuild.NewFace(env.Alloc, topo.Face{
		Area:      lo,
		AreaBound: areaBound,
		Surface:   surf,
		Origins:   []provenance.Ref{{Producer: env.Ref, Role: fmt.Sprintf("side(%d,%d,%d)", i, j, side)}},
		Body:      body,
	}), nil
}

// chargeCapMaps widens each cap's area bound by its section's map charge and
// returns the two stretches, section 0's first. A cap reads its area from the
// plane-local shoelace polygon, while the cap the record denotes is that
// polygon's image under B·[U V], the section frame's held U and V and the
// placement's held basis read as exact rationals (massmoment.PlaneMap). r3
// keeps that map orthonormal only to rounding, and a placement composed with
// r3.Transform.Then drifts further, so the image's area is the shoelace area
// times a factor within the map's Stretch of 1 (agent-docs/loft-design.md §8).
// The wall triangles read their areas from the placed vertices and need no
// such charge. An exactly orthonormal map leaves both caps unchanged.
func chargeCapMaps(pl Payload, capStart, capEnd *topo.Face) ([2]float64, error) {
	var stretch [2]float64
	for i, end := range []struct {
		face  *topo.Face
		frame r3.Frame
	}{{capStart, pl.Frame0}, {capEnd, pl.Frame1}} {
		// Such a map is exactly orthonormal: its charge is zero.
		if pl.Xform == r3.Identity() && unitAxes(end.frame.U(), end.frame.V()) {
			continue
		}
		l, err := massmoment.PlaneMap(end.frame, pl.Xform)
		if err != nil {
			return stretch, err
		}
		c, err := massmoment.MapChargeOf(l)
		if err != nil {
			return stretch, err
		}
		end.face.AreaBound = c.AreaOf(proofbound.MeasuredScalar(end.face.Area, end.face.AreaBound)).Bound
		stretch[i] = c.Stretch
	}
	return stretch, nil
}

// unitAxes reports whether u and v lie exactly along two different coordinate
// axes, each with length one.
func unitAxes(u, v r3.Vec) bool {
	axis := func(a r3.Vec) int {
		switch {
		case math.Abs(a.X) == 1 && a.Y == 0 && a.Z == 0:
			return 1
		case a.X == 0 && math.Abs(a.Y) == 1 && a.Z == 0:
			return 2
		case a.X == 0 && a.Y == 0 && math.Abs(a.Z) == 1:
			return 3
		}
		return 0
	}
	i, j := axis(u), axis(v)
	return i != 0 && j != 0 && i != j
}

// chargeCapCurves widens each cap's area bound by how far the area its held
// chords enclose can lie from the area its recorded curves enclose: that cap's
// own shares of the chord tube (loftmesh.LoftChordedAllow.CapShares), scaled by
// the cap's section map (agent-docs/loft-design.md §8). holesExact says the hole
// loops' areas were already read from their recorded circles.
func chargeCapCurves(caps [2]*topo.Face, shares [][2]float64, stretch [2]float64, holesExact bool) {
	for end, face := range caps {
		tube := 0.0
		for loop, share := range shares {
			if holesExact && loop > 0 {
				break
			}
			if share[end] > 0 {
				tube = proofbound.AbsSumUpper(tube, share[end])
			}
		}
		if tube > 0 {
			face.AreaBound = proofbound.AbsSumUpper(face.AreaBound,
				proofbound.ProductUpper(proofbound.AbsSumUpper(1, stretch[end]), tube))
		}
	}
}

// BuildTopology builds the B-rep topology from the assembled, globally
// oriented triangle set (agent-docs/loft-design.md §5/§7): real Vertex/Edge/Loop/
// Face objects sharing indices with the assembly's own vertex table. Every
// edge bounds exactly two faces by construction (§5's four edge families:
// bottom rim, top rim, diagonal, rung), and every cap-boundary edge opposes
// its incident wall edge, the standard two-manifold convention.
//
// Every loop this builds is stated in §5's LOCAL vertex order and then passed
// through topobuild.LoftLoopCoedges, which is what carries the assembly's own
// whole-shell reversal into the directed boundary each face publishes. A walk
// emitted without it agrees with its face's Plane on one axial spelling of a
// section pair and opposes it on the mirror.
func BuildTopology(ctx context.Context, env topo.Env, body *topo.Body, a loftmesh.Assembly, cap0Rat, cap1Rat *big.Rat) (*topo.Face, *topo.Face, []*topo.Face, []loftmesh.WallArea, error) {
	vertexObjs := make([]*topo.Vertex, len(a.Verts))
	for i, p := range a.Verts {
		vertexObjs[i] = topobuild.LoftVertex(env.Alloc, p, a.Delta)
	}

	loopCount := len(a.VIdx)
	lowerTri := make([][][3]int, loopCount)
	upperTri := make([][][3]int, loopCount)
	for i := range a.VIdx {
		lowerTri[i] = make([][3]int, len(a.VIdx[i]))
		upperTri[i] = make([][3]int, len(a.VIdx[i]))
	}
	for k := range a.Walls {
		i, j := a.Cell[k][0], a.Cell[k][1]
		if a.Side[k] == 0 {
			lowerTri[i][j] = a.Tris[k]
		} else {
			upperTri[i][j] = a.Tris[k]
		}
	}

	var walls []*topo.Face
	var wallAreas []loftmesh.WallArea
	var capStartLoops, capEndLoops []*topo.Loop
	for i := range loopCount {
		if err := ctx.Err(); err != nil {
			return nil, nil, nil, nil, err
		}
		if wallAreas == nil {
			wallAreas = make([]loftmesh.WallArea, 0, a.Walls)
		}
		n := len(a.VIdx[i])
		isOuter := i == 0
		vIdx, wIdx := a.VIdx[i], a.WIdx[i]

		rimBottom := make([]*topo.Edge, n)
		rimTop := make([]*topo.Edge, n)
		diagE := make([]*topo.Edge, n)
		rungE := make([]*topo.Edge, n)
		for j := range n {
			jn := (j + 1) % n
			rimBottom[j] = topobuild.LoftEdge(env.Alloc, vertexObjs, a.Verts, vIdx[j], vIdx[jn], isOuter, a.Delta)
			rimTop[j] = topobuild.LoftEdge(env.Alloc, vertexObjs, a.Verts, wIdx[j], wIdx[jn], isOuter, a.Delta)
		}
		for j := range n {
			jn := (j + 1) % n
			jp := (j - 1 + n) % n
			rungConvex := loftmesh.JunctionConvex(a.Verts, lowerTri[i][jp], upperTri[i][j], vIdx[j], wIdx[j])
			rungE[j] = topobuild.LoftEdge(env.Alloc, vertexObjs, a.Verts, vIdx[j], wIdx[j], rungConvex, a.Delta)
			diagConvex := loftmesh.JunctionConvex(a.Verts, lowerTri[i][j], upperTri[i][j], vIdx[j], wIdx[jn])
			diagE[j] = topobuild.LoftEdge(env.Alloc, vertexObjs, a.Verts, vIdx[j], wIdx[jn], diagConvex, a.Delta)
		}

		capStartCo := make([]topo.CoEdge, n)
		capEndCo := make([]topo.CoEdge, n)
		for j := range n {
			jn := (j + 1) % n

			var lowerArea loftmesh.WallArea
			lowerFace, err := buildWallFace(env, body, a.Verts, lowerTri[i][j], i, j, 0, a.Delta, &lowerArea)
			if err != nil {
				return nil, nil, nil, nil, err
			}
			lowerFace.Loops = []*topo.Loop{topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: topobuild.LoftLoopCoedges([]topo.CoEdge{
				{Edge: rimBottom[j], Forward: true},
				{Edge: rungE[jn], Forward: true},
				{Edge: diagE[j], Forward: false},
			}, a.Reversed),
			})}
			walls = append(walls, lowerFace)
			wallAreas = append(wallAreas, lowerArea)

			var upperArea loftmesh.WallArea
			upperFace, err := buildWallFace(env, body, a.Verts, upperTri[i][j], i, j, 1, a.Delta, &upperArea)
			if err != nil {
				return nil, nil, nil, nil, err
			}
			upperFace.Loops = []*topo.Loop{topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: topobuild.LoftLoopCoedges([]topo.CoEdge{
				{Edge: diagE[j], Forward: true},
				{Edge: rimTop[j], Forward: false},
				{Edge: rungE[j], Forward: false},
			}, a.Reversed),
			})}
			walls = append(walls, upperFace)
			wallAreas = append(wallAreas, upperArea)

			capStartCo[n-1-j] = topo.CoEdge{Edge: rimBottom[j], Forward: false}
			capEndCo[j] = topo.CoEdge{Edge: rimTop[j], Forward: true}
		}
		capStartLoops = append(capStartLoops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: isOuter, CoEdges: topobuild.LoftLoopCoedges(capStartCo, a.Reversed)}))
		capEndLoops = append(capEndLoops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: isOuter, CoEdges: topobuild.LoftLoopCoedges(capEndCo, a.Reversed)}))
	}

	capStartSurf, err := topobuild.PlaneFromTriangle(a.Verts, a.Tris[a.Walls])
	if err != nil {
		return nil, nil, nil, nil, err
	}
	capEndSurf, err := topobuild.PlaneFromTriangle(a.Verts, a.Tris[a.Walls+a.CapStartCount])
	if err != nil {
		return nil, nil, nil, nil, err
	}
	cap0Val, _ := cap0Rat.Float64()
	cap1Val, _ := cap1Rat.Float64()
	capStartBound := proofarith.RationalFloatError(cap0Rat, cap0Val)
	capEndBound := proofarith.RationalFloatError(cap1Rat, cap1Val)
	if a.Delta > 0 {
		capStartTris := a.Tris[a.Walls : a.Walls+a.CapStartCount]
		capEndTris := a.Tris[a.Walls+a.CapStartCount:]
		capStartBound = proofbound.AbsSumUpper(capStartBound, loftmesh.CapTriangleAreaAllow(a.Verts, capStartTris, a.Delta))
		capEndBound = proofbound.AbsSumUpper(capEndBound, loftmesh.CapTriangleAreaAllow(a.Verts, capEndTris, a.Delta))
	}
	capStart := topobuild.NewFace(env.Alloc, topo.Face{
		Area:          cap0Val,
		AreaBound:     capStartBound,
		AxialDelta:    a.Delta,
		HasAxialDelta: true,
		Surface:       capStartSurf,
		Origins:       []provenance.Ref{{Producer: env.Ref, Role: provenance.RoleCapStart}},
		Body:          body,
		Loops:         capStartLoops,
	})
	capEnd := topobuild.NewFace(env.Alloc, topo.Face{
		Area:          cap1Val,
		AreaBound:     capEndBound,
		AxialDelta:    a.Delta,
		HasAxialDelta: true,
		Surface:       capEndSurf,
		Origins:       []provenance.Ref{{Producer: env.Ref, Role: provenance.RoleCapEnd}},
		Body:          body,
		Loops:         capEndLoops,
	})

	return capStart, capEnd, walls, wallAreas, nil
}
