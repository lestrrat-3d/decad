package brepmodify

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftcontact"
	"github.com/lestrrat-3d/decad/internal/loftcylinder"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// LoftCapChamfer is the matching axial loft's complete outer-cap loop
// route. Its cap contour follows the loft's certified held station polygon.
func LoftCapChamfer(ctx context.Context, env topo.Env, b *topo.Body, pl loftrecord.Payload, edges []*topo.Edge,
	d, dDelta float64, asym *Asymmetric) (*topo.Body, bool, error) {
	if asym != nil || pl.SurfaceResult || pl.Xform != r3.Identity() ||
		!sectionrecord.IdenticalRecord(pl.Profile0, pl.Profile1) ||
		len(pl.Profile0.Holes) > 1 ||
		pl.Frame0.U() != pl.Frame1.U() || pl.Frame0.V() != pl.Frame1.V() {
		return nil, false, nil
	}
	if len(pl.Profile0.Holes) == 1 {
		if len(pl.Profile0.Holes[0].Segments) != 1 {
			return nil, false, nil
		}
		if _, ok := pl.Profile0.Holes[0].Segments[0].(sectionrecord.CircleSeg); !ok {
			return nil, false, nil
		}
	}
	for _, offset := range pl.Alignment {
		if offset != 0 {
			return nil, false, nil
		}
	}
	end := pl.Frame0.ToLocal(pl.Frame1.Origin())
	if end.X != 0 || end.Y != 0 || end.Z <= 2*d {
		return nil, false, nil
	}
	var caps [2]*topo.Face
	chorded := false
	for _, face := range topobuild.Faces(b) {
		side := true
		for _, origin := range face.Origins {
			if origin == capRef(b, provenance.RoleCapStart) {
				caps[0], side = face, false
			}
			if origin == capRef(b, provenance.RoleCapEnd) {
				caps[1], side = face, false
			}
		}
		chorded = chorded || side && face.DenotationMayDiffer
	}
	if caps[0] == nil || caps[1] == nil {
		return nil, false, nil
	}
	if !loftcontact.MatchingHeldCapOuters(pl.Frame0, caps[0], caps[1]) {
		return nil, false, nil
	}
	selected := make(map[*topo.Edge]struct{}, len(edges))
	for _, edge := range edges {
		selected[edge] = struct{}{}
	}
	for _, endCap := range caps {
		if len(endCap.Loops) == 0 || !endCap.Loops[0].Outer {
			return nil, false, nil
		}
		for _, ce := range endCap.Loops[0].CoEdges {
			edge := ce.Edge
			if _, ok := selected[edge]; !ok {
				return nil, false, nil
			}
			delete(selected, edge)
		}
	}
	if len(selected) != 0 {
		return nil, false, nil
	}
	outer := make([]sectionrecord.CurveSegment, 0, len(caps[1].Loops[0].CoEdges))
	for _, ce := range caps[1].Loops[0].CoEdges {
		start := pl.Frame0.ToLocal(topobuild.CoEdgeStart(ce).Position)
		stop := pl.Frame0.ToLocal(topobuild.CoEdgeEnd(ce).Position)
		outer = append(outer, sectionrecord.LineSeg{
			Start:  sectionrecord.Point2{U: start.X, V: start.Y},
			End:    sectionrecord.Point2{U: stop.X, V: stop.Y},
			TStart: 0, TEnd: 1,
		})
	}
	profile := momentinput.Profile{
		Outer: sectionrecord.LoopRecord{Segments: outer},
		Holes: pl.Profile0.Holes,
	}
	pp := prismrecord.Payload{Profile: profile, Frame: pl.Frame0, Z0: 0, Z1: end.Z, Xform: r3.Identity()}
	if exactLevelClass(pl) {
		chargeLoftHeight(&pp, pl)
	}
	setback := capblend.Setback{Dc: d, DcDelta: dDelta, Ds: d, DsDelta: dDelta}
	source := &capblend.LoftSource{Profile: pl.Profile0, Proof: pl.Proof, Chorded: chorded}
	result, err := capblend.BuildChecked(ctx, env, pp, setback, setback,
		map[int]bool{0: true}, map[int]bool{0: true}, source)
	if err != nil {
		return nil, true, fmt.Errorf("loft cap chamfer: %w", err)
	}
	return result, true, nil
}

// exactLevelClass reports whether pl is a straight Loft, one whose proof states
// no departure, drawn on the X and Y directions with both section origins on
// the Z axis. There the held upper cap corners are the recorded section's own,
// and only the height, a difference of the two origins, can round.
func exactLevelClass(pl loftrecord.Payload) bool {
	o0, o1 := pl.Frame0.Origin(), pl.Frame1.Origin()
	return pl.Frame0.U() == (r3.Vec{X: 1}) && pl.Frame0.V() == (r3.Vec{Y: 1}) &&
		o0.X == 0 && o0.Y == 0 && o1.X == 0 && o1.Y == 0 &&
		pl.Proof.FacetDeparture == 0 && pl.Proof.AreaSlack == 0 && pl.Proof.VolSymDiff == 0
}

// chargeLoftHeight charges pp's upper level with the rounding of the height
// between the two section origins, and records the exact height the upper cap
// lies at. An exact height leaves pp as it is.
func chargeLoftHeight(pp *prismrecord.Payload, pl loftrecord.Payload) {
	exact := new(big.Rat).Sub(proofarith.FloatRat(pl.Frame1.Origin().Z), proofarith.FloatRat(pl.Frame0.Origin().Z))
	gap := new(big.Rat).Sub(proofarith.FloatRat(pp.Z1), exact)
	if gap.Sign() == 0 {
		return
	}
	pp.Z1Delta = proofbound.RatFloatUp(gap.Abs(gap))
	pp.Z1Denoted = prismplacement.DenoteLevel(exact, pp.Z1, pp.Z1Delta)
}

func capRef(b *topo.Body, role string) provenance.Ref {
	return provenance.Ref{Producer: b.Origin.Producer, Role: role}
}

// HeldLoftCapChamfer is the complete outer-cap loop route, one cap or both, of a solid Loft
// whose sections differ, such as a gear outline lofted to the same outline
// turned about its axis, with no hole or one through-bore whose wall is one
// face (agent-docs/loft-design.md §19). It
// reads the Loft's verified held mesh as a faceted shell and hands it to
// loftcylinder.ChamferLoftCaps. It reports false, with no error, for any
// other loft or selection.
func HeldLoftCapChamfer(ctx context.Context, env topo.Env, mesher verifiedmesh.Mesher, b *topo.Body,
	pl loftrecord.Payload, edges []*topo.Edge, d, dDelta float64, asym *Asymmetric) (*topo.Body, bool, error) {
	if mesher == nil || pl.SurfaceResult || !b.Solid || pl.Xform != r3.Identity() ||
		len(pl.Profile0.Holes) != len(pl.Profile1.Holes) || len(pl.Profile0.Holes) > 1 || !pl.MirrorAxialSource() {
		return nil, false, nil
	}
	for _, hole := range [][]sectionrecord.LoopRecord{pl.Profile0.Holes, pl.Profile1.Holes} {
		if len(hole) == 0 {
			continue
		}
		if _, ok := hole[0].Segments[0].(sectionrecord.CircleSeg); !ok || len(hole[0].Segments) != 1 {
			return nil, false, nil
		}
	}
	for _, offset := range pl.Alignment {
		if offset != 0 {
			return nil, false, nil
		}
	}
	// Assemble lifts each loop's start stations, then its end stations, and
	// emits two wall triangles per cell, loop by loop.
	if len(pl.Cell) != pl.Walls {
		return nil, false, nil
	}
	cells := [2]int{}
	for _, cell := range pl.Cell {
		if cell[0] < 0 || cell[0] > len(pl.Profile0.Holes) {
			return nil, false, nil
		}
		cells[cell[0]]++
	}
	n, m := cells[0]/2, cells[1]/2
	if n < 3 || len(pl.Verts) != 2*(n+m) || pl.Walls != 2*(n+m) || (m == 0) != (len(pl.Profile0.Holes) == 0) {
		return nil, false, nil
	}
	outer := [2][]int{make([]int, n), make([]int, n)}
	for i := range n {
		outer[0][i], outer[1][i] = i, n+i
	}
	// The hole loop runs clockwise; the cap audits read its rims counterclockwise.
	var inner [2][]int
	if m > 0 {
		inner = [2][]int{make([]int, m), make([]int, m)}
		for i := range m {
			inner[0][m-1-i], inner[1][m-1-i] = 2*n+i, 2*n+m+i
		}
	}
	shell := heldCapShell{verts: pl.Verts, tris: pl.Tris, inner: inner,
		side: loftcylinder.ChamferSideSource{Outer: outer, Z0: pl.Frame0.Origin().Z, Z1: pl.Frame1.Origin().Z},
		bore: func(i int) bool { return i < pl.Walls && pl.Cell[i][0] == 1 },
	}
	return chamferHeldCaps(ctx, env, mesher, b, shell, edges, d, dDelta, asym)
}

// SectionsCapChamfer is the complete outer cap loop route of a solid
// LoftSections body through three homothetic whole-line sections
// (agent-docs/loft-design.md §19.2). Its held mesh is a stack of level rings
// joined by two-triangle cells. It reports false, with no error, for any other
// body or selection.
func SectionsCapChamfer(ctx context.Context, env topo.Env, mesher verifiedmesh.Mesher, b *topo.Body,
	fp facetedrecord.Payload, edges []*topo.Edge, d, dDelta float64, asym *Asymmetric) (*topo.Body, bool, error) {
	n := len(fp.Groups) - 2
	if mesher == nil || fp.SmoothHomotheticSection == nil || !b.Solid || fp.Xform != r3.Identity() ||
		n < 3 || len(fp.Verts)%n != 0 || len(fp.Verts) < 2*n {
		return nil, false, nil
	}
	rings := make([][]int, len(fp.Verts)/n)
	for s := range rings {
		rings[s] = make([]int, n)
		for i := range n {
			rings[s][i] = s*n + i
		}
	}
	outer := [2][]int{rings[0], rings[len(rings)-1]}
	shell := heldCapShell{verts: fp.Verts, tris: fp.Tris,
		side: loftcylinder.ChamferSideSource{Outer: outer, Between: rings[1 : len(rings)-1],
			Z0: fp.Verts[outer[0][0]].Z, Z1: fp.Verts[outer[1][0]].Z},
		bore: func(int) bool { return false },
	}
	return chamferHeldCaps(ctx, env, mesher, b, shell, edges, d, dDelta, asym)
}

// heldCapShell is a solid's held mesh read as capped side strips: side.Outer,
// side.Between and the axial levels, the bore rims, and which triangles are
// the bore wall.
type heldCapShell struct {
	verts []r3.Vec
	tris  [][3]int
	side  loftcylinder.ChamferSideSource
	inner [2][]int
	bore  func(int) bool
}

// chamferHeldCaps checks that edges are one or both complete outer cap loops
// of b, reads b's verified mesh as the shell, and chamfers it.
func chamferHeldCaps(ctx context.Context, env topo.Env, mesher verifiedmesh.Mesher, b *topo.Body,
	shell heldCapShell, edges []*topo.Edge, d, dDelta float64, asym *Asymmetric) (*topo.Body, bool, error) {
	start := capRef(b, provenance.RoleCapStart)
	end := capRef(b, provenance.RoleCapEnd)
	side := shell.side
	sharp, err := loftcylinder.ChamferSelectsCapLoops(b, start, end, edges, shell.verts, side.Outer)
	if err != nil {
		// Any other selection is not this route's class; the receiver's own
		// refusal names it.
		return nil, false, nil //nolint:nilerr // a selection outside the class declines the route.
	}
	if asym != nil {
		return nil, true, fmt.Errorf("%w: asymmetric chamfer is not certified for a loft cap", decaderr.ErrUnsupported)
	}
	if err := loftcylinder.BindLoftCapSetback(side.Z0, side.Z1, d, dDelta, sharp); err != nil {
		return nil, true, err
	}
	mesh, err := mesher.VerifyAll(ctx, b, 0.1)
	if err != nil {
		return nil, true, err
	}
	if !slices.Equal(mesh.Vertices, shell.verts) || !slices.Equal(mesh.Triangles, shell.tris) ||
		len(mesh.Source) != len(shell.tris) || !mesh.BoundaryOK || !mesh.SymDiffOK {
		return nil, true, fmt.Errorf("%w: the loft has no matching proven held mesh", decaderr.ErrUnsupported)
	}
	_, diameter, err := booloperand.PairChord(ctx, b, b)
	if err != nil {
		return nil, true, err
	}
	fp := facetedrecord.Payload{Verts: shell.verts, Tris: shell.tris, Src: make([]int, len(shell.tris)),
		VertexBound: make([]float64, len(shell.verts)), MeshBound: mesh.Bound, VolSymDiff: mesh.VolSymDiff,
		AreaSlack: mesh.AreaSlack, DPair: diameter, Xform: r3.Identity()}
	for i := range fp.VertexBound {
		fp.VertexBound[i] = mesh.Bound
	}
	capGroups := [2]int{-1, -1}
	boreGroup := -1
	groupOf := make(map[*topo.Face]int)
	for i, face := range mesh.Source {
		group, ok := groupOf[face]
		if !ok {
			group = len(fp.Groups)
			groupOf[face] = group
			g := facetedrecord.Group{Origins: append([]provenance.Ref(nil), face.Origins...)}
			for _, origin := range face.Origins {
				capIndex := -1
				switch origin {
				case start:
					capIndex = 0
				case end:
					capIndex = 1
				}
				if capIndex < 0 {
					continue
				}
				if capGroups[capIndex] >= 0 {
					return nil, true, fmt.Errorf("%w: the loft cap is split", decaderr.ErrUnsupported)
				}
				capGroups[capIndex] = group
				g.Surface, g.Planar = face.Surface, true
				g.NormalBound, g.Reversed = face.NormalBound, face.Reversed
			}
			fp.Groups = append(fp.Groups, g)
		}
		fp.Src[i] = group
		if shell.bore(i) {
			if boreGroup >= 0 && boreGroup != group {
				return nil, true, fmt.Errorf("%w: the loft bore wall is not one face", decaderr.ErrUnsupported)
			}
			boreGroup = group
			g := &fp.Groups[group]
			g.Surface, g.NormalBound, g.Reversed = face.Surface, face.NormalBound, face.Reversed
		}
	}
	if capGroups[0] < 0 || capGroups[1] < 0 {
		return nil, true, fmt.Errorf("%w: the loft has no cap faces", decaderr.ErrUnsupported)
	}
	side.CapGroups, side.BoreGroup, side.Sharp = capGroups, boreGroup, sharp
	body, err := loftcylinder.ChamferLoftCaps(ctx, env, fp, side, shell.inner, d)
	if err != nil {
		return nil, true, fmt.Errorf("loft cap chamfer: %w", err)
	}
	return body, true, nil
}
