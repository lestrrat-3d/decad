package capblend

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// EmitBand writes the band of lm on the start (or end) cap into mesh: the
// patch cells between the side ring at the band's side level and the cap
// contour ring, with their departure terms. The cap-blend mesh build and the
// brep tessellator's route L bands (internal/brepbandmesh) both call it.
// faceOfRole resolves a patch role to its face, geomOfRole states each
// patch's geometry, and bump raises a face's trim bound. roleOf, when non-nil,
// names patch p's role in place of chamferCap(cap,loop,p): a route L band's
// patches carry chamferLoop(f,l,p) (modify-general BG2).
func EmitBand(budget *proofbound.WorkBudget, mesh *topo.Mesh, cbp Payload, lm *LoopMesh, start bool,
	faceOfRole func(string) (*topo.Face, error), geomOfRole map[string]capband.Patch,
	bump func(*topo.Face, float64), roleOf func(int) string) error {
	matSign := 1.0
	capZ := cbp.Z0
	sideV, capV, seamV := lm.SideLo, lm.CapLoV, lm.SeamLo
	if !start {
		matSign, capZ = -1, cbp.Z1
		sideV, capV, seamV = lm.SideHi, lm.CapHiV, lm.SeamHi
	}
	setback := cbp.SetbackAt(matSign)
	sideZ := capZ + matSign*setback.Ds
	delta, ok := cbp.BandDelta[BandKey{Loop: lm.LoopIndex, Start: start}]
	if !ok {
		return fmt.Errorf(`%w: the payload states no contour displacement for the chamfer band on loop %d`, decaderr.ErrDegenerate, lm.LoopIndex)
	}
	levelDelta := proofbound.AbsSumUpper(setback.DsDelta, proofarith.AddRoundError(capZ, matSign*setback.Ds, sideZ))
	axial := cbp.CapBandLevel(capZ, matSign).Bound
	capName := CapNameOf(matSign)
	patchFace := func(p int) (*topo.Face, tessellation.CapBlendBandPatch, error) {
		role := fmt.Sprintf("chamferCap(%s,%d,%d)", capName, lm.LoopIndex, p)
		if cbp.Draft {
			// A draft band has no apex patch, so patch p is walk p, and its
			// face carries the prism's own wall role (draftPayload.Patches).
			role = fmt.Sprintf("side(%d,%d)", lm.LoopIndex, lm.Walks[p].Segs[0])
		}
		if roleOf != nil {
			role = roleOf(p)
		}
		f, err := faceOfRole(role)
		if err != nil {
			return nil, tessellation.CapBlendBandPatch{}, err
		}
		g, ok := geomOfRole[role]
		if !ok {
			return nil, tessellation.CapBlendBandPatch{}, fmt.Errorf(`%w: the payload states no geometry for patch role %q`, decaderr.ErrDegenerate, role)
		}
		return f, tessellation.CapBlendBandPatch{
			Circular: g.Circular, SideRadius: g.SideRadius, CapRadius: g.CapRadius,
			Skew: PatchWindowSkew(g), SkewArea: capband.SkewAreaAllow(g), AreaAllow: capband.DisplacementAreaAllow(g),
			Area: f.Area, AreaBound: f.AreaBound,
		}, nil
	}
	var strips [][][3]int
	if lm.strips != nil {
		rings := [...][]int{ringSide: sideV, ringCap: capV, ringSeam: seamV}
		strips = make([][][3]int, len(lm.strips))
		for i, tris := range lm.strips {
			if tris == nil {
				continue
			}
			strips[i] = make([][3]int, len(tris))
			for k, tri := range tris {
				for c, r := range tri {
					strips[i][k][c] = rings[r.ring][r.i]
				}
			}
		}
	}
	var slacks []float64
	if err := tessellation.EmitCapBlendBand[*topo.Face](budget, bandWriter{m: mesh, bump: bump, slacks: &slacks},
		tessellation.CapBlendBandInput{
			Loop: lm.LoopIndex, Start: start, Walks: lm.Walks, Joins: SampleJoins(lm.Joins),
			Count: lm.Count, ArcCount: lm.ArcCount,
			SideStart: lm.SideStart, CapWallStart: lm.CapWallStart, CapArcStart: lm.CapArcStart,
			SideV: sideV, CapV: capV,
			SideSag: lm.SideSag, CapSag: lm.CapSag, CapRadius: lm.CapRadius,
			ArcSag: lm.ArcSag, LocusGap: lm.LocusGap,
			D: setback.Dc, Delta: delta, LevelDelta: levelDelta, Axial: axial,
			Amounts: cbp.WalkAmounts(lm.LoopIndex, lm.Walks, setback.Dc),
			Strips:  strips, StripSag: lm.stripSag,
		}, patchFace); err != nil {
		return err
	}
	// The walls' patches follow the corners' apex patches, one slack each.
	first := len(slacks) - len(lm.Walks)
	for i := range strips {
		if strips[i] == nil {
			continue
		}
		face, _, err := patchFace(first + i)
		if err != nil {
			return err
		}
		// The two rings lie Dc apart in the plane and Ds along the sweep, and
		// three edges of each index-paired cell's two triangles join them.
		lm.charges = append(lm.charges, stripCharge{
			face: face, slack: slacks[first+i],
			pairedBound: freeform.DownRound(lm.pairedBound[i] + freeform.DownRound(delta+freeform.DownRound(levelDelta+axial))),
			pairedArea:  3 * float64(lm.pairedCells[i]) * lm.pairedGap[i] * math.Hypot(setback.Dc, setback.Ds),
		})
	}
	return nil
}

// bandWriter is EmitBand's mesh sink for tessellation.EmitCapBlendBand.
type bandWriter struct {
	m    *topo.Mesh
	bump func(*topo.Face, float64)
	// slacks holds each patch's facet allowance in the order they are emitted.
	slacks *[]float64
}

func (w bandWriter) AddTriangle(tri [3]int, face *topo.Face) { topobuild.AddTriangle(w.m, tri, face) }
func (w bandWriter) Vertices() []r3.Vec                      { return w.m.Vertices }
func (w bandWriter) Triangles() [][3]int                     { return w.m.Triangles }
func (w bandWriter) Bump(face *topo.Face, delta float64)     { w.bump(face, delta) }
func (w bandWriter) AddAreaSlack(patch, facets float64) {
	w.m.AreaSlack = proofbound.AbsSumUpper(w.m.AreaSlack, patch, facets)
	*w.slacks = append(*w.slacks, facets)
}
