package facetedrecord

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"
	"sync"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/diameter"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Mesh is the part of a faceted payload AssembleBody reads: the held mesh,
// its per-facet source grouping and the proven error terms the measurements
// compose from.
type Mesh struct {
	transferMeshSlabs   bool
	transferPlacedSlabs bool
	// faceGeom, where set, takes each face's geometric area term (BuildWithAreaGeom).
	faceGeom    map[*topo.Face]float64
	patchLabels []int // authenticated labels borrowed by ordinary placement
	Verts       []r3.Vec
	// VertexBound is β(v) per held vertex (agent-docs/faceted-vertex-bounds-design.md
	// §2, §4.1).
	VertexBound []float64
	Tris        [][3]int
	Src         []int // per-facet source-group id
	Groups      []Group
	// AxialSectionJoin marks a proven XY section swept through one axial
	// interval. Its held vertical boundary chains retain a Z direction for
	// selectors even though their curve type remains bounded FacetedCurve.
	AxialSectionJoin bool
	BordersInSlack   bool   // Payload.BordersInSlack
	RimsSettled      bool   // Payload.RimsSettled
	Unplaced         []bool // Payload.UnplacedVertices
	VolSymDiff       float64
	AreaSlack        float64
	DPair            float64
	Enclosure        *Enclosure // Payload.Enclosure
}

// LeaveCheck records run on body as a check of the held mesh it was built from
// that the builder did not run. Document.Verify runs it (topo.HeldCheck). run
// MUST read only data nothing writes after the build.
func LeaveCheck(body *topo.Body, run func(context.Context) error) {
	body.HeldChecks = append(body.HeldChecks, topo.NewHeldCheck(run))
}

// AssembleBody assembles the Faceted body from the held mesh: exact
// component/void analysis, per-source-face topology, and measurements with
// the composed proven bounds. It reuses audit, volume and volRat only for the
// evaluator's unchanged result mesh; a nil audit or volRat is proved here. It
// returns the body, each facet's face index in the body's face order, and the
// held boundary's diameter; the caller stores the payload on the body.
func AssembleBody(ctx context.Context, env topo.Env, in Mesh,
	audit *facetproof.MeshAudit, volume measurement.Measurement, volRat *big.Rat) (*topo.Body, []int, float64, error) {
	return assembleBody(ctx, nil, env, in, audit, volume, volRat)
}

func assembleBody(ctx context.Context, shared *proofbound.WorkBudget, env topo.Env, in Mesh,
	audit *facetproof.MeshAudit, volume measurement.Measurement, volRat *big.Rat) (*topo.Body, []int, float64, error) {
	if err := ctx.Err(); err != nil {
		return nil, nil, 0, err
	}
	verts, tris := in.Verts, in.Tris
	var diameterReading float64
	var ok bool
	var err error
	// Without a shared budget, the diameter and the audit read only verts and
	// tris, which nothing writes during the call, so the audit runs on its own
	// goroutine beside the diameter. Each gives what it gives alone, and the
	// diameter's error is still reported before the audit's. A serial call
	// never audits a mesh whose diameter fails, so a panic on the audit's
	// goroutine is held back: it is dropped when the diameter fails, and
	// otherwise the audit, left nil, runs again on this goroutine, which
	// panics there as a serial call would. AuditFacetedMesh keeps every input
	// that can panic on its calling goroutine, which is the one recovered here.
	localAudit := shared == nil && audit == nil
	var auditErr error
	var auditDone sync.WaitGroup
	if shared == nil && audit == nil {
		auditDone.Go(func() {
			defer func() {
				if recover() != nil {
					audit, auditErr = nil, nil
				}
			}()
			audit, auditErr = facetproof.AuditFacetedMesh(ctx, verts, tris)
		})
	}
	if shared != nil && shared.Replay {
		diameterReading, ok, err = diameter.PointsReplay(ctx, shared, verts)
	} else if shared != nil {
		diameterReading, ok, err = diameter.PointsWithBudget(shared, verts)
	} else {
		diameterReading, ok, err = diameter.PointsContext(ctx, verts)
	}
	auditDone.Wait()
	if err != nil {
		return nil, nil, 0, err
	}
	if !ok {
		return nil, nil, 0, fmt.Errorf(`%w: the held boundary has no usable diameter`, decaderr.ErrBooleanFailed)
	}
	if auditErr != nil {
		return nil, nil, 0, auditErr
	}
	if audit == nil {
		audit, err = facetproof.AuditFacetedMesh(ctx, verts, tris)
		if err != nil {
			return nil, nil, 0, err
		}
	}
	budget := shared
	if budget == nil {
		budget = proofbound.NewWorkBudget(ctx)
	}
	if err := budget.Err(); err != nil {
		return nil, nil, 0, err
	}
	comp, adj := audit.Comp, audit.Adj
	members, compVol, contains := audit.Members, audit.CompVol, audit.Contains

	if budget.Replay {
		if err := reserveReplayNode(budget, env.Alloc, "body"); err != nil {
			return nil, nil, 0, err
		}
	}
	body := env.Alloc.NewBody()
	body.Solid = true
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	body.Doc = env.Doc
	if len(in.VertexBound) != len(verts) {
		return nil, nil, 0, fmt.Errorf(`%w: a faceted payload carries %d vertex bounds for %d vertices`, decaderr.ErrBooleanFailed, len(in.VertexBound), len(verts))
	}
	// facetDelta is each held facet's δ(t), the largest of its corners' β
	// (agent-docs/faceted-vertex-bounds-design.md §2).
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(float64(0)))); err != nil {
			return nil, nil, 0, err
		}
	}
	facetDelta := facetproof.FacetDeltas(tris, in.VertexBound)

	for _, s := range in.Src {
		if err := budget.Step(); err != nil {
			return nil, nil, 0, err
		}
		if s < 0 || s >= len(in.Groups) {
			return nil, nil, 0, fmt.Errorf(`%w: a facet names no source group`, decaderr.ErrBooleanFailed)
		}
	}

	// Faces: one per connected PATCH of a source group, in facet order.
	//
	// The source face is NOT the face. A boolean can cut one source face into
	// SEVERAL pieces that no longer touch — a blind trench crosses a cap and
	// leaves two separate strips of it standing — and each piece is its own
	// Face, bounded from outside by its own loop. Keying only by source would
	// hand both strips to one Face, which then has two outer boundaries and
	// can call only one of them outer: the other would be reported as a HOLE
	// in a patch it is not even part of. So the key is the patch: the facets
	// of one source group reachable from each other ACROSS SHARED EDGES.
	//
	// Two facets sharing an edge always share a component, so a patch never
	// spans two components and the component need not be keyed on separately.
	// The partition is exactly edge-connectivity, so it adds no face boundary
	// that was not already there: an edge whose two facets differ in patch also
	// differs in source group, and was a boundary before the split.
	patch := in.patchLabels
	if patch == nil {
		patch, err = facetproof.SourcePatches(budget, len(tris), in.Src, adj)
	} else {
		// The walk initializes, visits, and dequeues each facet once.
		_, err = budget.StepN(3 * uint64(len(tris)))
	}
	if err != nil {
		return nil, nil, 0, err
	}
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(in.Groups)), uint64(unsafe.Sizeof(int(0)))); err != nil {
			return nil, nil, 0, err
		}
	}
	// groupPatch is each group's one patch, −1 for a group of several and −2 for one with no facet.
	groupPatch := make([]int, len(in.Groups))
	for i := range groupPatch {
		groupPatch[i] = -2
	}
	for i, group := range in.Src {
		if groupPatch[group] == -2 {
			groupPatch[group] = patch[i]
		} else if groupPatch[group] != patch[i] {
			groupPatch[group] = -1
		}
	}
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof((*topo.Face)(nil)))); err != nil {
			return nil, nil, 0, err
		}
	}
	// Every patch label is the index of a facet or below it, so a table over the facets holds each patch's face.
	patchFace := make([]*topo.Face, len(tris))
	patches := 0
	// Outside replay the faces are numbered in the order their first facets appear, and each per-face reading is a
	// slice indexed by that number: facetOrd[i] is facet i's face and patchOrd[p] patch p's.
	var order []*topo.Face
	var facetOrd, patchOrd, faceGroup []int
	var facePlanar []bool
	var faceTermSlop []float64
	var facePatch *topo.FaceBoundTable
	var groupByPatch, countByPatch []int
	var slopByPatch, coneByPatch []float64
	var coneSeen []bool
	if budget.Replay {
		facePatch, err = topo.NewFaceBoundTable(ctx, len(tris), budget.ReplayID)
		if err != nil {
			return nil, nil, 0, err
		}
		for range 2 {
			if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(int(0)))); err != nil {
				return nil, nil, 0, err
			}
			if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(float64(0)))); err != nil {
				return nil, nil, 0, err
			}
		}
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(false))); err != nil {
			return nil, nil, 0, err
		}
		groupByPatch = make([]int, len(tris))
		countByPatch = make([]int, len(tris))
		slopByPatch = make([]float64, len(tris))
		coneByPatch = make([]float64, len(tris))
		coneSeen = make([]bool, len(tris))
	} else {
		seen := make([]bool, len(tris))
		for _, p := range patch {
			if !seen[p] {
				seen[p] = true
				patches++
			}
		}
		order = make([]*topo.Face, 0, patches)
		facetOrd = make([]int, len(tris))
		patchOrd = make([]int, len(tris))
		faceGroup = make([]int, 0, patches)
		facePlanar = make([]bool, 0, patches)
		faceTermSlop = make([]float64, 0, patches)
	}
	getPatch := func(f *topo.Face) (int, error) {
		v, ok, e := facePatch.Lookup(ctx, f, budget.ReplayID)
		if e != nil {
			return 0, e
		}
		if !ok {
			return 0, fmt.Errorf("%w: missing replay face patch", decaderr.ErrBooleanFailed)
		}
		return int(v), nil
	}
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof((*topo.Face)(nil)))); err != nil {
			return nil, nil, 0, err
		}
		if err := budget.ReserveBytesMul(uint64(len(members)), uint64(unsafe.Sizeof([]*topo.Face{}))); err != nil {
			return nil, nil, 0, err
		}
		for range 2 {
			if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(float64(0)))); err != nil {
				return nil, nil, 0, err
			}
		}
	}
	facetFace := make([]*topo.Face, len(tris))
	compFaces := make([][]*topo.Face, len(members))
	var compOrds [][]int // each face of compFaces by number, outside replay
	if !budget.Replay {
		compOrds = make([][]int, len(members))
	}
	if budget.Replay {
		for i, m := range members {
			if err := budget.ReserveBytesMul(uint64(len(m)), uint64(unsafe.Sizeof((*topo.Face)(nil)))); err != nil {
				return nil, nil, 0, err
			}
			compFaces[i] = make([]*topo.Face, 0, len(m))
		}
	}
	// faceTermSlop is each face's summed per-facet evaluation charge
	// (internal/proofbound/bounds.go, proofbound.FacetAreaTermSlop): a sliver
	// facet's cross product cancels, and its rounding tracks its edge products
	// rather than the area SumSlop's relative charge reads.

	// facetArea and facetSlop hold each facet's area term and evaluation
	// charge for the body totals below, which sum the same per-facet values in
	// the same facet order.
	facetArea := make([]float64, len(tris))
	facetSlop := make([]float64, len(tris))
	for i, t := range tris {
		if err := budget.Step(); err != nil {
			return nil, nil, 0, err
		}
		f := patchFace[patch[i]]
		if f == nil {
			// Every patch of one source face carries that face's OWN origins:
			// both strips of a split cap came from the cap, and both must
			// still say so, or FaceCreatedBy and the surveys lose them.
			if budget.Replay {
				if err := reserveReplayNode(budget, env.Alloc, "face"); err != nil {
					return nil, nil, 0, err
				}
				group := in.Groups[in.Src[i]]
				for _, n := range []int{len(group.Origins), len(group.Upstream)} {
					if err := budget.ReserveBytesMul(uint64(n), uint64(unsafe.Sizeof(provenance.Ref{}))); err != nil {
						return nil, nil, 0, err
					}
				}
			}
			f = topobuild.NewFace(env.Alloc, topo.Face{
				HeldPlanar:  in.Groups[in.Src[i]].Planar,
				Denoted:     in.Groups[in.Src[i]].Denoted,
				NormalBound: in.Groups[in.Src[i]].NormalBound,
				Reversed:    in.Groups[in.Src[i]].Reversed,
				Origins:     append([]provenance.Ref(nil), in.Groups[in.Src[i]].Origins...),
				Upstream:    slices.Clone(in.Groups[in.Src[i]].Upstream),
				Source:      in.Groups[in.Src[i]].Source,
				Body:        body,
			})
			group := in.Groups[in.Src[i]]
			if in.transferMeshSlabs {
				f.SetMeshPlaneSlab(group.MeshSlab)
			}
			if group.HasCentroid && groupPatch[in.Src[i]] == patch[i] {
				f.Centroid, f.HasCentroid = group.Centroid, true
			}
			patchFace[patch[i]] = f
			if budget.Replay {
				if err := facePatch.Set(ctx, f, float64(patch[i]), budget.ReplayID); err != nil {
					return nil, nil, 0, err
				}
				groupByPatch[patch[i]] = in.Src[i]
			} else {
				patchOrd[patch[i]] = len(order)
				compOrds[comp[i]] = append(compOrds[comp[i]], len(order))
				order = append(order, f)
				facePlanar = append(facePlanar, in.Groups[in.Src[i]].Planar)
				faceGroup = append(faceGroup, in.Src[i])
				faceTermSlop = append(faceTermSlop, 0)
			}
			compFaces[comp[i]] = append(compFaces[comp[i]], f)
		}
		a, b, c := verts[t[0]], verts[t[1]], verts[t[2]]
		facetArea[i] = b.Sub(a).Cross(c.Sub(a)).Len() / 2
		facetSlop[i] = proofbound.FacetAreaTermSlop(a, b, c)
		f.Area += facetArea[i]
		if budget.Replay {
			slopByPatch[patch[i]] = proofbound.AbsSumUpper(slopByPatch[patch[i]], facetSlop[i])
			countByPatch[patch[i]]++
			group := in.Groups[in.Src[i]]
			if cone, ok := group.Surface.(surfacegeom.Cone); ok && group.Retained {
				value := ConeAxialMin(cone, verts[t[0]], verts[t[1]], verts[t[2]])
				if !coneSeen[patch[i]] || value < coneByPatch[patch[i]] {
					coneByPatch[patch[i]] = value
					coneSeen[patch[i]] = true
				}
			}
		} else {
			ord := patchOrd[patch[i]]
			facetOrd[i] = ord
			faceTermSlop[ord] = proofbound.AbsSumUpper(faceTermSlop[ord], facetSlop[i])
		}
		facetFace[i] = f
	}
	// A face's bound is the largest δ(t) over its own facets, and its
	// per-facet area allowance sums each facet's perturbation at its own δ(t)
	// (§4.2).
	var faceDelta, faceFacetArea []float64
	var fixedDelta, fixedArea *topo.FaceBoundTable
	var proofFaces []*topo.Face
	if budget.Replay {
		fixedDelta, fixedArea, err = facetproof.FaceProofsReplay(ctx, budget.ReplayID, verts, tris, facetFace, facetDelta)
		if err != nil {
			return nil, nil, 0, err
		}
		if err = budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof((*topo.Face)(nil)))); err != nil {
			return nil, nil, 0, err
		}
		proofFaces = make([]*topo.Face, 0, len(tris))
		for _, fs := range compFaces {
			proofFaces = append(proofFaces, fs...)
		}
	} else {
		faceDelta, faceFacetArea, err = facetproof.FaceProofsIndexed(budget, verts, tris, facetOrd, len(order), facetDelta)
		if err != nil {
			return nil, nil, 0, err
		}
		proofFaces = order
	}
	// readProof reads face f's bound and area allowance; ord is its number outside replay, where proofFaces[ord] is f.
	readProof := func(ord int, f *topo.Face) (float64, float64, error) {
		if !budget.Replay {
			return faceDelta[ord], faceFacetArea[ord], nil
		}
		d, ok, e := fixedDelta.Lookup(ctx, f, budget.ReplayID)
		if e != nil {
			return 0, 0, e
		}
		if !ok {
			return 0, 0, fmt.Errorf("%w: missing replay face delta", decaderr.ErrBooleanFailed)
		}
		a, ok, e := fixedArea.Lookup(ctx, f, budget.ReplayID)
		if e != nil {
			return 0, 0, e
		}
		if !ok {
			return 0, 0, fmt.Errorf("%w: missing replay face area", decaderr.ErrBooleanFailed)
		}
		return d, a, nil
	}
	var coneAxial []float64
	if !budget.Replay {
		coneAxial = coneAxialMin(in.Groups, faceGroup, verts, tris, facetOrd)
	}
	// Every face with the same bound shares one boxed Faceted surface: a mesh can hold hundreds of thousands.
	var boxed surfacegeom.Surface
	var boxedBits uint64
	faceted := func(delta float64) surfacegeom.Surface {
		if bits := math.Float64bits(delta); boxed == nil || bits != boxedBits {
			boxed, boxedBits = surfacegeom.Faceted{Bound: units.Millimeters(delta)}, bits
		}
		return boxed
	}
	for ord, f := range proofFaces {
		delta, _, err := readProof(ord, f)
		if err != nil {
			return nil, nil, 0, err
		}
		groupID := 0
		axial := 0.0
		if budget.Replay {
			pi, e := getPatch(f)
			if e != nil {
				return nil, nil, 0, e
			}
			groupID = groupByPatch[pi]
			axial = coneByPatch[pi]
		} else {
			groupID = faceGroup[ord]
			axial = coneAxial[ord]
		}
		group := in.Groups[groupID]
		if !budget.Replay {
			// The face is one patch of the group, so the group's claim holds
			// for it (agent-docs/faceted-source-retention-design.md §3.6). A
			// bounded replay's groups carry none.
			f.PlaneRim = group.PlaneRim
		}
		f.SetTruth(topo.FaceTruth{Split: group.Split, Wall: group.TrueWall, AreaPlane: group.AreaPlane, AreaWall: group.AreaWall})
		f.TruePlane = group.TruePlane.Untagged()
		if group.Retained {
			rho := 0.0
			if cone, isCone := group.Surface.(surfacegeom.Cone); isCone {
				rho = ConeRhoLower(cone, axial, delta)
			}
			if term, ok := heldGroupTerm(group, delta, rho); ok {
				f.Surface = group.Surface
				f.RetainedTag = true
				f.CapRecord, f.AxialDelta, f.HasAxialDelta = group.CapRecord, group.AxialDelta, group.HasAxialDelta
				f.ViewCharge = group.ViewCharge
				f.ExtentDelta = group.ExtentDelta
				f.PlacedPlane = group.PlacedPlane
				f.TruePlane = group.TruePlane
				f.SetTrueCylinder(group.TrueCylinder)
				f.FilletCarrier = group.FilletCarrier
				f.NormalRecord = topo.RefNormalRecord(group.NormalRecord)
				if group.Denoted != nil {
					// The denoted proof replaces the tag's departure; the held
					// displacement adds on top of it (topobuild.NormalAt).
					f.NormalBound, f.HeldNormalBound = group.NormalBound, term
				} else {
					f.TagDeparture = group.NormalBound
					f.NormalBound = min(2, math.Nextafter(group.NormalBound+term, math.Inf(1)))
					if term == 0 {
						f.NormalBound = group.NormalBound
					}
				}
				continue
			}
			if group.Structural {
				// The builder's own authentication stands without the
				// retained reading; the face already states the group's
				// NormalBound, Reversed and Denoted.
				f.Surface = group.Surface
				continue
			}
			f.NormalBound, f.Reversed, f.Denoted = 0, false, nil
			f.Surface = faceted(delta)
			continue
		}
		if group.Surface != nil {
			f.Surface = group.Surface
		} else {
			f.Surface = faceted(delta)
		}
	}

	var auditedTwins [][]int
	if localAudit {
		auditedTwins = audit.Adj
	}
	if err := buildTopologyWithBudget(ctx, shared, env.Alloc, verts, tris, facetFace, order, facetOrd, facePlanar,
		in.VertexBound, in.AxialSectionJoin, auditedTwins); err != nil {
		return nil, nil, 0, err
	}
	// A face with no loop is a closed surface. It keeps a Sphere or Torus tag
	// only where it is the whole boundary, which the boundary audit accepts on
	// the audited mesh (A3).
	for ord, f := range proofFaces {
		if f.RetainedTag && len(f.Loops) == 0 && (len(proofFaces) != 1 || !closedKind(f.Surface)) {
			delta, _, err := readProof(ord, f)
			if err != nil {
				return nil, nil, 0, err
			}
			f.Surface = surfacegeom.Faceted{Bound: units.Millimeters(delta)}
			f.RetainedTag, f.TagDeparture, f.NormalBound, f.HeldNormalBound, f.Reversed = false, 0, 0, 0, false
			f.Denoted = nil
			f.CapRecord, f.AxialDelta, f.HasAxialDelta, f.ViewCharge = nil, 0, false, false
			f.ExtentDelta = 0
			f.PlacedPlane = nil
			f.TruePlane = f.TruePlane.Untagged()
			f.SetTrueCylinder(nil)
			f.FilletCarrier = nil
			f.NormalRecord = nil
		}
		if in.transferPlacedSlabs && f.RetainedTag {
			group := 0 // a replay numbers no face
			if !budget.Replay {
				group = faceGroup[ord]
			}
			f.SetPlacedSlab(in.Groups[group].placedSlab)
		}
	}

	// Per-face area bounds: the smaller of two proven geometric terms — the
	// §4 shape, the face's own displacement times its own bounding edges, and
	// agent-docs/faceted-vertex-bounds-design.md §4.2's sum of each facet's
	// perturbation at its own δ(t) — plus the operands' chord-length slack, the
	// PROVEN slop of the float sum that produced the area, and each facet's own
	// evaluation charge. The perimeter the first multiplies is the UPPER one:
	// an edge's held chord length is
	// itself only known within its own bound (internal/proofbound/bounds.go,
	// proofbound.ChainLengthBound).
	var facetsOf []int
	if !budget.Replay {
		facetsOf = make([]int, len(order))
	}
	for i := range facetFace {
		if err := budget.Step(); err != nil {
			return nil, nil, 0, err
		}
		if !budget.Replay {
			facetsOf[facetOrd[i]]++
		}
	}
	// bodyGeom sums every face's own geometric term: a rim that moves perturbs
	// BOTH faces it separates, and each face charges it.
	bodyGeom := 0.0
	// A bounded build keeps to the two terms its budget was set for.
	var border []float64
	if shared == nil && !in.BordersInSlack {
		groups := make([]*Group, len(order))
		for i, g := range faceGroup {
			groups[i] = &in.Groups[g]
		}
		border, err = borderAreaTerms(budget, borderMesh{verts: verts, beta: in.VertexBound, tris: tris, adj: adj,
			faceOf: facetOrd, groups: groups, settled: in.RimsSettled, unplaced: in.Unplaced})
		if err != nil {
			return nil, nil, 0, err
		}
	}
	for ci, faces := range compFaces {
		for fi, f := range faces {
			if err := budget.Step(); err != nil {
				return nil, nil, 0, err
			}
			loopLen, err := facePerimeterUpper(f, budget)
			if err != nil {
				return nil, nil, 0, err
			}
			ord := 0
			if !budget.Replay {
				ord = compOrds[ci][fi]
			}
			delta, area, err := readProof(ord, f)
			if err != nil {
				return nil, nil, 0, err
			}
			geom := facetproof.FacetedAreaGeom(delta, loopLen, area)
			if border != nil {
				geom = min(geom, border[ord])
			}
			if in.faceGeom != nil {
				in.faceGeom[f] = geom
			}
			if in.BordersInSlack {
				geom = 0 // border is nil here, so the slack carries the whole term
			}
			bodyGeom = proofbound.AbsSumUpper(bodyGeom, geom)
			count := 0
			slop := 0.0
			if budget.Replay {
				pi, e := getPatch(f)
				if e != nil {
					return nil, nil, 0, e
				}
				count = countByPatch[pi]
				slop = slopByPatch[pi]
			} else {
				count = facetsOf[ord]
				slop = faceTermSlop[ord]
			}
			f.AreaBound = proofbound.AbsSumUpper(geom, in.AreaSlack, proofbound.SumSlop(count, f.Area), slop)
		}
	}

	// Shells and lumps: positive components are outer shells (one lump
	// each); a negative component is a void of its innermost positive
	// container.
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(members)), uint64(unsafe.Sizeof((*topo.FaceShell)(nil)))); err != nil {
			return nil, nil, 0, err
		}
		for range 2 {
			if err := budget.ReserveBytesMul(uint64(len(members)), uint64(unsafe.Sizeof((*topo.Lump)(nil)))); err != nil {
				return nil, nil, 0, err
			}
		}
	}
	shells := make([]*topo.FaceShell, len(members))
	var lumpOf map[int]*topo.Lump
	var lumps []*topo.Lump
	if budget.Replay {
		lumps = make([]*topo.Lump, 0, len(members))
	} else {
		lumpOf = map[int]*topo.Lump{}
	}
	for ci := range members {
		if err := budget.Step(); err != nil {
			return nil, nil, 0, err
		}
		if budget.Replay {
			if err := reserveReplayNode(budget, env.Alloc, "shell"); err != nil {
				return nil, nil, 0, err
			}
		}
		shells[ci] = env.Alloc.NewFaceShell()
		shells[ci].Void, shells[ci].Faces = compVol[ci].Sign() < 0, compFaces[ci]
		if compVol[ci].Sign() > 0 {
			if budget.Replay {
				if err := reserveReplayNode(budget, env.Alloc, "lump"); err != nil {
					return nil, nil, 0, err
				}
			}
			l := env.Alloc.NewLump()
			if budget.Replay {
				if err := budget.ReserveBytesMul(1, uint64(unsafe.Sizeof((*topo.FaceShell)(nil)))); err != nil {
					return nil, nil, 0, err
				}
			}
			l.Shells = []*topo.FaceShell{shells[ci]}
			if !budget.Replay {
				lumpOf[ci] = l
			}
			lumps = append(lumps, l)
		}
	}
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(compVol)), uint64(unsafe.Sizeof(int(0)))); err != nil {
			return nil, nil, 0, err
		}
	}
	parents, err := facetproof.VoidParents(budget, compVol, contains)
	if err != nil {
		return nil, nil, 0, err
	}
	for ci, parent := range parents {
		if parent >= 0 {
			if budget.Replay {
				return nil, nil, 0, fmt.Errorf("%w: replay void shell unsupported", decaderr.ErrUnsupported)
			}
			lumpOf[parent].Shells = append(lumpOf[parent].Shells, shells[ci])
		}
	}
	body.Lumps = lumps

	// Measurements: exact rational integrals over the held mesh, reported
	// with the composed proven bounds (§9: the bound shapes of the
	// verification design, composed from the operands' chord errors). The
	// volume helper is also the read-only interference evaluator's one source
	// of volume truth.
	if volRat == nil {
		var volF, volBound float64
		volF, volBound, volRat, err = facetproof.VolumeFromAudit(audit, in.VolSymDiff)
		volume = measurement.Measurement{Value: units.CubicMillimeters(volF),
			Exactness: measurement.ExactnessOf(volBound), Bound: units.CubicMillimeters(volBound)}
		if err != nil {
			return nil, nil, 0, err
		}
	}
	body.Volume = volume
	var moments [3]*big.Rat
	if budget.Replay {
		moments, err = facetproof.FirstMomentsReplay(ctx, budget, audit, tris)
	} else {
		moments, err = facetproof.FirstMomentsFromAudit(budget, audit, tris)
	}
	if err != nil {
		return nil, nil, 0, err
	}

	areaF, termSlop := 0.0, 0.0
	for i := range tris {
		if err := budget.Step(); err != nil {
			return nil, nil, 0, err
		}
		areaF += facetArea[i]
		termSlop = proofbound.AbsSumUpper(termSlop, facetSlop[i])
	}
	// The float area accumulation itself rounds, and the loop above sums
	// NAIVELY: charge the proven naive-summation bound, never a pairwise one
	// (internal/proofbound/bounds.go, proofbound.SumSlop), beside each term's
	// own evaluation charge, which a sliver facet's cancelling cross product
	// needs at the scale of its edge products (proofbound.FacetAreaTermSlop).
	// Both are ulp-scale in the total, so a genuinely tiny-bound planar boolean
	// stays tiny — and never zero, which would claim an exactness a float sum of
	// square roots does not have.
	areaBound := proofbound.AbsSumUpper(bodyGeom, in.AreaSlack, proofbound.SumSlop(len(tris), areaF), termSlop)
	body.Area = measurement.Measurement{
		Value:     units.SquareMillimeters(areaF),
		Exactness: measurement.ExactnessOf(areaBound),
		Bound:     units.SquareMillimeters(areaBound),
	}

	lo, hi := verts[0], verts[0]
	for _, v := range verts[1:] {
		if err := budget.Step(); err != nil {
			return nil, nil, 0, err
		}
		lo = r3.Vec{X: math.Min(lo.X, v.X), Y: math.Min(lo.Y, v.Y), Z: math.Min(lo.Z, v.Z)}
		hi = r3.Vec{X: math.Max(hi.X, v.X), Y: math.Max(hi.Y, v.Y), Z: math.Max(hi.Z, v.Z)}
	}
	// Min and Max are POSITIONS, and Bound is the error bound on them: a 3D
	// radius, not a per-axis extent (core §5.2). facetproof.FacetedExtremeError
	// gives each axis's error from each vertex's own facet bound; a corner can
	// be off on every axis at once, so the radius is the length of the three
	// (proofbound.BoxRadius).
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(verts)), uint64(unsafe.Sizeof(float64(0)))); err != nil {
			return nil, nil, 0, err
		}
	}
	vertexFacetDelta := facetproof.VertexFacetDeltas(len(verts), tris, facetDelta)
	var extremeErr [3]float64
	if budget.Replay {
		extremeErr, err = facetproof.FacetedExtremeErrorReplay(ctx, budget, verts, in.VertexBound, vertexFacetDelta, lo, hi)
	} else {
		extremeErr, err = facetproof.FacetedExtremeError(budget, verts, in.VertexBound, vertexFacetDelta, lo, hi)
	}
	if err != nil {
		return nil, nil, 0, err
	}
	boxBound := proofbound.BoxRadius(extremeErr)
	body.Bounds = measurement.Box{
		Min: lo, Max: hi,
		Exactness: measurement.ExactnessOf(boxBound),
		Bound:     units.Millimeters(boxBound),
	}

	// Centroid: the exact first moment over the exact volume; the bound is
	// the symmetric-difference mass displaced to the pair's own diameter,
	// with the diameter itself as the honest ceiling. A proven enclosure of
	// the true result can give a shorter distance. The held box alone cannot:
	// a true lump the held mesh lost lies outside it.
	var centroid r3.Vec
	var centroidBound float64
	if budget.Replay {
		centroid, centroidBound, err = replayCentroid(ctx, budget, moments, volRat, in.VolSymDiff, in.DPair)
		if err != nil {
			return nil, nil, 0, err
		}
	} else {
		tf := big.NewRat(1, 24)
		cx := centroidCoord(moments[0], tf, volRat)
		cy := centroidCoord(moments[1], tf, volRat)
		cz := centroidCoord(moments[2], tf, volRat)
		centroid.X, _ = cx.Float64()
		centroid.Y, _ = cy.Float64()
		centroid.Z, _ = cz.Float64()
		round := [3]float64{proofbound.RatAbsDiff(cx, centroid.X), proofbound.RatAbsDiff(cy, centroid.Y), proofbound.RatAbsDiff(cz, centroid.Z)}
		reach := in.DPair
		if e := in.Enclosure; e != nil {
			held := [3]float64{centroid.X, centroid.Y, centroid.Z}
			reach = math.Min(reach, math.Max(facetproof.CentroidReach(held, round, lo, hi),
				facetproof.CentroidReach(held, round, e.Lo, e.Hi)))
		}
		cenBound := facetproof.FacetedCentroidAllowance(in.VolSymDiff, reach, VolFloor(volRat, in.VolSymDiff))
		cenRound := proofbound.Radius3D(math.Max(round[0], math.Max(round[1], round[2])))
		centroidBound = proofbound.AbsSumUpper(cenBound, cenRound)
	}
	if shared != nil && !proofbound.FiniteVec(centroid) {
		return nil, nil, 0, errBoundedArithmetic
	}
	body.Centroid = measurement.VecMeasurement{
		Value:     centroid,
		Exactness: measurement.ExactnessOf(centroidBound),
		Bound:     units.Millimeters(centroidBound),
	}

	// The facet → face mapping, in the body's Faces() order, for Tessellate.
	if err := budget.Err(); err != nil {
		return nil, nil, 0, err
	}
	var faceOf []int
	if shared == nil {
		faceOf, err = facetproof.FaceIndices(ctx, topobuild.Faces(body), facetFace)
	} else if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof((*topo.Face)(nil)))); err != nil {
			return nil, nil, 0, err
		}
		orderedFaces := make([]*topo.Face, 0, len(tris))
		for _, l := range body.Lumps {
			for _, sh := range l.Shells {
				orderedFaces = append(orderedFaces, sh.Faces...)
			}
		}
		faceOf, err = faceIndicesBounded(ctx, shared, orderedFaces, facetFace)
	} else {
		faceOf, err = faceIndicesBounded(ctx, shared, topobuild.Faces(body), facetFace)
	}
	if err != nil {
		return nil, nil, 0, err
	}
	return body, faceOf, diameterReading, nil
}

// FaceAreaGeom is the geometric area term AssembleBody charged face f of the
// body it assembled from verts, beta and tris, whose facets are f's own, before
// the reading by its border (BorderAreaTerms): the smaller of its largest facet
// bound times its upper perimeter and its facets' summed perturbation
// allowance. A caller that replaces f's facets
// reads the term the old body published for f before it rebuilds.
func FaceAreaGeom(budget *proofbound.WorkBudget, f *topo.Face, verts []r3.Vec, beta []float64, tris [][3]int,
	facets []int) (float64, error) {
	own := make([][3]int, len(facets))
	faces := make([]*topo.Face, len(facets))
	for i, t := range facets {
		own[i], faces[i] = tris[t], f
	}
	faceDelta, faceFacetArea, err := facetproof.FaceProofs(budget, verts, own, faces, facetproof.FacetDeltas(own, beta))
	if err != nil {
		return 0, err
	}
	loopLen, err := facePerimeterUpper(f, budget)
	if err != nil {
		return 0, err
	}
	return facetproof.FacetedAreaGeom(faceDelta[f], loopLen, faceFacetArea[f]), nil
}

// facePerimeterUpper reads every loop's edge lengths and error bounds
// and returns proofbound.PerimeterUpper over them.
func facePerimeterUpper(f *topo.Face, budget *proofbound.WorkBudget) (float64, error) {
	var lengths, bounds []float64
	if budget != nil && budget.Replay {
		n := 0
		for _, l := range f.Loops {
			if len(l.CoEdges) > int(^uint(0)>>1)-n {
				return 0, fmt.Errorf("%w: perimeter size", decaderr.ErrUnsupported)
			}
			n += len(l.CoEdges)
		}
		for range 2 {
			if err := budget.ReserveBytesMul(uint64(n), uint64(unsafe.Sizeof(float64(0)))); err != nil {
				return 0, err
			}
		}
		lengths = make([]float64, 0, n)
		bounds = make([]float64, 0, n)
	} else {
		n := 0
		for _, l := range f.Loops {
			n += len(l.CoEdges)
		}
		lengths = make([]float64, 0, n)
		bounds = make([]float64, 0, n)
	}
	for _, l := range f.Loops {
		for _, ce := range l.CoEdges {
			lengths = append(lengths, ce.Edge.Length)
			bounds = append(bounds, ce.Edge.LengthBound)
		}
	}
	return proofbound.PerimeterUpper(budget, lengths, bounds)
}

// centroidCoord is (moment/24) / volume, exact.
func centroidCoord(m, tf, vol *big.Rat) *big.Rat {
	c := new(big.Rat).Mul(m, tf)
	return c.Quo(c, vol)
}

// VolFloor is the proven lower bound on the true volume: the held volume minus
// the symmetric-difference bound, floored at zero. The rational→float rounding
// can go UP, which would overstate the floor and understate every bound divided
// by it, so it is nudged back down first.
func VolFloor(vol *big.Rat, sym float64) float64 {
	v, _ := vol.Float64()
	v = math.Nextafter(v, math.Inf(-1))
	rem := v - sym
	if rem <= 0 {
		return 0
	}
	return rem
}

// closedKind reports whether a whole surface of s's kind bounds a solid.
func closedKind(s surfacegeom.Surface) bool {
	return s.Kind() == surfacegeom.KindSphere || s.Kind() == surfacegeom.KindTorus
}
