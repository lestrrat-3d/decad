package revolveshell

import (
	"context"
	"fmt"
	"math"
	"slices"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/coneaxis"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pointcone"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveproof"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// SectorJoinDefaultCeiling is the boundary bound, in mm, a sector join may
// publish unless a caller sets a smaller one through RebuildSectorsJoin.
const SectorJoinDefaultCeiling = 0.1

const (
	sectorJoinMaxAuditTriangles = 1_200_000
	sectorJoinStreamTriangles   = 1_000_000
)

type sectorVolumeRefineError struct{ gain, bound float64 }

type sectorCapRefineError struct{ limit float64 }

// sectorAuditLimitError reports that the joined mesh exceeds an audit ceiling,
// its triangle count or its crossing-scan work, so a coarser cap subdivision
// may still fit. cause is the refusal to report when none does.
type sectorAuditLimitError struct{ cause error }

func (e sectorAuditLimitError) Error() string { return e.cause.Error() }

func (e sectorAuditLimitError) Unwrap() error { return e.cause }

// sectorCapRounds is the finest cap subdivision a sector starts from.
const sectorCapRounds = 4

func (r *sectorCapRefineError) Error() string {
	return fmt.Sprintf("%v: joined sectors need a finer cone cap", decaderr.ErrUnsupported)
}

func (r *sectorVolumeRefineError) Error() string {
	return fmt.Sprintf("%v: joined sectors have no certified occupied volume", decaderr.ErrUnsupported)
}

// SectorAttempt is one construction attempt of a sector join: the angular sag
// allowance it ran at.
type SectorAttempt struct {
	Sag   float64
	Built bool
}

var sectorAttemptObserver atomic.Pointer[func(SectorAttempt)]

// ObserveSectorAttempts reports every sector-join construction attempt to
// observe until the returned function is called. It exists so a test can prove
// which attempts a build made; it never changes a build.
func ObserveSectorAttempts(observe func(SectorAttempt)) (stop func()) {
	sectorAttemptObserver.Store(&observe)
	return func() { sectorAttemptObserver.Store(nil) }
}

// TraceSectorLoop sets cert's exterior loop, its root-contact sector angles
// and its crossing bound from the certified source boundary.
func TraceSectorLoop(cert *facetedrecord.RevolveLoftSectorCertificate) error {
	path, bound, err := revolveproof.RevolveExteriorPath(cert.Base, cert.Boundary,
		cert.Trim.Base.PointSection.Source, cert.Section)
	if err != nil {
		return err
	}
	lo, hi, ok := revolveproof.RevolveRootAngles(path)
	if !ok {
		return decaderr.ErrUnsupported
	}
	cert.Sector, cert.CrossingBound = [2]float64{lo, hi}, bound
	cert.Loop = path
	return nil
}

// BuildSectorsJoin reconstructs all admitted sectors against one
// authenticated Revolve source and builds the joined body in env. The joined
// mesh is never an input geometry. sources[0] is the unplaced trimmed source;
// the rest are its placed copies. The result's payload retains cert, its
// Revolve, the sources and the shared section ring, so a later Union rebuilds
// from them and a later Cut reads the ring.
func BuildSectorsJoin(ctx context.Context, env topo.Env,
	cert *facetedrecord.RevolveLoftSectorCertificate, sources []facetedrecord.Payload) (*topo.Body, error) {
	return buildSectorsJoin(ctx, env, cert, sources, nil, SectorJoinDefaultCeiling)
}

// RebuildSectorsJoin rebuilds the join retained in rec with the cap
// refinement run until the join's boundary bound is at most ceiling, in mm.
// It reads rec's certificate, first source and placed sources, never the held
// mesh, so the result has new vertices and the same solid. The result retains
// ceiling, so a later serial union keeps it. ceiling is clamped to
// [0, SectorJoinDefaultCeiling] and to the record's own ceiling, so a rebuild
// never loosens what rec holds. A ceiling the join cannot meet is
// decaderr.ErrUnsupported naming it.
func RebuildSectorsJoin(ctx context.Context, env topo.Env,
	rec *facetedrecord.RevolveLoftJoinRecord, ceiling float64) (*topo.Body, error) {
	if rec == nil || rec.Certificate == nil {
		return nil, fmt.Errorf("%w: sector join has no retained source", decaderr.ErrUnsupported)
	}
	ceiling = min(ceiling, SectorJoinDefaultCeiling, RecordCeiling(rec))
	if !(ceiling > 0) {
		return nil, fmt.Errorf("%w: sector join ceiling %g mm admits no mesh", decaderr.ErrUnsupported, ceiling)
	}
	sources := make([]facetedrecord.Payload, 0, 1+len(rec.Placed))
	sources = append(sources, rec.First)
	sources = append(sources, rec.Placed...)
	return buildSectorsJoin(ctx, env, rec.Certificate, sources, nil, ceiling)
}

// RecordCeiling returns the boundary-bound ceiling rec was built under.
func RecordCeiling(rec *facetedrecord.RevolveLoftJoinRecord) float64 {
	if rec.Ceiling > 0 {
		return rec.Ceiling
	}
	return SectorJoinDefaultCeiling
}

func buildSectorsJoin(ctx context.Context, env topo.Env,
	cert *facetedrecord.RevolveLoftSectorCertificate, sources []facetedrecord.Payload,
	grouping *sectorGrouping, ceiling float64) (*topo.Body, error) {
	if cert == nil || cert.Trim == nil || cert.Blank == nil ||
		len(sources) == 0 || len(sources) > 128 ||
		!facetedrecord.PointSourceCurrent(cert.Trim.Base.PointSection) {
		return nil, fmt.Errorf("%w: sector source is incomplete or stale", decaderr.ErrUnsupported)
	}
	body, ring, err := buildSectorsJoinRefined(ctx, env, cert, sources, grouping, ceiling)
	if err != nil {
		return nil, err
	}
	payload, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return nil, decaderr.ErrUnsupported
	}
	payload.RevolveLoftJoin = &facetedrecord.RevolveLoftJoinRecord{Certificate: cert,
		Blank: cert.Blank, First: sources[0],
		Placed: append([]facetedrecord.Payload(nil), sources[1:]...), CapRing: ring,
		BoundaryBound: payload.MeshBound, VolumeBound: payload.VolSymDiff,
		AreaBound: payload.AreaSlack}
	if ceiling < SectorJoinDefaultCeiling {
		payload.RevolveLoftJoin.Ceiling = ceiling
	}
	body.Payload = payload
	return body, nil
}

// buildSectorsJoinRefined makes at most eight construction attempts. A cap
// refusal lowers the cone cap limit, a cap snap refusal quarters the angular
// sag allowance, and an occupied-volume refusal scales it by a factor from
// 0.1 to 0.5 set by the measured margin before the next attempt.
func buildSectorsJoinRefined(ctx context.Context, env topo.Env,
	cert *facetedrecord.RevolveLoftSectorCertificate,
	sources []facetedrecord.Payload, grouping *sectorGrouping,
	ceiling float64) (*topo.Body, *facetedrecord.RevolvedSectionRing, error) {
	if grouping == nil {
		var err error
		if grouping, err = sectorGroups(cert, sources); err != nil {
			return nil, nil, err
		}
	}
	sag := 0.01
	if cert.Boundary.FitRoute {
		sag = 0.0025
	}
	capLimit := math.Inf(1)
	rounds := sectorCapRounds
	if len(sources) >= 4 {
		rounds -= 2
	}
	if !grouping.separate {
		// The mesh Boolean also joins such sets, with a volume bound near the
		// lugs' own. A finer ring keeps the hub's share of it as small, and
		// coarser caps leave Verify's contact audit room for the ring.
		sag = 0.0025
		rounds = min(rounds, sectorCapRounds-1)
	}
	attempt := -1
	for {
		attempt++
		body, ring, err := buildSectorsJoinAtSag(ctx, env, cert, sources, grouping.groups, sag, capLimit, rounds, ceiling)
		if observe := sectorAttemptObserver.Load(); observe != nil {
			(*observe)(SectorAttempt{Sag: sag, Built: err == nil})
		}
		if err == nil {
			return body, ring, nil
		}
		// Every sector carries the same cap, so the joined mesh grows with the
		// sector count. A coarser start fits more sectors; the cap bound check
		// and the cap refinement below add cells back only where they are
		// needed. This step does not use up one of the eight attempts.
		if _, limit := err.(sectorAuditLimitError); limit && rounds > 0 {
			rounds--
			attempt--
			continue
		}
		if refine, ok := err.(*sectorCapRefineError); ok {
			if attempt == 7 || !(refine.limit > 0 && refine.limit < capLimit) {
				return nil, nil, err
			}
			capLimit = refine.limit
			continue
		}
		if _, snap := err.(*sectorSnapError); snap {
			if attempt == 7 {
				return nil, nil, err
			}
			sag *= 0.25
			continue
		}
		refine, ok := err.(*sectorVolumeRefineError)
		if !ok || refine.gain <= 0 || refine.bound <= 0 || attempt == 7 {
			return nil, nil, err
		}
		factor := max(0.1, min(0.5, 0.5*refine.gain/refine.bound))
		next := sag * factor
		if next <= 0 || next >= sag || math.IsNaN(next) {
			return nil, nil, err
		}
		sag = next
	}
}

// sectorCap triangulates one sector's cap in the source plane and splits it
// until its cone-map departure is at most capLimit. The root arc's stations all
// lie on the arc before the cap is triangulated: each gap of angles inside the
// sector is halved rootSplits times. No later split adds one, so every cell stays
// on the tooth's side of the arc the ring holds. A first split past maxCells cells
// and boundary edges refuses with sectorAuditLimitError before anything is built.
func sectorCap(ctx context.Context, cert *facetedrecord.RevolveLoftSectorCertificate, path []pointcone.SectorNode,
	angles []float64, sector [2]float64, capLimit float64, rounds, rootSplits, maxCells int) (
	[]pointcone.SectorNode, [][3]int, []pointcone.SectorEdge, float64, error) {
	stations := rootAnglesSize(angles, sector, rootSplits, maxCells)
	if _, _, ok := pointcone.SectorCapSize(len(path)+stations, stations+1, rounds, maxCells); !ok {
		return nil, nil, nil, 0, sectorAuditLimitError{cause: fmt.Errorf(
			"%w: joined sectors exceed the audit mesh limit", decaderr.ErrUnsupported)}
	}
	frame := cert.Base.PointSection.Source.Frame
	nodes, err := RevolveSectorCapBoundary(path, cert.Section, frame,
		splitRootAngles(angles, sector, rootSplits), sector)
	if err != nil {
		return nil, nil, nil, 0, err
	}
	caps, err := pointcone.SectorTriangulate(ctx, nodes, frame)
	if err != nil {
		return nil, nil, nil, 0, triangulation.WrapLoftError(err)
	}
	nodes, caps, edges, farRound, err := pointcone.SectorSubdivide(ctx, nodes, caps, rounds)
	if err != nil || math.IsInf(capLimit, 1) {
		return nodes, caps, edges, farRound, err
	}
	for round := range 4 {
		upper, lower, err := SectorConeCapBounds(nodes, caps, cert.Trim)
		if err != nil {
			return nil, nil, nil, 0, err
		}
		if max(upper, lower) <= capLimit {
			return nodes, caps, edges, farRound, nil
		}
		if round == 3 {
			break
		}
		var extraRound float64
		nodes, caps, edges, extraRound, err = SectorRefineCap(ctx, nodes, caps, edges, cert.Trim, capLimit, maxCells)
		if err != nil {
			return nil, nil, nil, 0, err
		}
		farRound = proofbound.AbsSumUpper(farRound, extraRound)
	}
	return nil, nil, nil, 0, fmt.Errorf("%w: sector cap refinement is exhausted", decaderr.ErrUnsupported)
}

func buildSectorsJoinAtSag(ctx context.Context, env topo.Env,
	cert *facetedrecord.RevolveLoftSectorCertificate, sources []facetedrecord.Payload, groups []sectorGroup,
	sagAllowance, capLimit float64, capRounds int, ceiling float64) (*topo.Body, *facetedrecord.RevolvedSectionRing, error) {
	section, record, base := cert.Section, cert.Trim, cert.Base
	var err error
	var anchor *SectorSeamAnchor
	if cert.Boundary.ChargedSide {
		if anchor, err = sectorSeamAnchor(section.AngleBasis(), groups); err != nil {
			return nil, nil, err
		}
	}
	regularSource, _, err := revolveSectionAngles(section, cert.Sector, sagAllowance, nil)
	if err != nil {
		return nil, nil, err
	}
	maxCells := sectorJoinMaxAuditTriangles / (2 * len(sources))
	motions := make([]r3.Transform, len(groups))
	charges := make([]massmoment.MapCharge, len(groups))
	drifts, sourceMeshBounds := make([]float64, len(groups)), make([]float64, len(groups))
	shapes, own := make([]*sectorShape, len(groups)), make([]SectorOwnCap, len(groups))
	var common *sectorShape // the cap of every sector that crosses none
	for i := range groups {
		g := &groups[i]
		alone := len(g.Members) == 1
		if shapes[i] = common; !alone || common == nil {
			// A seam under a lone sector puts its station on their common cap.
			var seam *float64
			if anchor != nil && anchor.Sector >= 0 &&
				(anchor.Sector == i || alone && len(groups[anchor.Sector].Members) == 1) {
				seam = &anchor.Angle
			}
			shapes[i], err = newSectorShape(ctx, cert, g, sagAllowance, seam, capLimit, capRounds, maxCells)
			if err != nil {
				return nil, nil, err
			}
		}
		if alone {
			common = shapes[i]
		}
		motions[i], charges[i], drifts[i] = g.Motion, g.Charge, g.Drift
		own[i] = SectorOwnCap{Nodes: shapes[i].nodes, Edges: shapes[i].edges,
			RootContactIndex: len(g.Path) - 1, Round: g.Round}
		for _, member := range g.Members {
			sourceMeshBounds[i] = max(sourceMeshBounds[i], sources[member].MeshBound)
		}
	}
	seam, err := RevolveSectorSeam(section.AngleBasis(), cert.Loop, motions)
	if err != nil {
		return nil, nil, err
	}
	for anchor != nil && seam > 0 {
		seam -= 2 * math.Pi
	}
	planInput := SectorJoinInput{
		Own:     own,
		Motions: motions, Charges: charges, Drifts: drifts, SourceCrossingBound: cert.CrossingBound,
		SourceMeshBounds: sourceMeshBounds,
		Seam:             seam, MinRadius: min(section.RootStart.V, section.RootEnd.V),
		RegularSource: regularSource, Anchor: anchor,
	}
	if section.General != nil {
		if err := GeneralPlanInput(&planInput, section); err != nil {
			return nil, nil, err
		}
	}
	plans, angles, err := PrepareSectorJoinPlans(planInput)
	if err != nil {
		return nil, nil, err
	}
	sectors := make([][2]float64, len(plans))
	for i := range plans {
		sectors[i] = plans[i].Sector
	}
	mesh := &facetedrecord.JoinedMesh{}
	ring, ringCharge, err := buildRevolvedSectionRing(mesh, section, angles, sectors, sagAllowance,
		cert.Boundary.ChargedSide)
	if err != nil {
		return nil, nil, err
	}
	sectionSag := ringCharge.sag
	toolGap, ok := RevolveSectionToolGap(section, record)
	if !ok {
		return nil, nil, fmt.Errorf("%w: cone tools do not meet the recorded meridian", decaderr.ErrUnsupported)
	}
	baseArea, err := proofbound.PerturbedAreaUpperContext(ctx, base.Verts,
		base.Tris, base.MeshBound)
	if err != nil {
		return nil, nil, err
	}
	boundInput := SectorJoinBoundInput{
		BaseMeshBound: base.MeshBound, BaseVolSymDiff: base.VolSymDiff,
		BaseAreaSlack: base.AreaSlack, BaseArea: baseArea,
		SectionSag: sectionSag, ConeGap: section.ConeGap, ToolGap: toolGap,
		Ceiling: ceiling,
	}
	bounds := NewSectorJoinBounds()
	samples := make(map[*sectorShape]*SectorSamples, 1)
	capBound, capTriangleLimit := 0.0, uint64(0)
	for i := range plans {
		plan := &plans[i]
		group, shape := &groups[i], shapes[i]
		if samples[shape] == nil {
			samples[shape] = &SectorSamples{}
		}
		placed := make([][]facetedrecord.Group, len(group.Members))
		for k, member := range group.Members {
			if member != 0 {
				placed[k] = sources[member].Groups
			}
		}
		baseGroup := len(mesh.Groups)
		cone := baseGroup + len(placed)*(len(record.Base.Groups)-1)
		plan.CapGroups = [2]int{cone, cone + 1}
		plan.NodeRound, plan.Snap, err = BuildRevolveSectorMesh(mesh, ring, section,
			plan.Nodes, shape.nodes, shape.caps, shape.edges, plan.RootNode, record, plan.Motion, placed, samples[shape])
		if err != nil {
			return nil, nil, err
		}
		capBound = max(capBound, shape.upperBound, shape.lowerBound)
		capTriangleLimit += uint64(len(group.Members)) * uint64(2*len(shape.caps)+2*len(shape.edges))
		input, err := group.boundInput(ctx, boundInput, shape, sources)
		if err != nil {
			return nil, nil, err
		}
		if err := AccumulateSectorJoinBounds(&bounds, *plan, input, i); err != nil {
			return nil, nil, err
		}
	}
	if cert.Boundary.ChargedSide {
		retainSourceTags(mesh.Groups, section, ring, plans)
	}
	bound := proofbound.AbsSumUpper(sectionSag, bounds.LocalBound)
	if proofbound.IsNonFinite(bound) || bound > ceiling {
		if bounds.CapRefinePossible && bounds.RefineCapLimit > 0 &&
			bounds.RefineCapLimit < capLimit && capBound > bounds.RefineCapLimit {
			return nil, nil, &sectorCapRefineError{limit: bounds.RefineCapLimit}
		}
		return nil, nil, fmt.Errorf("%w: joined sectors cannot meet the %g mm boundary proof (reached %g mm)",
			decaderr.ErrUnsupported, ceiling, bound)
	}
	if err := tessellation.OrientJoinedMesh(mesh.Verts, mesh.Tris); err != nil {
		return nil, nil, err
	}
	count := len(mesh.Tris)
	ringLimit := uint64(2) * uint64(len(section.Spans)-1) * uint64(len(angles))
	maxTriangles, sumOK := proofbound.WallCheckedAdd(ringLimit, capTriangleLimit)
	if !sumOK || count == 0 || uint64(count) > maxTriangles || maxTriangles > sectorJoinMaxAuditTriangles {
		return nil, nil, sectorAuditLimitError{cause: fmt.Errorf(
			"%w: joined sectors exceed the audit mesh limit", decaderr.ErrUnsupported)}
	}
	roundEnvelope := proofbound.AbsSumUpper(sectionSag, bounds.LocalRound)
	area, areaForArea, err := proofbound.PerturbedAreaUpperPairContext(ctx, mesh.Verts,
		mesh.Tris, roundEnvelope, bound)
	if err != nil {
		return nil, nil, err
	}
	// The mesh is the boundary of the polygonal hub and of the held sectors with
	// the root faces they share cancelled. Hub and polygons differ only in the
	// wedges between each span's circles and chords, whose sum the ring charges.
	// Outside the wedges both solids cut the sectors at the same root, so what
	// is left is the sectors' own errors. Rounding moves the assembled facets.
	// agent-docs/revolve-loft-design.md, "Sector construction", has the proof.
	volumeGap := proofbound.AbsSumUpper(bounds.SourceVolume, ringCharge.volume,
		proofbound.SweptVolumeAllow(proofbound.AbsSumUpper(ringCharge.round, bounds.LocalRound), area))
	blankArea := cert.Blank.Area
	areaSlack := proofbound.AbsSumUpper(areaForArea,
		blankArea.Value.Base(), blankArea.Bound.Base(), bounds.SourceArea)
	if proofbound.IsNonFinite(volumeGap) || proofbound.IsNonFinite(areaSlack) {
		return nil, nil, fmt.Errorf("%w: joined sectors have no finite measure proof", decaderr.ErrUnsupported)
	}
	vertexBound := make([]float64, len(mesh.Verts))
	for i := range vertexBound {
		vertexBound[i] = bound
	}
	payload := facetedrecord.Payload{Verts: mesh.Verts, Tris: mesh.Tris, Src: mesh.Src,
		Groups: mesh.Groups, VertexBound: vertexBound, ContactAudited: true,
		MeshBound: bound, VolSymDiff: volumeGap, AreaSlack: areaSlack,
		DPair: base.DPair, Xform: r3.Identity()}
	body, err := facetedrecord.Build(ctx, env, payload)
	if err != nil {
		return nil, nil, err
	}
	sectorCount := len(sources)
	capGroups := make([][2]int, len(plans))
	for i := range plans {
		capGroups[i] = plans[i].CapGroups
	}
	facetedrecord.LeaveCheck(body, func(ctx context.Context) error {
		return checkSectorJoin(ctx, mesh, capGroups, capPatchAxes(section.Axis), sectorCount)
	})
	blankVolume, err := solidVolume(cert.Blank)
	if err != nil {
		return nil, nil, err
	}
	joinedVolume, err := solidVolume(body)
	if err != nil {
		return nil, nil, err
	}
	gain := joinedVolume.Value.Base() - blankVolume.Value.Base() - blankVolume.Bound.Base()
	// The whole sag swept over the area, not the smaller stated bound, asks for
	// a finer ring, so a small gain keeps a mesh close to it.
	coarse := proofbound.AbsSumUpper(bounds.SourceVolume, proofbound.SweptVolumeAllow(roundEnvelope, area))
	if coarse = max(coarse, joinedVolume.Bound.Base()); gain <= coarse {
		return nil, nil, &sectorVolumeRefineError{gain: gain, bound: coarse}
	}
	return body, &ring, nil
}

// retainSourceTags marks the Revolve's faces and the sectors' cap cones as
// retained, with the fields a mesh Boolean of the same operands copies from
// them (agent-docs/faceted-source-retention-design.md §3.1), so a later
// operation reads an untouched face or rim as it reads one of that Boolean.
// Every face of the join is a piece of the operand face its group names, and
// recordedSection admits only an unplaced Revolve, so its tags state no
// placement departure. A sector's flanks have no tag to retain. Each group also
// stays Structural, so a face too close to its cone's apex for the retained
// reading keeps the surface this builder authenticated.
func retainSourceTags(groups []facetedrecord.Group, section facetedrecord.RevolveSectionCertificate,
	ring facetedrecord.RevolvedSectionRing, plans []SectorJoinPlan) {
	ordinals := map[*topo.Face]int{}
	for i, face := range topobuild.Faces(section.Blank) {
		ordinals[face] = i
	}
	for i, id := range ring.Groups {
		if id < 0 {
			continue
		}
		face := section.Spans[i].Face
		group, ok := facetedrecord.SourceTag(face, false)
		if !ok {
			continue
		}
		group.TruePlane = facetedrecord.SourceTruePlane(group, face)
		group.Origins, group.Planar = groups[id].Origins, groups[id].Planar
		group.Upstream = slices.Clone(face.Upstream)
		group.Source = facetedrecord.FaceSource(section.Blank.Origin.Producer, 0, ordinals[face], face)
		group.Structural = true
		groups[id] = group
	}
	for i := range plans {
		for _, id := range plans[i].CapGroups {
			groups[id].Retained, groups[id].Structural = true, true
		}
	}
}

// checkSectorJoin audits joined sectors: the vertex links must be cycles and no
// two facets may make contact. capGroups holds each sector's two cap groups.
func checkSectorJoin(ctx context.Context, mesh *facetedrecord.JoinedMesh, capGroups [][2]int, axes [2]int,
	sectors int) error {
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Verts), mesh.Tris); err != nil {
		return err
	}
	count := len(mesh.Tris)
	pairCount, pairOK := proofbound.WallChoose2(uint64(count))
	workCeiling, workOK := proofbound.WallCheckedMul(25_000_000, uint64(sectors))
	if !pairOK || !workOK {
		return fmt.Errorf("%w: joined sectors exceed the audit work limit", decaderr.ErrUnsupported)
	}
	scans := min(pairCount, workCeiling)
	patches := make([]loftmesh.ProjectedPatch, 2*len(capGroups))
	patchByGroup := make(map[int]int, len(patches))
	for i, groups := range capGroups {
		for side, group := range groups {
			patch := 2*i + side
			patches[patch].Axes = axes
			patchByGroup[group] = patch
		}
	}
	for i, group := range mesh.Src {
		if patch, ok := patchByGroup[group]; ok {
			patches[patch].Triangles = append(patches[patch].Triangles, i)
		}
	}
	audit := loftmesh.LoftCrossingAuditBoundedProjectedPatches
	if count > sectorJoinStreamTriangles {
		audit = loftmesh.LoftCrossingAuditBoundedProjectedPatchesStreaming
	}
	// NewWorkBudget's budget replays the audit's bulk steps (its parallel
	// walks' and pair checks' StepN) in one move per poll instead of one call
	// per step.
	return audit(proofbound.NewWorkBudget(ctx), mesh.Verts, mesh.Tris, patches, count, scans)
}

// capPatchAxes returns the coordinate plane the sector cap patches project
// onto: the plane that drops the index of the axis's largest |A_k|, {1, 2}
// for +X (agent-docs/revolve-axis-design.md §5.8). A patch whose projection
// proof fails keeps its pairs in the exact contact audit, so the choice
// changes the audit's work and never its answer.
func capPatchAxes(axis coneaxis.Axis) [2]int {
	if axis.Canonical() {
		return [2]int{1, 2}
	}
	a := axis.Vec()
	components := [3]float64{math.Abs(a.X), math.Abs(a.Y), math.Abs(a.Z)}
	drop := 0
	for k := 1; k < 3; k++ {
		if components[k] > components[drop] {
			drop = k
		}
	}
	return [3][2]int{{1, 2}, {0, 2}, {0, 1}}[drop]
}

// solidVolume reads n's enclosed volume. A body that is not a solid encloses
// none, and the reading is decaderr.ErrNotSolid.
func solidVolume(n *topo.Body) (measurement.Measurement, error) {
	if !n.Solid {
		return measurement.Measurement{}, decaderr.ErrNotSolid
	}
	return n.Volume, nil
}
