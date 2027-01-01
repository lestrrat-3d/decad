package revolveshell

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// SectorTrimCut handles a Cut of a Revolve/point-Loft join by a Revolve about
// the same axis that stands wholly past every sector along it. The tool then
// meets no sector, so the result is the join of the sectors to the cut
// Revolve: it cuts the recorded Revolve by the exact common-axis route,
// certifies the recorded sector against the cut section and rebuilds the join
// (agent-docs/revolve-loft-design.md, "Coaxial trim Cut"). It covers a
// certificate about world +X. It reports false, with no error, for anything
// else and for any step that does not pass, so the ordinary Boolean keeps the
// pair.
func SectorTrimCut(ctx context.Context, op meshbool.OperationKind, env topo.Env,
	target, tool *topo.Body) (*topo.Body, bool, error) {
	if op != meshbool.OpCut {
		return nil, false, nil
	}
	rec, ok := trimmableJoin(target)
	if !ok || !clearOfSectors(rec, tool) {
		return nil, false, nil
	}
	body, ok := trimJoin(ctx, env, rec, tool)
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	return body, ok, nil
}

// trimmableJoin returns the record of an unplaced, unmodified join about +X.
func trimmableJoin(target *topo.Body) (*facetedrecord.RevolveLoftJoinRecord, bool) {
	joined, ok := target.Payload.(facetedrecord.Payload)
	if !ok || joined.Xform != r3.Identity() {
		return nil, false
	}
	rec := joined.RevolveLoftJoin
	if rec == nil || rec.Certificate == nil || rec.Certificate.Trim == nil || rec.Blank == nil ||
		rec.Certificate.Section.General != nil || sectorJoinMixedAxis(rec) ||
		rec.BoundaryBound != joined.MeshBound || rec.VolumeBound != joined.VolSymDiff ||
		rec.AreaBound != joined.AreaSlack {
		return nil, false
	}
	return rec, true
}

// clearOfSectors reports whether tool is an unplaced Revolve about world +X
// whose bounding box lies past every recorded sector along the axis. A true
// sector lies within its source's mesh bound of the held vertices, and a turn
// about +X moves no point along it.
func clearOfSectors(rec *facetedrecord.RevolveLoftJoinRecord, tool *topo.Body) bool {
	rp, ok := tool.Payload.(revolveplan.Payload)
	if !ok || rp.Xform != r3.Identity() || rp.AxisVec != (r3.Vec{X: 1}) {
		return false
	}
	box := tool.Bounds
	slack := box.Bound.Base()
	low, high := math.Nextafter(box.Min.X-slack, math.Inf(-1)), math.Nextafter(box.Max.X+slack, math.Inf(1))
	sources := append([]facetedrecord.Payload{rec.First}, rec.Placed...)
	past, short := true, true
	for _, source := range sources {
		for _, v := range source.Verts {
			past = past && math.Nextafter(v.X+source.MeshBound, math.Inf(1)) < low
			short = short && math.Nextafter(v.X-source.MeshBound, math.Inf(-1)) > high
		}
	}
	return past || short
}

// trimJoin cuts rec's Revolve by tool and rebuilds the join on the result. It
// reports false when any step does not pass.
func trimJoin(ctx context.Context, env topo.Env, rec *facetedrecord.RevolveLoftJoinRecord,
	tool *topo.Body) (*topo.Body, bool) {
	cut, admitted, empty, err := revolveplan.PrepareCommonAxis(ctx, meshbool.OpCut, rec.Blank, tool)
	if err != nil || !admitted || empty || cut.SectionDelta != 0 {
		return nil, false
	}
	blank, err := revolveplan.Build(ctx, env, cut, freeform.NewFreeformWork())
	if err != nil {
		return nil, false
	}
	names, ok := operandNames(ctx, blank, rec, tool)
	if !ok {
		return nil, false
	}
	cert, ok := recertify(rec.Certificate, blank)
	if !ok || TraceSectorLoop(cert) != nil {
		return nil, false
	}
	cert.Section.Spans = slices.Clone(cert.Section.Spans)
	for i, span := range cert.Section.Spans {
		if span.Face != nil {
			cert.Section.Spans[i].Origins = names[span.Face]
		}
	}
	sources := append([]facetedrecord.Payload{rec.First}, rec.Placed...)
	body, err := buildSectorsJoin(ctx, env, cert, sources, nil, RecordCeiling(rec))
	if err != nil {
		return nil, false
	}
	return body, true
}

// recertify asks the recorded sector's boundary question of blank's section,
// under the proof old took. Exactly one conical face must pass.
func recertify(old *facetedrecord.RevolveLoftSectorCertificate,
	blank *topo.Body) (*facetedrecord.RevolveLoftSectorCertificate, bool) {
	var selected *facetedrecord.RevolveLoftSectorCertificate
	for _, section := range RootCandidates(blank) {
		boundary, ok := sectorBoundary(old.Trim, section, old.Boundary.ChargedSide)
		if !ok {
			continue
		}
		if selected != nil {
			return nil, false
		}
		cert := *old
		cert.Blank, cert.Section, cert.Boundary = blank, section, boundary
		cert.Loop, cert.CrossingBound = nil, 0
		selected = &cert
	}
	return selected, selected != nil
}

// publishedNames maps each role of the recorded Revolve's faces to the names
// the join gives that face. After an earlier trim the recorded Revolve is
// itself a cut body, whose own roles no join face carries.
func publishedNames(spans []facetedrecord.RevolveSectionSpan) map[provenance.Ref][]provenance.Ref {
	published := make(map[provenance.Ref][]provenance.Ref)
	for _, span := range spans {
		if span.Face == nil {
			continue
		}
		for _, ref := range span.Face.Origins {
			published[ref] = span.Origins
		}
	}
	return published
}

// operandNames splits the roles of each face of the cut Revolve. The face keeps
// its own, which the source admission reads, and the returned map holds those of
// the operand faces it lies in, which are the names the mesh Cut gives the
// face, with each role of rec's Revolve replaced by its published names. It
// reports false when a face lies in no operand face.
func operandNames(ctx context.Context, blank *topo.Body, rec *facetedrecord.RevolveLoftJoinRecord,
	tool *topo.Body) (map[*topo.Face][]provenance.Ref, bool) {
	if boolupstream.Attach(ctx, meshbool.OpCut, blank, rec.Blank, tool) != nil {
		return nil, false
	}
	own := blank.Origin.Producer
	published := publishedNames(rec.Certificate.Section.Spans)
	names := make(map[*topo.Face][]provenance.Ref)
	for _, face := range topobuild.Faces(blank) {
		var ours, theirs []provenance.Ref
		for _, ref := range face.Origins {
			if ref.Producer == own {
				ours = append(ours, ref)
				continue
			}
			inherited, ok := published[ref]
			if !ok {
				inherited = []provenance.Ref{ref}
			}
			for _, name := range inherited {
				if !slices.Contains(theirs, name) {
					theirs = append(theirs, name)
				}
			}
		}
		if len(theirs) == 0 {
			return nil, false
		}
		face.Origins, names[face] = ours, theirs
	}
	return names, true
}
