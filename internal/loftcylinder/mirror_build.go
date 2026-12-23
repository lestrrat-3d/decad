package loftcylinder

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// BuildMirrorJoin builds the mirrored Loft/cylinder Union from its certified
// lower circular Join lowerHalf: it reflects the lower slab by reflection in
// env, assembles the joined shell, leaves its audit unrun, gives the cap groups the blank's and every pair's cap
// origins and the blank's planar cap tags, and records blank, the source
// Join, pairs and lowerHalf for a later Union or bore. env.Ref names the
// result's cap roles.
func BuildMirrorJoin(ctx context.Context, env topo.Env, blank *topo.Body, pairs []*topo.Body,
	source *facetedrecord.LoftMirrorJoinRecord, lowerHalf *topo.Body, reflection r3.Transform,
	bridgeBound, bridgeVolume float64) (*topo.Body, error) {
	lower, ok := lowerHalf.Payload.(facetedrecord.Payload)
	if !ok || lower.LoftCylinderJoin == nil || !lower.ContactAudited || lower.Xform != r3.Identity() {
		return nil, fmt.Errorf("%w: mirrored cylinder's lower slab has no audited source", decaderr.ErrUnsupported)
	}
	upperHalf, err := lower.Placed(ctx, env, reflection)
	if err != nil {
		return nil, err
	}
	upper, ok := upperHalf.Payload.(facetedrecord.Payload)
	if !ok || !upper.ContactAudited || len(lower.Verts) != len(upper.Verts) ||
		len(lower.Tris) != len(upper.Tris) || len(lower.Src) != len(upper.Src) {
		return nil, fmt.Errorf("%w: reflected cylinder slab has no matching held mesh", decaderr.ErrUnsupported)
	}
	if caps := lower.LoftCylinderJoin.CapGroups; caps[0] < 0 || caps[1] < 0 || caps[0] == caps[1] {
		return nil, fmt.Errorf("%w: lower circular Join lacks separate cap groups", decaderr.ErrUnsupported)
	}
	shell, err := AssembleMirrorJoin(ctx, lower, upper, bridgeBound, bridgeVolume)
	if err != nil {
		return nil, err
	}
	fullBlank, ok := blank.Payload.(prismrecord.Payload)
	if !ok {
		return nil, fmt.Errorf("%w: mirrored cylinder lost its circular blank", decaderr.ErrUnsupported)
	}
	fp := shell.Payload
	fp.LoftMirrorCylinderJoin = &facetedrecord.LoftMirrorCylinderJoinRecord{
		Blank: blank, Source: source, Pairs: append([]*topo.Body(nil), pairs...),
		LowerHalf: lowerHalf, CapGroups: shell.CapGroups, CapOutlines: shell.CapOutlines,
		BridgeBound: bridgeBound, BridgeVolume: bridgeVolume,
	}
	if err := mirrorCapOrigins(&fp, blank, fp.LoftMirrorCylinderJoin.Pairs, shell.CapGroups); err != nil {
		return nil, err
	}
	if err := TagCaps(&fp, blank, shell.CapGroups,
		[2]float64{fullBlank.Z0, fullBlank.Z1}, env.Ref); err != nil {
		return nil, err
	}
	TagBridgedTop(&fp, shell.CapGroups[1], []float64{bridgeBound})
	body, err := buildMirrorWithWarnings(ctx, env, fp, lowerHalf, upperHalf)
	if err != nil {
		return nil, err
	}
	levels := [2]float64{fullBlank.Z0, fullBlank.Z1}
	facetedrecord.LeaveCheck(body, func(ctx context.Context) error {
		return checkMirrorJoin(ctx, shell, levels)
	})
	return body, nil
}

// BuildMirrorBore builds the mirrored circular bore from the bored lower half
// lowerBody of record's Join: it reflects the lower half through the source
// Loft's end frame in env, assembles the bored shell, leaves its audit unrun,
// and gives them the cap origins
// and planar cap tags BuildMirrorJoin gives the Join's caps. env.Ref names
// the result's cap roles.
func BuildMirrorBore(ctx context.Context, env topo.Env, record *facetedrecord.LoftMirrorCylinderJoinRecord,
	lowerBody *topo.Body) (*topo.Body, error) {
	lower, ok := lowerBody.Payload.(facetedrecord.Payload)
	if !ok || lower.LoftCylinderBore == nil || !lower.ContactAudited ||
		lower.Xform != r3.Identity() || record.Source.Lower == nil {
		return nil, fmt.Errorf("%w: mirrored circular bore lost its lower annulus", decaderr.ErrUnsupported)
	}
	loft, ok := record.Source.Lower.Payload.(loftrecord.Payload)
	if !ok || !loft.AuthenticatedReconstruction {
		return nil, fmt.Errorf("%w: mirrored circular bore lost its Loft source", decaderr.ErrUnsupported)
	}
	reflection, err := r3.Reflection(loft.Frame1)
	if err != nil {
		return nil, fmt.Errorf("%w: mirrored circular bore has no source reflection: %s", decaderr.ErrUnsupported, err)
	}
	upperBody, err := lower.Placed(ctx, env, reflection)
	if err != nil {
		return nil, err
	}
	upper, ok := upperBody.Payload.(facetedrecord.Payload)
	if !ok || !upper.ContactAudited || len(lower.Verts) != len(upper.Verts) ||
		len(lower.Tris) != len(upper.Tris) || len(lower.Src) != len(upper.Src) {
		return nil, fmt.Errorf("%w: reflected circular bore lacks a matching held shell", decaderr.ErrUnsupported)
	}
	shell, err := AssembleMirrorBore(ctx, lower, upper,
		record.BridgeBound, record.BridgeVolume)
	if err != nil {
		return nil, err
	}
	fullBlank, ok := record.Blank.Payload.(prismrecord.Payload)
	if !ok || !MirrorBlank(fullBlank) {
		return nil, fmt.Errorf("%w: reflected circular bore lost its exact blank", decaderr.ErrUnsupported)
	}
	fp := shell.Payload
	fp.LoftMirrorCylinderBore = &facetedrecord.LoftMirrorCylinderBoreRecord{
		Join: record, LowerBore: lowerBody, CapGroups: shell.CapGroups,
		Outer: shell.Outer, Inner: shell.Inner, WallGroups: shell.WallGroups,
	}
	if err := mirrorCapOrigins(&fp, record.Blank, record.Pairs, shell.CapGroups); err != nil {
		return nil, err
	}
	if err := TagCaps(&fp, record.Blank, shell.CapGroups,
		[2]float64{fullBlank.Z0, fullBlank.Z1}, env.Ref); err != nil {
		return nil, err
	}
	TagBridgedTop(&fp, shell.CapGroups[1], []float64{record.BridgeBound})
	body, err := buildMirrorWithWarnings(ctx, env, fp, lowerBody, upperBody)
	if err != nil {
		return nil, err
	}
	levels := [2]float64{fullBlank.Z0, fullBlank.Z1}
	facetedrecord.LeaveCheck(body, func(ctx context.Context) error {
		return checkMirrorBore(ctx, shell, levels)
	})
	return body, nil
}

// checkMirrorJoin audits the sewn halves of a mirrored circular Join: no two
// facets may make contact and each cap group must tile its recorded outline.
func checkMirrorJoin(ctx context.Context, shell MirrorHalfShell, levels [2]float64) error {
	p := shell.Payload
	if err := auditHalfShell(ctx, p.Verts, p.Tris); err != nil {
		return err
	}
	for endCap, outline := range shell.CapOutlines {
		if !AuditCap(ctx, p.Verts, p.Tris, p.Src, outline, shell.CapGroups[endCap], levels[endCap], endCap == 0) {
			if err := ctx.Err(); err != nil {
				return err
			}
			return fmt.Errorf("%w: mirrored cylinder cap does not tile its recorded outline", decaderr.ErrUnsupported)
		}
	}
	return nil
}

// checkMirrorBore is checkMirrorJoin for a mirrored circular bore, whose caps
// are annuli.
func checkMirrorBore(ctx context.Context, shell MirrorHalfShell, levels [2]float64) error {
	p := shell.Payload
	if err := auditHalfShell(ctx, p.Verts, p.Tris); err != nil {
		return err
	}
	for endCap, group := range shell.CapGroups {
		if !AuditAnnulus(ctx, p.Verts, p.Tris, p.Src, shell.Outer[endCap], shell.Inner[endCap], group,
			levels[endCap], endCap == 0) {
			if err := ctx.Err(); err != nil {
				return err
			}
			return fmt.Errorf("%w: reflected circular bore cap does not tile its annulus", decaderr.ErrUnsupported)
		}
	}
	return nil
}

// buildMirrorWithWarnings builds the final shell and merges only warnings from
// halves freshly built by this operation. Source bodies from prior calls must
// not be passed here: their creation warnings do not describe this operation.
func buildMirrorWithWarnings(ctx context.Context, env topo.Env, payload facetedrecord.Payload,
	halves ...*topo.Body) (*topo.Body, error) {
	body, err := facetedrecord.Build(ctx, env, payload)
	if err != nil {
		return nil, err
	}
	var warnings opdiagnostic.CompositeSummaries
	for _, half := range halves {
		warnings.Add(half.OperationWarnings, 0)
	}
	body.OperationWarnings = warnings.Records()
	return body, nil
}

// mirrorCapOrigins gives each cap group of fp, without repeats and in first-
// seen order, every origin of the blank faces that carry the blank's own cap
// role, then every origin of each pair's source cap group.
func mirrorCapOrigins(fp *facetedrecord.Payload, blank *topo.Body, pairs []*topo.Body,
	groups [2]int) error {
	for endCap, group := range groups {
		role := provenance.RoleCapStart
		if endCap == 1 {
			role = provenance.RoleCapEnd
		}
		seen := make(map[provenance.Ref]struct{})
		var origins []provenance.Ref
		add := func(ref provenance.Ref) {
			if _, exists := seen[ref]; !exists {
				seen[ref] = struct{}{}
				origins = append(origins, ref)
			}
		}
		for _, face := range topobuild.Faces(blank) {
			for _, origin := range face.Origins {
				if origin.Producer == blank.Origin.Producer && origin.Role == role {
					for _, source := range face.Origins {
						add(source)
					}
				}
			}
		}
		for _, pair := range pairs {
			payload, ok := pair.Payload.(facetedrecord.Payload)
			if !ok {
				return fmt.Errorf("%w: mirrored tooth lacks a source cap", decaderr.ErrUnsupported)
			}
			record := payload.LoftMirrorJoin
			if record == nil && payload.LoftMirrorCopy != nil {
				record = payload.LoftMirrorCopy.Source
			}
			if record == nil || record.CapGroups[endCap] < 0 ||
				record.CapGroups[endCap] >= len(payload.Groups) {
				return fmt.Errorf("%w: mirrored tooth lost a source cap role", decaderr.ErrUnsupported)
			}
			for _, origin := range payload.Groups[record.CapGroups[endCap]].Origins {
				add(origin)
			}
		}
		if len(origins) == 0 {
			return fmt.Errorf("%w: mirrored cylinder cap has no source role", decaderr.ErrUnsupported)
		}
		fp.Groups[group].Origins = origins
	}
	return nil
}
