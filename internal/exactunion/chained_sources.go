package exactunion

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/exactcut"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch/geom"
)

// CaptureChained replays two direct prism sources, builds their exact union,
// and compares both captured Cut shells with a fresh derivation. The caller
// authenticates the real producer history and live operands before and after
// this call. This snapshot does not certify the union's occupied set or the
// Cut result.
func CaptureChained(ctx context.Context, op *geom.ExactOperation, stock, first, second *topo.Body) (*exactcut.Snapshot, error) {
	if ctx == nil || op == nil || stock == nil || first == nil || second == nil {
		return nil, fmt.Errorf("%w: invalid chained source", decaderr.ErrUnsupported)
	}
	firstPayload, ok := first.Payload.(prismrecord.Payload)
	if !ok {
		return nil, fmt.Errorf("%w: first source is not a prism", decaderr.ErrUnsupported)
	}
	secondPayload, ok := second.Payload.(prismrecord.Payload)
	if !ok {
		return nil, fmt.Errorf("%w: second source is not a prism", decaderr.ErrUnsupported)
	}
	frame := firstPayload.Frame
	derive := func() (exactcut.Shell, []Prism, error) {
		a, err := extractExactStock(ctx, stock)
		if err != nil {
			return exactcut.Shell{}, nil, err
		}
		prisms := make([]Prism, 2)
		for i, body := range []*topo.Body{first, second} {
			prisms[i], err = ExtractPrism(ctx, op, body, frame, uint64(i))
			if err != nil {
				return exactcut.Shell{}, nil, err
			}
		}
		return a, prisms, nil
	}
	a, prisms, err := derive()
	if err != nil {
		return nil, err
	}
	// The stock producer audits closure, facet contacts, and oriented nesting.
	// Facets meeting at a common vertex can still form more than one link.
	if err := tessellation.RequireVertexLinks(ctx, len(a.Vertices), a.Triangles); err != nil {
		return nil, fmt.Errorf("exact stock vertex links: %w", err)
	}
	scene := geom.RationalScene{Sources: []geom.RationalSource{prisms[0].Source, prisms[1].Source}}
	sealed, err := op.NewRationalSnapshot(scene)
	if err != nil {
		return nil, err
	}
	defer sealed.Close()
	union, err := Build(ctx, op, prisms, frame)
	if err != nil {
		return nil, err
	}
	if err := exactcut.AuditCandidateShell(ctx, &exactcut.Candidate{
		Vertices: union.Vertices, Triangles: union.Triangles,
	}); err != nil {
		return nil, fmt.Errorf("exact union shell: %w", err)
	}
	var sources [2]exactcut.Shell
	for i, prism := range prisms {
		part, err := Build(ctx, op, []Prism{prism}, frame)
		if err != nil {
			return nil, err
		}
		sources[i] = exactcut.Shell{Vertices: part.Vertices, Triangles: part.Triangles}
		if err := exactcut.AuditCandidateShell(ctx, &exactcut.Candidate{
			Vertices: part.Vertices, Triangles: part.Triangles,
		}); err != nil {
			return nil, fmt.Errorf("exact prism shell: %w", err)
		}
	}
	if err := exactcut.AuditUnionCandidateSectors(ctx, sources, &exactcut.Candidate{
		Vertices: union.Vertices, Triangles: union.Triangles,
	}); err != nil {
		return nil, fmt.Errorf("exact union material sides: %w", err)
	}
	b := exactcut.Shell{SourceID: 2, Vertices: union.Vertices, Triangles: union.Triangles}
	snapshot, err := exactcut.Capture(ctx, a, b)
	if err != nil {
		return nil, err
	}
	valid := false
	defer func() {
		if !valid {
			snapshot.Close()
		}
	}()
	freshA, freshPrisms, err := derive()
	if err != nil {
		return nil, err
	}
	freshFirst, firstOK := first.Payload.(prismrecord.Payload)
	if !firstOK || freshFirst.Frame != firstPayload.Frame || freshFirst.Xform != firstPayload.Xform ||
		freshFirst.Z0 != firstPayload.Z0 || freshFirst.Z1 != firstPayload.Z1 {
		return nil, fmt.Errorf("%w: first prism placement changed", decaderr.ErrUnsupported)
	}
	freshSecond, secondOK := second.Payload.(prismrecord.Payload)
	if !secondOK || freshSecond.Frame != secondPayload.Frame || freshSecond.Xform != secondPayload.Xform ||
		freshSecond.Z0 != secondPayload.Z0 || freshSecond.Z1 != secondPayload.Z1 {
		return nil, fmt.Errorf("%w: second prism placement changed", decaderr.ErrUnsupported)
	}
	for i := range prisms {
		if prisms[i].Low.Cmp(freshPrisms[i].Low) != 0 || prisms[i].High.Cmp(freshPrisms[i].High) != 0 {
			return nil, fmt.Errorf("%w: prism exact levels changed", decaderr.ErrUnsupported)
		}
	}
	freshScene := geom.RationalScene{Sources: []geom.RationalSource{freshPrisms[0].Source, freshPrisms[1].Source}}
	if err := sealed.Authenticate(freshScene); err != nil {
		return nil, err
	}
	freshUnion, err := Build(ctx, op, freshPrisms, frame)
	if err != nil {
		return nil, err
	}
	freshB := exactcut.Shell{SourceID: 2, Vertices: freshUnion.Vertices, Triangles: freshUnion.Triangles}
	if err = snapshot.Authenticate(ctx, freshA, freshB); err != nil {
		return nil, err
	}
	if err = ctx.Err(); err != nil {
		return nil, err
	}
	valid = true
	return snapshot, nil
}

// extractExactStock accepts the held payload of a direct, zero-bound audited
// faceted producer. The caller must bind that producer to public history.
func extractExactStock(ctx context.Context, body *topo.Body) (exactcut.Shell, error) {
	p, ok := body.Payload.(facetedrecord.Payload)
	if !ok || !body.Solid || body.Kind != topo.BodySolid || !p.ContactAudited || p.Xform != r3.Identity() ||
		p.MeshBound != 0 || p.VolSymDiff != 0 || p.AreaSlack != 0 || len(p.VertexBound) != len(p.Verts) ||
		len(p.Tris) == 0 || len(p.Tris) > 100000 || len(p.Verts) > 300000 {
		return exactcut.Shell{}, fmt.Errorf("%w: unsupported exact stock", decaderr.ErrUnsupported)
	}
	result := exactcut.Shell{SourceID: 1, Vertices: make([]proof.Xpt, len(p.Verts)), Triangles: make([][3]int, len(p.Tris))}
	for i, v := range p.Verts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return exactcut.Shell{}, err
			}
		}
		if p.VertexBound[i] != 0 || !finiteVec(v) {
			return exactcut.Shell{}, fmt.Errorf("%w: uncertain exact stock vertex", decaderr.ErrUnsupported)
		}
		result.Vertices[i] = proof.XptOf(v)
	}
	for i, tri := range p.Tris {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return exactcut.Shell{}, err
			}
		}
		result.Triangles[i] = tri
	}
	return result, ctx.Err()
}
