package facetedrecord

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegroup"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// SourceGridGroups attributes each connected coplanar patch to the source
// faces supporting its tiles. It also rejects disconnected vertex links.
func SourceGridGroups(ctx context.Context, tris [][3]int, audit *facetproof.MeshAudit,
	src []int, groups []Group, faces [][]*topo.Face) ([]int, []Group, error) {
	budget := proofbound.NewWorkBudget(ctx)
	edges := make(map[[2]int]surfacegroup.LinkEdge[int, int])
	for i, tri := range tris {
		for edge, a := range tri {
			b := tri[(edge+1)%3]
			key := [2]int{min(a, b), max(a, b)}
			link := edges[key]
			link.Start, link.End, link.EndpointsValid = key[0], key[1], true
			link.Faces = append(link.Faces, i)
			edges[key] = link
		}
	}
	violation, err := surfacegroup.AuditVertexLinks(budget, edges)
	if err != nil {
		return nil, nil, err
	}
	if violation != surfacegroup.LinkValid {
		return nil, nil, fmt.Errorf("%w: the source grid has a nonmanifold vertex", decaderr.ErrUnsupported)
	}
	patches, err := facetproof.SourcePatches(budget, len(tris), src, audit.Adj)
	if err != nil {
		return nil, nil, err
	}
	var out []Group
	for i, patch := range patches {
		if patch == len(out) {
			group := groups[src[i]]
			group.Origins, group.Upstream, group.HasCentroid = nil, nil, false
			out = append(out, group)
		}
		for _, face := range faces[i] {
			group := &out[patch]
			group.Origins = addSourceGridRefs(group.Origins, face.Origins)
			group.Upstream = addSourceGridRefs(group.Upstream, face.Upstream)
		}
	}
	return patches, out, nil
}

func addSourceGridRefs(dst, refs []provenance.Ref) []provenance.Ref {
	for _, ref := range refs {
		if !slices.Contains(dst, ref) {
			dst = append(dst, ref)
		}
	}
	return dst
}
