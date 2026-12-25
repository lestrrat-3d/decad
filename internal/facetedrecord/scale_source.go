package facetedrecord

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// ScaleSourceGroups makes one facet group of each face of body, in face order, and
// the index that finds it. Each lump, shell, face and role read charges budget
// one step.
func ScaleSourceGroups(budget *proofbound.WorkBudget, body *topo.Body) ([]Group, map[*topo.Face]int, error) {
	var groups []Group
	faceID := map[*topo.Face]int{}
	roles := func(refs []provenance.Ref) ([]provenance.Ref, error) {
		var out []provenance.Ref
		for _, ref := range refs {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			out = append(out, ref)
		}
		return out, nil
	}
	for _, lump := range body.ReadLumps() {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		for _, shell := range lump.Shells {
			if err := budget.Step(); err != nil {
				return nil, nil, err
			}
			for _, face := range shell.Faces {
				if err := budget.Step(); err != nil {
					return nil, nil, err
				}
				origins, err := roles(face.Origins)
				if err != nil {
					return nil, nil, err
				}
				upstream, err := roles(face.Upstream)
				if err != nil {
					return nil, nil, err
				}
				// The source mesh supplies every curved-face displacement. The
				// image keeps origins and publishes Faceted without a normal tag.
				group := Group{Origins: origins, Upstream: upstream}
				if plane, ok := face.Surface.(surfacegeom.Plane); ok {
					group.Surface, group.Planar = plane, true
				}
				faceID[face] = len(groups)
				groups = append(groups, group)
			}
		}
	}
	return groups, faceID, nil
}
