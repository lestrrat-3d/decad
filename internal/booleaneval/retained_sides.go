package booleaneval

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// carrySeparatedUnionSides adds the regions where a separated Union retains
// the input's supporting side outside its partner's enclosing box.
func carrySeparatedUnionSides(records []facetedrecord.CapSideRecord, facesA, facesB []*topo.Face,
	ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh, st *meshbool.StitchedMesh,
) ([]facetedrecord.CapSideRecord, error) {
	sa, boxA, okA := meshbool.ContactSupport(bmA)
	sb, boxB, okB := meshbool.ContactSupport(bmB)
	if okB {
		var err error
		records, err = carryLocalSides(records, sa, facesA, 0, ma, bmA, st, *boxB)
		if err != nil {
			return nil, err
		}
	}
	if okA {
		return carryLocalSides(records, sb, facesB, len(facesA), mb, bmB, st, *boxA)
	}
	return records, nil
}

func carryLocalSides(records []facetedrecord.CapSideRecord, sides []meshbool.CapSide, faces []*topo.Face, base int,
	m *topo.Mesh, bm *meshbool.BoolMesh, st *meshbool.StitchedMesh, partner flushface.ContactRegion,
) ([]facetedrecord.CapSideRecord, error) {
	groupOf := make(map[*topo.Face]int, len(faces))
	for i, face := range faces {
		groupOf[face] = i + base
	}
	for _, s := range sides {
		group, ok := groupOf[s.Face]
		if !ok || s.Region != nil || !slices.Contains(st.Src, group) ||
			slices.ContainsFunc(records, func(r facetedrecord.CapSideRecord) bool { return r.Group == group }) {
			continue
		}
		excluded, peers, ok := carryPeerGroups(s, groupOf, bm, st, partner)
		if !ok {
			continue
		}
		outline, err := meshbool.ContactOutline(bm, s)
		if err != nil {
			return nil, err
		}
		kept := (s.KeptOutline || m.VertexBound == nil) && keptFacets(m, bm, s.Face, st, group)
		records = append(records, facetedrecord.CapSideRecord{
			Group: group, O: s.O, N: s.N, KeptOutline: kept, SweptWall: s.SweptWall,
			Excluded: excluded, PeerGroups: peers, Outline: outline,
		})
	}
	return records, nil
}

func carryPeerGroups(s meshbool.CapSide, groups map[*topo.Face]int, bm *meshbool.BoolMesh,
	st *meshbool.StitchedMesh, partner flushface.ContactRegion,
) ([]flushface.ContactRegion, []int, bool) {
	const maxExclusions = 64
	excluded := append(slices.Clone(s.Excluded), partner)
	peers := make([]int, 0, len(s.Peers))
	for _, p := range s.Peers {
		if g, ok := groups[p]; ok && slices.Contains(st.Src, g) {
			peers = append(peers, g)
			continue
		}
		bounds, ok := meshbool.ContactFaceBounds(bm, p)
		if !ok {
			return nil, nil, false
		}
		excluded = append(excluded, bounds)
	}
	return excluded, peers, len(excluded) <= maxExclusions
}

// locallyCarriedSides keeps disconnected pieces of one source group as peers.
// A later contact must be confined to the selected piece's held and true patch.
func locallyCarriedSides(p facetedrecord.Payload, faces []*topo.Face, r facetedrecord.CapSideRecord) []meshbool.CapSide {
	all, primary := map[int]struct{}{}, map[int]struct{}{}
	for t, g := range p.Src {
		id := p.FaceOf[t]
		if id < 0 || id >= len(faces) {
			continue
		}
		if g == r.Group {
			primary[id] = struct{}{}
			all[id] = struct{}{}
		} else if slices.Contains(r.PeerGroups, g) {
			all[id] = struct{}{}
		}
	}
	var out []meshbool.CapSide
	for i, face := range faces {
		if _, ok := primary[i]; !ok {
			continue
		}
		s := meshbool.CapSide{Face: face, O: r.O, N: r.N, Excluded: r.Excluded,
			KeptOutline: r.KeptOutline, SweptWall: r.SweptWall, Outline: r.Outline}
		for k, peer := range faces {
			if _, ok := all[k]; ok && k != i {
				s.Peers = append(s.Peers, peer)
			}
		}
		out = append(out, s)
	}
	return out
}
