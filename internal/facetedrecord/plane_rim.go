package facetedrecord

// DropPlaneRims clears the PlaneRim of every group of groups in place, for a builder that rewrites geometry of a
// payload it took the groups from: its output facets are not copies of the source patch's, so no claim of the source
// patch covers them (agent-docs/faceted-source-retention-design.md §3.6). groups must not be shared with another
// payload.
func DropPlaneRims(groups []Group) {
	for i := range groups {
		groups[i].PlaneRim = nil
	}
}
