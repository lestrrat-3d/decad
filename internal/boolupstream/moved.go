package boolupstream

import (
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/topo"
)

// Named reports whether a face of b inherited a name.
func Named(b *topo.Body) bool {
	return slices.ContainsFunc(facesOf(b), func(f *topo.Face) bool { return len(f.Upstream) != 0 })
}

// AttachMoved gives each face of result, source under a rigid motion, the names of
// source's face beside the ones that face inherited. Both are builds of one
// record, so a face is found by its own role names. A source that inherited no name
// ([Named]) hands none on, and a result that holds its faces' names without a table is
// left as it is.
func AttachMoved(result, source *topo.Body) {
	if !carries(result.Payload) || !Named(source) {
		return
	}
	var table topo.UpstreamRoles
	seen := map[string]struct{}{}
	for _, f := range facesOf(source) {
		if len(f.Origins) == 0 {
			continue
		}
		roles := make([]string, len(f.Origins))
		for i, o := range f.Origins {
			roles[i] = o.Role
		}
		key := strings.Join(roles, "\x00")
		if _, ok := seen[key]; ok {
			continue
		}
		seen[key] = struct{}{}
		origins, _ := originsOf(f)
		table = append(table, topo.UpstreamEntry{Roles: roles, Origins: origins})
	}
	attach(result, table)
}
