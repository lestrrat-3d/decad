package boolupstream

import (
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// AttachKept records on result, whose record is that of kept built again, every origin of the face of kept that each of
// its faces is, own and upstream. twin has the same record as kept and gives its origins too, unless it is nil. The builds
// of one record list its faces in one order. more are further names for faces of kept. It reports false, and attaches nothing, where the faces do not pair up.
func AttachKept(result, kept, twin *topo.Body, more map[*topo.Face][]provenance.Ref) bool {
	if !carries(result.Payload) {
		return false
	}
	faces := facesOf(result)
	var table topo.UpstreamRoles
	at := make(map[string]int, len(faces))
	for _, source := range []*topo.Body{kept, twin} {
		if source == nil {
			continue
		}
		from := facesOf(source)
		if len(from) != len(faces) {
			return false
		}
		for i, f := range faces {
			roles := rolesOf(f.Origins)
			if len(roles) == 0 || !slices.Equal(roles, rolesOf(from[i].Origins)) {
				return false
			}
			key := strings.Join(roles, "\x00")
			row, seen := at[key]
			if seen && source == kept {
				return false // one role list would name two faces
			}
			if !seen {
				row = len(table)
				at[key] = row
				table = append(table, topo.UpstreamEntry{Roles: roles})
			}
			for _, ref := range slices.Concat(from[i].AllOrigins(), more[from[i]]) {
				if !slices.Contains(table[row].Origins, ref) {
					table[row].Origins = append(table[row].Origins, ref)
				}
			}
		}
	}
	attach(result, table)
	return true
}

func rolesOf(refs []provenance.Ref) []string {
	out := make([]string, len(refs))
	for i, ref := range refs {
		out[i] = ref.Role
	}
	return out
}
