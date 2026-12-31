package boolupstream

import (
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// AttachFused adds to result the names of both operands' walls, where result is
// the one prism that joins two prisms of one recorded section
// (prismboolean.TryFusedBoreUnion). The record proves that each wall of result
// holds the operand walls of its own role, so it inherits the names of both. It
// runs after Attach.
func AttachFused(result, a, b *topo.Body) {
	p, ok := result.Payload.(prismrecord.Payload)
	if !ok {
		return
	}
	table := slices.Clone(p.Upstream)
	for _, f := range facesOf(result) {
		if len(f.Origins) != 1 || !strings.HasPrefix(f.Origins[0].Role, "side(") {
			continue
		}
		role := f.Origins[0].Role
		var names []provenance.Ref
		for _, operand := range []*topo.Body{a, b} {
			for _, g := range facesOf(operand) {
				if !slices.ContainsFunc(g.Origins, func(o provenance.Ref) bool { return o.Role == role }) {
					continue
				}
				own, _ := originsOf(g)
				for _, ref := range own {
					if !slices.Contains(names, ref) {
						names = append(names, ref)
					}
				}
			}
		}
		table = slices.DeleteFunc(table, func(e topo.UpstreamEntry) bool {
			return len(e.Roles) == 1 && e.Roles[0] == role
		})
		table = append(table, topo.UpstreamEntry{Roles: []string{role}, Origins: names})
	}
	attach(result, table)
}
