package runchamfer

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/cornerfamily"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
)

// wallHalvings is how many times the gates halve a range of amounts before an
// enclosure that cannot decide refuses.
const wallHalvings = 24

// Admit reads the edges of body as whole runs of one cap of a prism this
// package can chamfer exactly by d millimetres (agent-docs/modify-design.md
// Part R §8.3.5). It reports false for everything else, which leaves the
// caller's other routes in charge, and an error only where ctx ends.
func Admit(ctx context.Context, body *topo.Body, edges []*topo.Edge, d float64) (Payload, bool, error) {
	p, ok := read(ctx, body, edges, d)
	if ok {
		ok = p.admitted(ctx)
	}
	if err := ctx.Err(); err != nil {
		return Payload{}, false, err
	}
	return p, ok, nil
}

// read resolves the receiver and the walls the selected edges belong to.
func read(ctx context.Context, body *topo.Body, edges []*topo.Edge, d float64) (Payload, bool) {
	pp, ok := body.Payload.(prismrecord.Payload)
	if !ok || !body.Solid || len(edges) == 0 || !(d > 0) || math.IsInf(d, 0) {
		return Payload{}, false
	}
	// Exact levels and an exact section, with nothing a rebuild would drop.
	if pp.SurfaceResult || pp.InsetBlend || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		!exactLevel(pp.DenotedZ0(), pp.Z0) || !exactLevel(pp.DenotedZ1(), pp.Z1) ||
		pp.BlendSegs != nil || pp.BlendKind != "" || pp.ExactCarriers != nil || pp.Carriers != nil ||
		pp.BlendCarriers != nil || pp.Rounded != nil || !(pp.Z1-pp.Z0 > d) {
		return Payload{}, false
	}
	pp.Walks, pp.Upstream = nil, (prismrecord.Payload{}).Upstream
	p := Payload{Prism: pp, D: d}
	budget := proofbound.NewWorkBudget(ctx)
	walks, err := loopWalks(budget, p.records())
	if err != nil {
		return Payload{}, false
	}
	byRole := topobuild.FacesByRole(body)
	capStart, capEnd := byRole[provenance.RoleCapStart], byRole[provenance.RoleCapEnd]
	if capStart == nil || capEnd == nil {
		return Payload{}, false
	}
	p.capStart, p.capEnd = slices.Clone(capStart.Origins), slices.Clone(capEnd.Origins)
	type wall struct{ li, wi int }
	walls := map[*topo.Face]wall{}
	p.Moving = make([][]bool, len(walks))
	p.walls = make([][][]provenance.Ref, len(walks))
	for li := range walks {
		p.Moving[li] = make([]bool, len(walks[li]))
		for wi, w := range walks[li] {
			f := byRole[fmt.Sprintf("side(%d,%d)", li, w.Segs[0])]
			if f == nil {
				return Payload{}, false
			}
			walls[f] = wall{li, wi}
			p.walls[li] = append(p.walls[li], slices.Clone(f.Origins))
		}
	}
	starts := 0
	for _, e := range edges {
		start := slices.Contains(e.Faces, capStart)
		if !start && !slices.Contains(e.Faces, capEnd) {
			return Payload{}, false
		}
		if start {
			starts++
		}
		i := slices.IndexFunc(e.Faces, func(f *topo.Face) bool { _, ok := walls[f]; return ok })
		if i < 0 {
			return Payload{}, false
		}
		at := walls[e.Faces[i]]
		if p.Moving[at.li][at.wi] {
			return Payload{}, false
		}
		p.Moving[at.li][at.wi] = true
	}
	if starts != 0 && starts != len(edges) {
		return Payload{}, false
	}
	p.Start = starts != 0
	// A loop selected whole belongs to the loop routes.
	for _, loop := range p.Moving {
		if !slices.Contains(loop, false) {
			return Payload{}, false
		}
	}
	return p, true
}

// exactLevel reports that a level's denoted value is its float.
func exactLevel(denoted *big.Rat, z float64) bool {
	f := new(big.Rat).SetFloat64(z)
	return f != nil && denoted != nil && denoted.Cmp(f) == 0
}

// admitted runs the geometric gates.
func (p *Payload) admitted(ctx context.Context) bool {
	budget := proofbound.NewWorkBudget(ctx)
	family, err := p.family(budget)
	if err != nil || !convexEnds(family) {
		return false
	}
	d := new(big.Rat).SetFloat64(p.D)
	if family.RequireWalls(budget, new(big.Rat), d, wallHalvings) != nil {
		return false
	}
	far, _, err := family.Section(cornerfamily.F(p.D))
	if err != nil || offset2d.AuditOffsetSectionBudget(budget, p.Prism.Profile, far) != nil {
		return false
	}
	if !clearStrips(budget, family, d) {
		return false
	}
	// A section whose readings cannot be enclosed would refuse at the build.
	p.read, err = integrate(budget, family, cornerfamily.F(p.D))
	return err == nil
}

// convexEnds reports that every corner where one wall moves and the other stays
// turns away from the material and is no tangent join. The outer loop runs
// counter-clockwise and a hole clockwise, so the material is on the left.
func convexEnds(family *cornerfamily.Family) bool {
	for li := range family.Loops {
		cl := &family.Loops[li]
		n := len(cl.Walks)
		if n == 1 {
			continue
		}
		for i := range n {
			prev, cur := cl.Walks[(i+n-1)%n], cl.Walks[i]
			if prev.Moving == cur.Moving {
				continue
			}
			turn := float64(prev.TanOutU*cur.TanInV) - float64(prev.TanOutV*cur.TanInU)
			if cornerfamily.G1(prev.SideWalk, cur.SideWalk) || !(turn > offset2d.ShellTol) {
				return false
			}
		}
	}
	return true
}
