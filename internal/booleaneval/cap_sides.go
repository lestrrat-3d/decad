package booleaneval

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// capSides returns the cap sides of owner (agent-docs/coplanar-contact-design.md §19.2): for each planar face, the
// closed half-space of its plane the true solid lies in, when the payload proves the solid meets that plane only in
// the face. It reads four payloads and returns nil for every other:
//
//   - a straight prism, whose walls run along its frame's normal between its two caps;
//   - a plain loft, whose walls are ruled between its two sections, with neither a fillet, a bore, a join gap nor a
//     construction displacement on its record, which meshbool.SlabCapSides then requires to lie on parallel planes;
//   - a revolve whose recorded meridian is the one it denotes, or one a trim displaced only at its cut ends, which
//     meshbool.RevolveCapSides then requires to be straight unless ArcCapSides admits its arcs;
//   - a mesh Union result that carried an operand's cap side (§20.1, facetedrecord.Payload.CapSideRecords).
//
// A sheet result has no solid to bound.
func capSides(owner *topo.Body) []meshbool.CapSide {
	switch p := owner.Payload.(type) {
	case prismrecord.Payload, loftrecord.Payload:
		if !isSlab(p) {
			return nil
		}
		return meshbool.SlabCapSides(recordCaps(owner))
	case revolveplan.Payload:
		if p.SurfaceResult || p.SectionWhole && p.SectionDelta != 0 {
			return nil
		}
		charge, err := p.TrimEndCharge()
		if err != nil {
			return nil
		}
		return meshbool.RevolveCapSides(topobuild.Faces(owner), charge, p.ArcCapSides)
	case facetedrecord.Payload:
		return facetedCapSides(owner, p, nil)
	}
	return nil
}

// isSlab reports whether p is a solid whose walls run between its two caps: a straight prism, or a loft with neither a
// fillet, a bore, a join gap nor a construction displacement.
func isSlab(p topo.Payload) bool {
	switch p := p.(type) {
	case prismrecord.Payload:
		return !p.SurfaceResult
	case loftrecord.Payload:
		return !p.SurfaceResult && len(p.BlendSegs) == 0 && !p.ThroughBoreCut && !p.AnalyticBore && p.ConstructionDelta == 0 &&
			p.JoinDelta == 0 && p.JoinPlaneGap == 0
	}
	return false
}

func retainedCapSides(owner *topo.Body, observe func()) []meshbool.CapSide {
	if p, ok := owner.Payload.(facetedrecord.Payload); ok {
		return facetedCapSides(owner, p, observe)
	}
	return nil
}

// facetedCapSides reads global sides (§20.1), or the retained local sides (§28) when observe is set.
// Each global side names a source group whose facets must all belong to one face of owner.
func facetedCapSides(owner *topo.Body, p facetedrecord.Payload, observe func()) []meshbool.CapSide {
	records := globalCapRecords(p)
	if observe != nil {
		records = localCapRecords(p)
	}
	if len(records) == 0 {
		return nil
	}
	faces := topobuild.Faces(owner)
	var out []meshbool.CapSide
	for _, r := range records {
		if r.Local != 0 {
			observe()
			out = append(out, locallyCarriedSides(p, faces, r)...)
			continue
		}
		if side, ok, _ := carriedSide(p, faces, r, nil); ok {
			out = append(out, side)
		}
	}
	return out
}

// capRecords returns p's cap side records and how many of them, the first ones, speak of the whole body.
func capRecords(p facetedrecord.Payload) ([]facetedrecord.CapSideRecord, int) {
	records := p.CapSideRecords()
	if len(records) == 0 || len(p.FaceOf) != len(p.Tris) || len(p.Src) != len(p.Tris) {
		return nil, 0
	}
	return records, len(records) - len(p.CapSideLocals)
}

func globalCapRecords(p facetedrecord.Payload) []facetedrecord.CapSideRecord {
	records, global := capRecords(p)
	return records[:global]
}

func localCapRecords(p facetedrecord.Payload) []facetedrecord.CapSideRecord {
	records, global := capRecords(p)
	return records[global:]
}

// carriedSide reads the global record r, whose group's facets must all belong to one face. It goes over every facet, and
// asks step before each where step is given.
func carriedSide(p facetedrecord.Payload, faces []*topo.Face, r facetedrecord.CapSideRecord, step func() error) (meshbool.CapSide, bool, error) {
	face := -1
	for t, g := range p.Src {
		if step != nil {
			if err := step(); err != nil {
				return meshbool.CapSide{}, false, err
			}
		}
		if g != r.Group {
			continue
		}
		if face >= 0 && p.FaceOf[t] != face {
			return meshbool.CapSide{}, false, nil
		}
		face = p.FaceOf[t]
	}
	if face < 0 || face >= len(faces) {
		return meshbool.CapSide{}, false, nil
	}
	return meshbool.CapSide{Face: faces[face], O: r.O, N: r.N, KeptOutline: r.KeptOutline}, true, nil
}

// unionCapSides returns the cap sides a mesh Union of a and b carries to its result (§20.1), as records against the
// result's source groups: facesA and facesB are topobuild.Faces of each operand, in the order the result's groups
// copy them, ma and mb the operands' tessellations, bmA and bmB their prepared meshes and st the stitched result. A
// side of one operand carries when a side of the other operand faces the same way from a plane strictly inside the
// first side's half-space, so the other operand's true solid lies in that half-space and misses its plane. The result
// then lies in the half-space and meets the plane only where the first operand does, in the side's face. sa and sb
// are the sides capSides read from a and b.
func unionCapSides(sa, sb []meshbool.CapSide, facesA, facesB []*topo.Face, ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh,
	st *meshbool.StitchedMesh) []facetedrecord.CapSideRecord {
	if len(sa) == 0 || len(sb) == 0 {
		return nil
	}
	var out []facetedrecord.CapSideRecord
	carry := func(own, other []meshbool.CapSide, faces []*topo.Face, base int, m *topo.Mesh, bm *meshbool.BoolMesh) {
		for _, s := range own {
			group := -1
			for i, f := range faces {
				if f == s.Face {
					group = base + i
					break
				}
			}
			if group < 0 || !anyStrictlyInside(other, s) {
				continue
			}
			kept := (s.KeptOutline || m.VertexBound == nil) && keptFacets(m, bm, s.Face, st, group)
			out = append(out, facetedrecord.CapSideRecord{Group: group, O: s.O, N: s.N, KeptOutline: kept})
		}
	}
	carry(sa, sb, facesA, 0, ma, bmA)
	carry(sb, sa, facesB, len(facesA), mb, bmB)
	return out
}

// targetCapSidesWork caps the steps of targetCapSides, which reads one face and one operand box per side.
const targetCapSidesWork = 1 << 20

// targetCapSides returns the target's cap sides that hold for a Cut's result (§20.1): tool is a straight prism that
// sweeps along the side's normal through the side's plane and lies strictly inside the side's face, and the result's
// face holds the outline the tool left. faces are the target's, so a source group at or past len(faces) is the tool's.
// The read follows a Cut that already succeeded, so it runs under its own step cap: running out carries no side, and
// only the cancellation of ctx is an error.
func targetCapSides(ctx context.Context, sides []meshbool.CapSide, faces []*topo.Face, tool *topo.Body,
	bm, bmTool *meshbool.BoolMesh, st *meshbool.StitchedMesh) ([]facetedrecord.CapSideRecord, error) {
	budget := proofbound.NewWallWorkBudget(targetCapSidesWork)
	spend := budget.StepFn
	budget.StepFn = func() error {
		if err := ctx.Err(); err != nil {
			return err
		}
		return spend()
	}
	var out []facetedrecord.CapSideRecord
	for _, s := range sides {
		// One step per side sees exhaustion and cancellation before the next one is read.
		if err := budget.Step(); err != nil {
			break
		}
		group := slices.Index(faces, s.Face)
		if group < 0 || s.Region != nil || len(s.Excluded) != 0 || !sweptThrough(tool, s) {
			continue
		}
		within, err := meshbool.ToolWithinFace(budget, bm, bmTool, s.Face)
		if err == nil && within {
			// A face the Cut left unchanged does not show the tool's footprint, which its outline must state (§19.4).
			// That outline is new, so the record claims no kept outline.
			within, err = boundsTool(budget, st, group, len(faces))
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, ctxErr
		}
		if err != nil {
			break
		}
		if within {
			out = append(out, facetedrecord.CapSideRecord{Group: group, O: s.O, N: s.N})
		}
	}
	return out, ctx.Err()
}

// boundsTool reports whether some edge of the result's group borders a group of the tool, one at or past firstTool.
func boundsTool(budget *proofbound.WorkBudget, st *meshbool.StitchedMesh, group, firstTool int) (bool, error) {
	edges := map[[2]int]bool{}
	for t, tri := range st.Tris {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if st.Src[t] != group {
			continue
		}
		for k := range 3 {
			edges[[2]int{tri[k], tri[(k+1)%3]}] = true
		}
	}
	for t, tri := range st.Tris {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if st.Src[t] < firstTool {
			continue
		}
		for k := range 3 {
			if edges[[2]int{tri[(k+1)%3], tri[k]}] {
				return true, nil
			}
		}
	}
	return false, nil
}

// sweptThrough reports whether tool is a straight prism with an undisplaced section whose sweep and cap normals are
// exactly parallel to side s's normal, with one cap strictly on each side of s's plane.
func sweptThrough(tool *topo.Body, s meshbool.CapSide) bool {
	p, ok := tool.Payload.(prismrecord.Payload)
	if !ok || p.SurfaceResult || p.SectionDelta != 0 || p.Rounded != nil {
		return false
	}
	caps := meshbool.SlabCapSides(recordCaps(tool))
	if len(caps) != 2 {
		return false
	}
	basis, n := p.Xform.Basis(), p.Frame.N()
	sweep := [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)}
	for i, column := range []r3.Vec{basis.EX, basis.EY, basis.EZ} {
		c, ok := massmoment.ExactVec(column)
		if !ok {
			return false
		}
		w := new(big.Rat).SetFloat64([3]float64{n.X, n.Y, n.Z}[i])
		if w == nil {
			return false
		}
		for k := range sweep {
			sweep[k].Add(sweep[k], new(big.Rat).Mul(c[k], w))
		}
	}
	// A vector parallel to s.N is one whose two cross products with it vanish.
	if !ratParallel(sweep, s.N) || !ratParallel(caps[0].N, s.N) {
		return false
	}
	side0 := ratDot3(s.N, ratSub3(caps[0].O, s.O)).Sign()
	return side0*ratDot3(s.N, ratSub3(caps[1].O, s.O)).Sign() < 0
}

func ratParallel(a, b [3]*big.Rat) bool {
	neg := [3]*big.Rat{new(big.Rat).Neg(b[0]), new(big.Rat).Neg(b[1]), new(big.Rat).Neg(b[2])}
	return ratParallelSameWay(a, b) || ratParallelSameWay(a, neg)
}

// intersectCapSides binds a source-supported plane on which the two
// prisms' intersection has just one clipped patch.
func intersectCapSides(trial *meshbool.CircleWallTrial, a, b []*topo.Face, st *meshbool.StitchedMesh,
) []facetedrecord.CapSideRecord {
	var result []facetedrecord.CapSideRecord
	for _, pair := range trial.Accepted {
		sides := [2]meshbool.CapSide{pair.Cap, pair.Wall}
		if pair.CapOperand != 0 {
			sides[0], sides[1] = sides[1], sides[0]
		}
		for operand, faces := range [2][]*topo.Face{a, b} {
			base := operand * len(a)
			for i, f := range faces {
				if f == sides[operand].Face && slices.Contains(st.Src, base+i) {
					side := sides[operand]
					result = append(result, facetedrecord.CapSideRecord{
						Group: base + i, O: side.O, N: side.N, KeptOutline: true,
					})
				}
			}
		}
	}
	return result
}

// keptFacets reports whether the stitched result's group holds exactly the facets of operand face f, compared by
// their exact corners, and every corner's bound in the result is no smaller than its bound in the operand: the
// result face is the operand face's held mesh, and its vertices stand for the same true points (§20.1).
func keptFacets(m *topo.Mesh, bm *meshbool.BoolMesh, f *topo.Face, st *meshbool.StitchedMesh, group int) bool {
	if st == nil || len(st.VertexBound) != len(st.Verts) || len(bm.VertexBound) != len(bm.Verts) {
		return false
	}
	type corners [3]r3.Vec
	key := func(c corners) corners {
		less := func(p, q r3.Vec) bool {
			if p.X != q.X {
				return p.X < q.X
			}
			if p.Y != q.Y {
				return p.Y < q.Y
			}
			return p.Z < q.Z
		}
		for i := range 2 {
			for j := range 2 - i {
				if less(c[j+1], c[j]) {
					c[j], c[j+1] = c[j+1], c[j]
				}
			}
		}
		return c
	}
	own := map[corners]int{}
	bound := map[r3.Vec]float64{}
	for t, tri := range bm.Tris {
		if t >= len(m.Source) || m.Source[t] != f {
			continue
		}
		var c corners
		for k, v := range tri {
			c[k] = bm.Verts[v]
			bound[c[k]] = max(bound[c[k]], bm.VertexBound[v])
		}
		own[key(c)]++
	}
	if len(own) == 0 {
		return false
	}
	n := 0
	for t, tri := range st.Tris {
		if t >= len(st.Src) || st.Src[t] != group {
			continue
		}
		var c corners
		for k, v := range tri {
			c[k] = st.Verts[v]
			b, ok := bound[c[k]]
			if !ok || st.VertexBound[v] < b {
				return false
			}
		}
		k := key(c)
		if own[k] == 0 {
			return false
		}
		own[k]--
		n++
	}
	for _, left := range own {
		if left != 0 {
			return false
		}
	}
	return n > 0
}

// anyStrictlyInside reports whether some side t of others bounds its operand within the open half-space of s: t's
// normal is a positive multiple of s's, and t's plane lies strictly on the inner side of s's plane.
func anyStrictlyInside(others []meshbool.CapSide, s meshbool.CapSide) bool {
	for _, t := range others {
		if !ratParallelSameWay(t.N, s.N) {
			continue
		}
		if ratDot3(s.N, ratSub3(t.O, s.O)).Sign() < 0 {
			return true
		}
	}
	return false
}

// bindCapSides attaches records to payload, bound to its held mesh (facetedrecord.Payload.CapSideRecords).
func bindCapSides(payload *facetedrecord.Payload, records []facetedrecord.CapSideRecord) {
	if len(records) == 0 {
		return
	}
	payload.CapSides = records
	payload.CapSideMesh = occupancy.Bind(payload.Verts, payload.Tris)
}

func ratDot3(a, b [3]*big.Rat) *big.Rat {
	s := new(big.Rat)
	for k := range 3 {
		s.Add(s, new(big.Rat).Mul(a[k], b[k]))
	}
	return s
}

func ratSub3(a, b [3]*big.Rat) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).Sub(a[0], b[0]), new(big.Rat).Sub(a[1], b[1]), new(big.Rat).Sub(a[2], b[2])}
}

// ratParallelSameWay reports whether a is a positive multiple of b, both nonzero.
func ratParallelSameWay(a, b [3]*big.Rat) bool {
	zero := true
	for k := range 3 {
		i, j := (k+1)%3, (k+2)%3
		c := new(big.Rat).Sub(new(big.Rat).Mul(a[i], b[j]), new(big.Rat).Mul(a[j], b[i]))
		if c.Sign() != 0 {
			return false
		}
		if a[k].Sign() != 0 {
			zero = false
		}
	}
	return !zero && ratDot3(a, b).Sign() > 0
}

// recordCaps returns owner's faces that carry a CapRecord.
func recordCaps(owner *topo.Body) []*topo.Face {
	var out []*topo.Face
	for _, f := range topobuild.Faces(owner) {
		if f.CapRecord != nil {
			out = append(out, f)
		}
	}
	return out
}
