package breploop

import (
	"fmt"
	"maps"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
)

// This file is the loop network of agent-docs/modify-design.md Part V §6:
// Table LB's LB7 over the touched loops Selection.AdmitNetwork admitted, the
// walk and corner roles that decide which band builds each shared cylinder
// and each sphere octant, and the sphere junctions the body build mints.

// Network is a loop network's classification: the JunctionSphere entries,
// whose band indices count from the first band the rewrite appends, and the
// sphere vertices' reference coordinates, at which TrimPlanar merges a
// corner two bands claim.
type Network struct {
	Junctions []breprecord.BandJunction
	sphere    map[[3]float64]struct{}
}

// sphereFaceLimit is LB7's thin-slice rule: a sphere vertex met by three
// touched faces refuses until the covered corner is built.
const sphereFaceLimit = 2

// netLoop is one touched loop's corners and walks in reference coordinates:
// corner k is walk k's start.
type netLoop struct {
	corner [][3]float64
	uses   []int
}

// ClassifyNetwork is LB7 (SL5) over the touched loops sels, already read by
// ClassifyLoop, and assigns each loop's roles in place. Every test is exact
// on recorded reference coordinates. Rule by rule: every band removes
// material (σ = −1); every shared edge is a straight line along one reference
// axis held by two touched loops on planar faces normal to the two other axes,
// and no face pair shares two edges; a sphere vertex — each end of a shared
// edge, and each corner whose three record edges are all selected — meets
// exactly three straight record edges along three distinct axes and three
// planar faces, each face's outward normal opposing the edge along its own
// normal axis (one convex octant); the touched loop's corner there is an LF4
// miter, and neither it nor its two neighbours is charged; and a sphere
// vertex has two touched faces (sphereFaceLimit).
//
// Roles: a shared edge's walk is WalkOwn on the lower face index and
// WalkGuest on the other. At a sphere vertex the lowest touched face's corner
// is CornerSphere, the corner of the band owning the third edge — the edge
// along the owner's normal axis, owned by the lowest touched face holding it —
// is CornerSphereEnd, and any other touched corner CornerCovered; the owner's
// two walks must be own, the sphere end's walks the third edge (own) and one
// guest, and a covered corner's both guest.
func (r *State) ClassifyNetwork(sels []Sel) (*Network, error) {
	refuse := func(reason string) error { return r.Refuse("SL5", reason) }
	loops := make([]netLoop, len(sels))
	byLoop := map[[2]int]int{}
	for si, sel := range sels {
		if sel.Sigma != -1 {
			return nil, refuse(fmt.Sprintf(`brep face %s's loop is filled by its band, which a loop network does not build`, r.Payload.Faces[sel.Face].Role))
		}
		byLoop[[2]int{sel.Face, sel.Loop}] = si
		n := len(r.Topology.Planar[sel.Face][sel.Loop])
		l := netLoop{corner: make([][3]float64, n), uses: make([]int, n)}
		for k := range n {
			ui := r.LoopUse[[3]int{sel.Face, sel.Loop, k}]
			l.uses[k] = ui
			l.corner[k] = r.Topology.Uses[ui].From
		}
		loops[si] = l
		sels[si].Walks = make([]breprecord.WalkRole, n)
		sels[si].Corners = make([]breprecord.CornerRole, n)
		sels[si].SphereFaces = make([]uint8, n)
	}

	// Shared edges.
	pairs := map[[2]int]struct{}{}
	var sphereAt [][3]float64
	addSphere := func(v [3]float64) {
		if !slices.Contains(sphereAt, v) {
			sphereAt = append(sphereAt, v)
		}
	}
	for si, sel := range sels {
		for k, ui := range loops[si].uses {
			pu := r.Topology.Uses[r.partner(ui)]
			if _, ok := byLoop[[2]int{pu.Face, pu.Loop}]; pu.Part != brepgeom.LoopSeg || !ok {
				continue
			}
			u := r.Topology.Uses[ui]
			axis, ok := lineAxis(u)
			nF, nG := r.Topology.Embeds[sel.Face].Axis[2], r.Topology.Embeds[pu.Face].Axis[2]
			if !ok || nF == axis || nG == axis || nF == nG {
				return nil, refuse(fmt.Sprintf(`the edge brep faces %s and %s share is no straight line along a reference axis between two faces normal to the other two`,
					r.Payload.Faces[sel.Face].Role, r.Payload.Faces[pu.Face].Role))
			}
			if sel.Face < pu.Face {
				key := [2]int{sel.Face, pu.Face}
				if _, dup := pairs[key]; dup {
					return nil, refuse(fmt.Sprintf(`brep faces %s and %s share two edges`, r.Payload.Faces[sel.Face].Role, r.Payload.Faces[pu.Face].Role))
				}
				pairs[key] = struct{}{}
			} else {
				sels[si].Walks[k] = breprecord.WalkGuest
			}
			addSphere(u.From)
			addSphere(u.To)
		}
	}

	// Corners whose three record edges are all selected.
	incident := r.incidence()
	selectedEdge := map[int]struct{}{}
	for _, ei := range r.Matched {
		if ei >= 0 {
			selectedEdge[ei] = struct{}{}
		}
	}
	for si := range sels {
		for _, v := range loops[si].corner {
			edges := incident[v]
			all := len(edges) == 3
			for _, ei := range edges {
				if _, ok := selectedEdge[ei]; !ok {
					all = false
				}
			}
			if all {
				addSphere(v)
			}
		}
	}

	work := freeform.NewFreeformWork()
	reads := make([]breprecord.FilletLoopRead, len(sels))
	for si, sel := range sels {
		f := r.Payload.Faces[sel.Face]
		fr, err := breprecord.FilletLoopOf(r.Budget, f.RegionLoop(sel.Loop), r.Setback.Dc, r.Setback.DcDelta, f.Role, work)
		if err != nil {
			return nil, r.WrapFace(sel.Face, err)
		}
		if len(fr.Walks) != len(loops[si].uses) {
			return nil, refuse(fmt.Sprintf(`brep face %s's loop coalesces two recorded walks`, f.Role))
		}
		reads[si] = fr
	}

	net := &Network{sphere: map[[3]float64]struct{}{}}
	for _, v := range sphereAt {
		if err := r.sphereVertex(sels, loops, reads, incident, v, net); err != nil {
			return nil, err
		}
		net.sphere[v] = struct{}{}
	}
	return net, nil
}

// sphereVertex is LB7's rule at sphere vertex v: the octant, the touched
// corners' classes, the roles and the junction.
func (r *State) sphereVertex(sels []Sel, loops []netLoop, reads []breprecord.FilletLoopRead,
	incident map[[3]float64][]int, v [3]float64, net *Network) error {
	at := fmt.Sprintf(`(%s, %s, %s)`, selectorquery.RenderCoord(v[0]), selectorquery.RenderCoord(v[1]), selectorquery.RenderCoord(v[2]))
	refuse := func(reason string) error {
		return r.Refuse("SL5", fmt.Sprintf(`the sphere vertex at %s %s`, at, reason))
	}
	edges := incident[v]
	if len(edges) != 3 {
		return refuse(fmt.Sprintf(`meets %d record edges, not three`, len(edges)))
	}
	// edgeAlong[i] is the record edge along axis i; dir[i] its direction away
	// from v; faceNormal[i] the face normal to axis i.
	var edgeAlong [3]int
	var dir [3]float64
	seen := [3]bool{}
	faces := map[int]struct{}{}
	for _, ei := range edges {
		owner := r.Topology.Uses[r.Topology.Edges[ei][0]]
		axis, ok := lineAxis(owner)
		if !ok || seen[axis] {
			return refuse(`meets an edge that is no straight line along its own reference axis`)
		}
		seen[axis] = true
		edgeAlong[axis] = ei
		other := owner.DirTo
		if other == v {
			other = owner.DirFrom
		}
		dir[axis] = 1
		if other[axis] < v[axis] {
			dir[axis] = -1
		}
		for _, ui := range r.Topology.Edges[ei] {
			faces[r.Topology.Uses[ui].Face] = struct{}{}
		}
	}
	if len(faces) != 3 {
		return refuse(fmt.Sprintf(`meets %d faces, not three`, len(faces)))
	}
	faceNormal := [3]int{-1, -1, -1}
	order := slices.Sorted(maps.Keys(faces))
	for _, fi := range order {
		f := r.Payload.Faces[fi]
		if !f.Planar() {
			return refuse(fmt.Sprintf(`meets brep face %s, which is not planar`, f.Role))
		}
		e := r.Topology.Embeds[fi]
		if faceNormal[e.Axis[2]] >= 0 {
			return refuse(`meets two faces normal to one axis`)
		}
		faceNormal[e.Axis[2]] = fi
		outward := -e.Sign[2]
		if f.Outward {
			outward = e.Sign[2]
		}
		if !(outward*dir[e.Axis[2]] < 0) {
			return refuse(`is no convex corner of the body`)
		}
	}

	// The touched corners at v, by face.
	type touch struct{ si, k int }
	var touches []touch
	for si := range sels {
		k := slices.Index(loops[si].corner, v)
		if k < 0 {
			continue
		}
		n := len(loops[si].corner)
		fr := reads[si]
		switch {
		case fr.Loop.Corners[k] != filletband.Miter:
			return refuse(fmt.Sprintf(`is no LF4 miter of brep face %s's loop`, r.Payload.Faces[sels[si].Face].Role))
		case fr.Loop.Charged((k+n-1)%n) || fr.Loop.Charged(k) || fr.Loop.Charged((k+1)%n):
			return refuse(fmt.Sprintf(`sits beside a near-tangent join, radial step or restated arc of brep face %s's loop`, r.Payload.Faces[sels[si].Face].Role))
		}
		touches = append(touches, touch{si, k})
	}
	if len(touches) < 2 || len(touches) > 3 {
		return refuse(fmt.Sprintf(`is met by %d touched loops`, len(touches)))
	}
	if len(touches) > sphereFaceLimit {
		return refuse(`is met by three touched faces, whose covered corner is not built`)
	}
	slices.SortFunc(touches, func(a, b touch) int { return sels[a.si].Face - sels[b.si].Face })
	owner := touches[0]
	ownerAxis := r.Topology.Embeds[sels[owner.si].Face].Axis[2]
	third := edgeAlong[ownerAxis]
	end := -1
	for i, t := range touches {
		if i == 0 {
			continue
		}
		n := len(loops[t.si].uses)
		if r.Topology.EdgeOf[loops[t.si].uses[t.k]] == third || r.Topology.EdgeOf[loops[t.si].uses[(t.k+n-1)%n]] == third {
			end = i
			break
		}
	}
	if end < 0 {
		return refuse(`has no touched loop holding the edge across the sphere owner's face`)
	}
	for i, t := range touches {
		n := len(loops[t.si].uses)
		prev, next := sels[t.si].Walks[(t.k+n-1)%n], sels[t.si].Walks[t.k]
		switch i {
		case 0:
			if prev != breprecord.WalkOwn || next != breprecord.WalkOwn {
				return refuse(`has a sphere owner corner with a guest walk`)
			}
			sels[t.si].Corners[t.k] = breprecord.CornerSphere
			sels[t.si].SphereFaces[t.k] = uint8(len(touches))
		case end:
			thirdWalk, endOfWalk := t.k, 0
			if r.Topology.EdgeOf[loops[t.si].uses[t.k]] != third {
				thirdWalk, endOfWalk = (t.k+n-1)%n, 1
			}
			guest := prev
			if thirdWalk == (t.k+n-1)%n {
				guest = next
			}
			if sels[t.si].Walks[thirdWalk] != breprecord.WalkOwn || guest != breprecord.WalkGuest {
				return refuse(`has a sphere end corner whose walks are not the third edge and one guest`)
			}
			sels[t.si].Corners[t.k] = breprecord.CornerSphereEnd
			none := breprecord.BandPlace{Band: -1, Walk: -1, Corner: -1, End: -1, Terminal: -1}
			side, endPlace := none, none
			side.Band, side.Corner = owner.si, owner.k
			endPlace.Band, endPlace.Walk, endPlace.End = t.si, thirdWalk, endOfWalk
			net.Junctions = append(net.Junctions, breprecord.BandJunction{Kind: breprecord.JunctionSphere, Side: side, End: endPlace})
		default:
			if prev != breprecord.WalkGuest || next != breprecord.WalkGuest {
				return refuse(`has a covered corner with an own walk`)
			}
			sels[t.si].Corners[t.k] = breprecord.CornerCovered
		}
	}
	return nil
}

// incidence lists the record edges at each reference-coordinate vertex.
func (r *State) incidence() map[[3]float64][]int {
	out := map[[3]float64][]int{}
	for ei, pair := range r.Topology.Edges {
		owner := r.Topology.Uses[pair[0]]
		out[owner.DirFrom] = append(out[owner.DirFrom], ei)
		if owner.DirTo != owner.DirFrom {
			out[owner.DirTo] = append(out[owner.DirTo], ei)
		}
	}
	return out
}

// lineAxis is the one reference axis a straight use runs along.
func lineAxis(u brepgeom.Use) (int, bool) {
	if u.Key.Circular {
		return 0, false
	}
	axis, differ := -1, 0
	for i := range 3 {
		if u.DirFrom[i] != u.DirTo[i] {
			axis = i
			differ++
		}
	}
	return axis, differ == 1
}
