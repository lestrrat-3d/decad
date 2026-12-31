package revolveshell

import (
	"cmp"
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/pointcone"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// sectorCrossingLimit is the widest disk, in mm, a crossing of two sector
// outlines may stay uncertain in.
const sectorCrossingLimit = 0.1

// sectorGroup is a run of sectors whose outlines cross their neighbours'. It
// is built like one sector: every member is a loft from the same point over an
// outline in the same plane, cut by the same cones, so their union is that
// loft over the union of the outlines. A sector that crosses none is a group
// of its own.
type sectorGroup struct {
	Members []int // source indices, in walk order
	Path    []pointcone.SectorNode
	Sector  [2]float64
	// Motion places the group. Path and Sector are in the frame before it,
	// which is the unplaced source's for a group of one.
	Motion r3.Transform
	Charge massmoment.MapCharge
	Drift  float64
	// Copies holds each member's charge relative to the first one. Round
	// bounds what those placements move a station by, and Splice how far the
	// true outline may leave the held one where two members cross. SpliceVolume
	// bounds the volume between the held path and the held outlines' union.
	Copies                      []massmoment.MapCharge
	Round, Splice, SpliceVolume float64
}

// sectorGrouping is what sectorGroups reads from one certificate and source
// set. A join takes it from its caller so the set is read once.
type sectorGrouping struct {
	separate bool // the sources are separate as whole solids
	groups   []sectorGroup
}

// sectorGroups checks every source's placement and joins the sectors whose
// outlines cross. Sources that are separate as whole solids each stay alone.
func sectorGroups(cert *facetedrecord.RevolveLoftSectorCertificate,
	sources []facetedrecord.Payload) (*sectorGrouping, error) {
	section, record := cert.Section, cert.Trim
	if sources[0].PointCone != record || sources[0].Xform != r3.Identity() {
		return nil, fmt.Errorf("%w: first sector lost its source", decaderr.ErrUnsupported)
	}
	path := make([]pointcone.SectorNode, len(cert.Loop))
	for i, node := range cert.Loop {
		path[i] = pointcone.SectorNode{P: node.Point, GroupToNext: node.GroupToNext,
			Crossing: node.Crossing, RootBoundary: node.RootBoundary, Angle: node.Angle}
	}
	groups := make([]sectorGroup, len(sources))
	for i, source := range sources {
		g := sectorGroup{Members: []int{i}, Path: path, Sector: cert.Sector, Motion: r3.Identity(),
			Copies: make([]massmoment.MapCharge, 1)}
		if i != 0 {
			if source.RevolveLoftSector == nil || source.RevolveLoftSector.Source != record ||
				source.Xform != source.RevolveLoftSector.Motion {
				return nil, fmt.Errorf("%w: placed sector lost its source", decaderr.ErrUnsupported)
			}
			var err error
			g.Motion = source.RevolveLoftSector.Motion
			if g.Charge, g.Drift, err = massmoment.AxisPlacementCharge(g.Motion, section.Axis); err != nil {
				return nil, err
			}
		}
		groups[i] = g
	}
	if RevolveSectorSourcesSeparate(sources, section.Axis) {
		return &sectorGrouping{separate: true, groups: groups}, nil
	}
	crossed, err := crossingGroups(cert, groups)
	if err != nil {
		return nil, err
	}
	return &sectorGrouping{groups: crossed}, nil
}

// crossingGroups merges the single groups whose outlines cross. All outlines
// must lie in one plane square to the axis, so the turns keep them in it.
func crossingGroups(cert *facetedrecord.RevolveLoftSectorCertificate, single []sectorGroup) ([]sectorGroup, error) {
	plane, basis := cert.Base.PointSection.Plane, cert.Section.AngleBasis()
	if !facetproof.SquarePlane(plane.U, plane.V, cert.Section.Axis.Vec()) {
		return nil, fmt.Errorf("%w: sector outlines have no common plane", decaderr.ErrUnsupported)
	}
	n, loop := len(single), cert.Loop
	last := len(loop) - 1
	radius := 0.0
	for _, node := range loop {
		radius = max(radius, proofbound.Radius3D(max(math.Abs(node.Point.X), math.Abs(node.Point.Y), math.Abs(node.Point.Z))))
	}
	placedRound := func(drift float64) float64 {
		return proofbound.AbsSumUpper(proofbound.RigidRoundAllow(radius, 0), proofbound.ProductUpper(drift, radius))
	}
	// The bound is ordered as facetproof.Outline asks. Each held chord belongs to
	// one piece of a source entity between two stations on it, and strays from
	// that piece by at most MeshBound. A root contact is a held point within
	// CrossingBound of the true one on its piece, which moves its two chords by
	// no more than that. A turn is charged by placedRound.
	outlines, middle := make([]facetproof.Outline, n), make([]float64, n)
	for i, g := range single {
		o := facetproof.Outline{Bound: proofbound.AbsSumUpper(placedRound(g.Drift), massmoment.PlacedBound(
			proofbound.AbsSumUpper(cert.Base.MeshBound, cert.CrossingBound), g.Charge))}
		for _, node := range loop {
			p := g.Motion.Apply(node.Point)
			if basis.General {
				o.Points = append(o.Points, [2]float64{p.Dot(basis.E0), p.Dot(basis.E1)})
			} else {
				o.Points = append(o.Points, [2]float64{p.Y, p.Z})
			}
		}
		outlines[i] = o
		middle[i] = basis.AngleAt(g.Motion.Apply(loop[0].Point.Add(loop[last].Point)), 0)
	}
	// Walk the sectors in the direction their own paths run.
	order := make([]int, n)
	for i := range order {
		order[i] = i
	}
	slices.SortStableFunc(order, func(a, b int) int { return cmp.Compare(middle[a], middle[b]) })
	if loop[0].Angle > loop[last].Angle {
		slices.Reverse(order)
	}
	hub := proofbound.AbsSumUpper(outlines[0].Bound, max(
		math.Hypot(outlines[0].Points[0][0], outlines[0].Points[0][1]),
		math.Hypot(outlines[0].Points[last][0], outlines[0].Points[last][1])))
	next := make(map[int]*facetproof.OutlineCrossing) // by position in order
	for i := range n {
		for j := i + 1; j < n; j++ {
			at, a, b := i, order[i], order[j]
			if i == 0 && j == n-1 && n > 2 {
				at, a, b = j, b, a
			} else if n == 2 && math.Abs(middle[a]-middle[b]) > math.Pi {
				at, a, b = j, b, a
			}
			cross, crosses, err := facetproof.CrossOutlines(outlines[a], outlines[b], sectorCrossingLimit)
			if err != nil {
				return nil, err
			}
			if !crosses {
				continue
			}
			var others []facetproof.Outline
			for k, o := range outlines {
				if k != a && k != b {
					others = append(others, o)
				}
			}
			if (at == i && j != i+1) || !cross.Clear(hub, others...) {
				return nil, fmt.Errorf("%w: a sector crossing is not clear of the hub or of a third sector",
					decaderr.ErrUnsupported)
			}
			next[at] = &cross
		}
	}
	if len(next) == n {
		return nil, fmt.Errorf("%w: crossing sectors leave no free part of the hub", decaderr.ErrUnsupported)
	}
	var groups []sectorGroup
	for start := range n {
		if next[(start+n-1)%n] != nil {
			continue
		}
		g := single[order[start]]
		back, err := g.Motion.Inverse()
		g.Path = slices.Clone(g.Path)
		if err != nil {
			return nil, fmt.Errorf("%w: placed sector has no inverse motion", decaderr.ErrUnsupported)
		}
		from := 0
		for k := start; next[k%n] != nil; k++ {
			cross, member := next[k%n], single[order[(k+1)%n]]
			if from > cross.First {
				return nil, fmt.Errorf("%w: a sector is covered by its neighbours", decaderr.ErrUnsupported)
			}
			// The path still ends with the whole route of the member before.
			cut, held := len(g.Path)-(last-cross.First), outlines[order[k%n]].Points[cross.First:]
			p, q := g.Path[cut-1].P, g.Path[cut].P
			at := math.Hypot(cross.At[0]-held[0][0], cross.At[1]-held[0][1]) /
				math.Hypot(held[1][0]-held[0][0], held[1][1]-held[0][1])
			corner := p.Add(q.Sub(p).Scale(at))
			copied, err := member.Motion.Then(back)
			if err != nil {
				return nil, fmt.Errorf("%w: placed sector has no relative motion", decaderr.ErrUnsupported)
			}
			charge, drift, err := massmoment.AxisPlacementCharge(copied, cert.Section.Axis)
			if err != nil {
				return nil, err
			}
			offset := len(g.Members) * (len(cert.Trim.Base.Groups) - 1)
			g.Path = append(g.Path[:cut], pointcone.SectorNode{P: corner, Crossing: -1,
				GroupToNext: loop[cross.Second].GroupToNext + offset})
			for _, node := range single[0].Path[cross.Second+1:] {
				node.P = copied.Apply(node.P)
				node.GroupToNext += offset
				g.Path = append(g.Path, node)
			}
			from = cross.Second + 1
			g.Members, g.Copies = append(g.Members, member.Members...), append(g.Copies, charge)
			g.Round = max(g.Round, proofbound.AbsSumUpper(placedRound(member.Drift), placedRound(g.Drift), placedRound(drift)))
			// The held outlines cross within Radius of At, so the path leaves
			// their union by triangles on the two crossing chords. The loft from
			// the origin over them is no deeper than radius, and the cones cut it
			// between the origin and the plane, where it is no wider.
			chords := proofbound.AbsSumUpper(proofbound.DvLenUpper(proofbound.HeldDelta(p, q)), proofbound.DvLenUpper(
				proofbound.HeldDelta(loop[cross.Second].Point, loop[cross.Second+1].Point)))
			g.SpliceVolume = proofbound.AbsSumUpper(g.SpliceVolume,
				proofbound.ProductUpper(proofbound.ProductUpper(cross.Radius, chords), radius))
			g.Splice = max(g.Splice, proofbound.ProductUpper(2, cross.Radius))
		}
		if len(g.Members) > 1 {
			a, b := &g.Path[0], &g.Path[len(g.Path)-1]
			b.Angle = basis.AngleAt(b.P, a.Angle-math.Pi)
			g.Sector = [2]float64{min(a.Angle, b.Angle), max(a.Angle, b.Angle)}
		}
		groups = append(groups, g)
	}
	slices.SortFunc(groups, func(a, b sectorGroup) int { return cmp.Compare(slices.Min(a.Members), slices.Min(b.Members)) })
	return groups, nil
}

// sectorShape is one cap in the source plane, with its cone-map bounds.
type sectorShape struct {
	nodes                                      []pointcone.SectorNode
	caps                                       [][3]int
	edges                                      []pointcone.SectorEdge
	farRound                                   float64
	upperBound, upperLip, lowerBound, lowerLip float64
	area                                       float64
}

// newSectorShape triangulates group's cap. seam, when set, is an angle the cap
// needs a root station at.
func newSectorShape(ctx context.Context, cert *facetedrecord.RevolveLoftSectorCertificate, group *sectorGroup,
	sag float64, seam *float64, capLimit float64, rounds, maxCells int) (*sectorShape, error) {
	angles, sector, err := revolveSectionAngles(cert.Section, group.Sector, sag, seam)
	if err != nil {
		return nil, err
	}
	s := &sectorShape{}
	s.nodes, s.caps, s.edges, s.farRound, err = sectorCap(ctx, cert, group.Path, angles, sector,
		capLimit, rounds, rounds, maxCells)
	for splits := rounds + 1; errors.Is(err, errSectorRootStations) && splits <= rounds+4; splits++ {
		s.nodes, s.caps, s.edges, s.farRound, err = sectorCap(ctx, cert, group.Path, angles, sector,
			capLimit, rounds, splits, maxCells)
	}
	if err != nil {
		return nil, err
	}
	far := make([]r3.Vec, len(s.nodes))
	for i, node := range s.nodes {
		far[i] = node.P
	}
	geom := pointcone.CapGeometry(far, s.caps, cert.Trim.Upper.Axis)
	s.upperBound, s.upperLip, err = pointcone.CapBound(geom, cert.Trim.Upper.BoundConstants())
	if err != nil {
		return nil, err
	}
	s.lowerBound, s.lowerLip, err = pointcone.CapBound(geom, cert.Trim.Lower.BoundConstants())
	s.area = pointcone.CapArea(far, s.caps)
	return s, err
}

// boundInput completes in for a plan of group built on shape: the sums run over
// the group's members, each charged for its placement inside the group. The
// union's boundary lies in the members' boundaries, so its area is at most the
// sum of theirs.
func (g *sectorGroup) boundInput(ctx context.Context, in SectorJoinBoundInput, shape *sectorShape,
	sources []facetedrecord.Payload) (SectorJoinBoundInput, error) {
	in.FarRound, in.CapArea, in.Splice = shape.farRound, shape.area, g.Splice
	in.UpperBound, in.UpperLip, in.LowerBound, in.LowerLip = shape.upperBound, shape.upperLip, shape.lowerBound, shape.lowerLip
	in.Lip = proofbound.AbsSumUpper(1, in.UpperLip, in.LowerLip)
	in.CapFactor = max(1, proofbound.ProductUpper(in.UpperLip, in.UpperLip), proofbound.ProductUpper(in.LowerLip, in.LowerLip))
	if len(g.Members) == 1 {
		return in, nil
	}
	one := in
	in.BaseArea, in.BaseVolSymDiff = 0, g.SpliceVolume
	for k, copied := range g.Copies {
		source := sources[g.Members[k]]
		held, err := proofbound.PerturbedAreaUpperContext(ctx, source.Verts, source.Tris, 0)
		if err != nil {
			return in, err
		}
		in.BaseArea = proofbound.AbsSumUpper(in.BaseArea, held, source.AreaSlack)
		in.BaseMeshBound = max(in.BaseMeshBound, massmoment.PlacedBound(one.BaseMeshBound, copied))
		in.BaseVolSymDiff = proofbound.AbsSumUpper(in.BaseVolSymDiff,
			proofbound.ProductUpper(proofbound.AbsSumUpper(1, copied.Volume), one.BaseVolSymDiff))
	}
	return in, nil
}
