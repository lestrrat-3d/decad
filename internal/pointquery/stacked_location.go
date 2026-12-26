package pointquery

import (
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/r3"
)

// readStacked reads an undisplaced stacked prism record: the union of every
// slab's regions swept over that slab's interval, carried through the record's
// frame and placement (agent-docs/point-containment-design.md §9). A displaced
// record is unread.
func readStacked(budget *proofbound.WorkBudget, sp stackedrecord.Payload) (reading, error) {
	if sp.SectionDelta != 0 {
		return unread{}, nil
	}
	return readSlabs(budget, sp.Slabs, sp.Frame, sp.Xform)
}

// readCup reads a shell's cup by the slabs it stores, which are the body where neither the offset outline nor the
// thickness is displaced (§9.1). Any other cup is unread.
func readCup(budget *proofbound.WorkBudget, cp cupwall.Payload) (reading, error) {
	if cp.OffsetDelta != 0 || cp.ThicknessDelta != 0 {
		return unread{}, nil
	}
	return readStacked(budget, cp.Stack)
}

// readStackBrep reads a BRep that keeps the
// slabs a stacked Union built it from (agent-docs/prism-boolean-design.md Part G
// §4.1), when its faces are exactly those slabs' loops at their levels: a
// zero stack and face displacement, no blend face, loop band or shell band,
// and a first face that is a planar cap in the reference frame the stack is
// stated in (agent-docs/point-containment-design.md §9.1). Every other BRep
// is unread. A line-only A7
// Cut BRep instead combines its transient exact source prisms through §7.
func readStackBrep(budget *proofbound.WorkBudget, bp breprecord.Payload) (reading, error) {
	if cut := bp.PointQueryCut; cut != nil {
		for _, operand := range [...]prismrecord.Payload{cut.Target, cut.Tool} {
			if straight, err := operand.Profile.AllLinesWithin(budget); err != nil || !straight {
				return unread{}, err
			}
		}
		if bp.Stack != nil ||
			len(cut.Target.Profile.Holes) != 1 || len(cut.Tool.Profile.Holes) != 0 ||
			cut.Target.SectionDelta != 0 || cut.Tool.SectionDelta != 0 ||
			len(bp.Faces) == 0 || bp.HasPatches() {
			return unread{}, nil
		}
		for _, face := range bp.Faces {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			if face.Blend != "" {
				return unread{}, nil
			}
		}
		target, err := readPrism(budget, cut.Target)
		if err != nil {
			return nil, err
		}
		tool, err := readPrism(budget, cut.Tool)
		if err != nil {
			return nil, err
		}
		return &cutReading{target: target, tool: tool}, nil
	}
	stack := bp.Stack
	if stack == nil || stack.Delta != 0 || len(bp.Faces) == 0 ||
		bp.HasPatches() {
		return unread{}, nil
	}
	for _, face := range bp.Faces {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if face.Delta != 0 || face.Z0Delta != 0 || face.Z1Delta != 0 || face.Blend != "" {
			return unread{}, nil
		}
		for _, splits := range [...][]brepgeom.Split{face.Side0, face.Side1} {
			for _, split := range splits {
				if err := budget.Step(); err != nil {
					return nil, err
				}
				if split.ZDelta != 0 {
					return unread{}, nil
				}
			}
		}
	}
	if first := bp.Faces[0]; !first.Planar() || first.Sweep != (r3.Vec{}) {
		return unread{}, nil
	}
	read, err := readSlabs(budget, stack.Slabs, bp.Faces[0].Frame, bp.Xform)
	slabs, ok := read.(*slabReading)
	if err != nil || !ok {
		return read, err
	}
	// The BRep joins each junction at one canonical vertex
	// (agent-docs/prism-boolean-design.md Part G §4.1); the route reads only
	// loops whose junctions close at two equal ends, where that vertex is
	// the recorded end itself.
	for _, regions := range slabs.regions {
		for _, region := range regions {
			if !region.ok {
				return unread{}, nil
			}
			if closed, err := region.rings.closed(budget); err != nil || !closed {
				return unread{}, err
			}
		}
	}
	return slabs, nil
}

// cutReading is a target less a tool.
type cutReading struct{ target, tool reading }

func (r *cutReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	target, ok, err := r.target.locate(budget, p)
	if err != nil || !ok {
		return Undecided, false, err
	}
	tool, ok, err := r.tool.locate(budget, p)
	if err != nil || !ok {
		return Undecided, false, err
	}
	result := meet(target, complement(tool))
	return result, result != Undecided, nil
}

// slabReading is a stack of slabs: slab i lies between levels i and i+1.
type slabReading struct {
	into    partMap
	levels  []level
	regions [][]regionReading
}

// readSlabs reads every slab's regions swept
// over its interval in the plane coordinates frame and xform place
// (§9.2). Every level must carry zero displacement, and the record must pass
// the reject-only stack checks: a slab, a region per slab, Z0 < Z1, and one
// held level shared by consecutive slabs. Each slab and region it reads
// charges budget one step.
func readSlabs(budget *proofbound.WorkBudget, slabs []stackedrecord.Slab, frame r3.Frame, xform r3.Transform) (reading, error) {
	if len(slabs) == 0 {
		return unread{}, nil
	}
	out := slabReading{levels: make([]level, 0, len(slabs)+1), regions: make([][]regionReading, len(slabs))}
	for i, slab := range slabs {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if slab.Z0Delta != 0 || slab.Z1Delta != 0 || len(slab.Regions) == 0 {
			return unread{}, nil
		}
		z0, z1 := proof.FloatRat(slab.Z0), proof.FloatRat(slab.Z1)
		if z0 == nil || z1 == nil || z0.Cmp(z1) >= 0 {
			return unread{}, nil
		}
		if i == 0 {
			out.levels = append(out.levels, newLevel(z0))
		} else if out.levels[i].z.Cmp(z0) != 0 {
			return unread{}, nil
		}
		out.levels = append(out.levels, newLevel(z1))
	}
	var ok bool
	if out.into, ok = prismMap(frame, xform); !ok {
		return unread{}, nil
	}
	for i, slab := range slabs {
		out.regions[i] = make([]regionReading, len(slab.Regions))
		for j, profile := range slab.Regions {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			region, err := readRegion(budget, profile)
			if err != nil {
				return nil, err
			}
			out.regions[i][j] = region
		}
	}
	return &out, nil
}

// locate classifies p against the union of the slabs. Each level and region it reads charges budget one step.
func (r *slabReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	near := r.into.rounded(p)
	q := &roundedPoint{u: near[0], v: near[1]}
	at, decided, err := r.classify(budget, func(l level) int { return q.sign(near[2].Sub(l.near)) }, q)
	if err != nil || !q.uncertain {
		return at, decided, err
	}
	local := r.into.exact(p)
	return r.classify(budget, func(l level) int { return local[2].Cmp(l.z) }, planePoint{u: local[0], v: local[1]})
}

// classify reads a point by its sign against a level, above, and its place q in the plane.
func (r *slabReading) classify(budget *proofbound.WorkBudget, above func(level) int, q regionQuery) (Location, bool, error) {
	n := len(r.regions)
	if above(r.levels[0]) < 0 || above(r.levels[n]) > 0 {
		return Outside, true, nil
	}
	slabClass := func(i int) (Location, error) {
		if i < 0 || i >= n {
			return Outside, nil
		}
		acc := Outside
		for _, region := range r.regions[i] {
			if err := budget.Step(); err != nil {
				return Undecided, err
			}
			class, err := region.locate(budget, q)
			if err != nil {
				return Undecided, err
			}
			acc = join(acc, regionLocation(class))
		}
		return acc, nil
	}
	var result Location
	for k := range r.levels {
		if err := budget.Step(); err != nil {
			return Undecided, false, err
		}
		cmp := above(r.levels[k])
		if cmp > 0 {
			continue
		}
		below, err := slabClass(k - 1)
		if err != nil {
			return Undecided, false, err
		}
		result = below
		if cmp == 0 {
			over, err := slabClass(k)
			if err != nil {
				return Undecided, false, err
			}
			result = atLevel(below, over)
		}
		break
	}
	return result, result != Undecided, nil
}

// atLevel classifies a point on a level between two slabs from its plane
// class in the slab below and the slab above, a missing slab reading
// outside (§9.2's table). Near the point the material is the lower region
// under the level and the upper region over it. On either region's boundary
// the point is material with non-material points across that boundary on
// its own side of the level. Inside one and outside the other, the points
// straight across the level on the outside side are not material. Equal
// decided classes carry over, and any other pair is Undecided.
func atLevel(below, above Location) Location {
	switch {
	case below == OnBoundary || above == OnBoundary:
		return OnBoundary
	case below == Undecided || above == Undecided:
		return Undecided
	case below == above:
		return below
	}
	return OnBoundary
}
