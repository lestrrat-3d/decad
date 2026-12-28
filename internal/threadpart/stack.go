package threadpart

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/screwshell"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// stack is a part of several slabs along one axis (§4, rule 1). A loop of it is a wall column: one loop of a section with
// the slabs it runs through without a break.
type stack struct {
	stackedrecord.Payload
	columns []stackedrecord.WallColumn
	inSlab  [][]stackedrecord.SlabLoop
}

// stepped is the record of part where that is a plain stack: slabs of one region each, no blend, no displacement, and one
// face at each shoulder.
func stepped(work *proofbound.WorkBudget, part *topo.Body) (*stack, error) {
	sp, ok := part.Payload.(stackedrecord.Payload)
	if !ok || len(sp.Slabs) < 2 || sp.SectionDelta != 0 || sp.Rounded != nil || sp.RepeatInsetLocal != 0 || sp.ClosedShell {
		return nil, declined("the part is neither a plain prism nor a plain stack")
	}
	size := 1
	for _, s := range sp.Slabs {
		if len(s.Regions) != 1 || s.Z0Delta != 0 || s.Z1Delta != 0 {
			return nil, declined("the part is neither a plain prism nor a plain stack")
		}
		size += 1 + len(s.Regions[0].Outer.Segments)
		for _, l := range s.Regions[0].Holes {
			size += 1 + len(l.Segments)
		}
	}
	// Each loop is compared with every one of the slab below.
	if err := take(work, size); err != nil {
		return nil, err
	}
	if err := work.SpendWork(uint64(size) * uint64(size)); err != nil {
		return nil, err
	}
	s := &stack{Payload: sp}
	var err error
	if s.columns, s.inSlab, err = sp.Columns(); err != nil {
		return nil, err
	}
	for k := range sp.Interfaces {
		if patches, err := sp.InterfacePatches(s.columns, s.inSlab, k); err != nil || len(patches) != 1 {
			return nil, declined("a shoulder of the part has more than one face")
		}
	}
	return s, nil
}

// column is the loop that f is a wall of.
func (s *stack) column(f *topo.Face) (loop int, side bool) {
	for _, o := range f.Origins {
		var slab, region, l, j int
		if n, err := fmt.Sscanf(o.Role, "slab(%d).region(%d).side(%d,%d)", &slab, &region, &l, &j); err != nil || n != 4 {
			return 0, false
		}
		at := slices.IndexFunc(s.columns, func(c stackedrecord.WallColumn) bool {
			return c.Start == slab && c.Region == region && c.LoopIndex == l
		})
		if at < 0 || side && at != loop {
			return 0, false
		}
		loop, side = at, true
	}
	return loop, side
}

// loopOf is the loop of the part that f is a wall of.
func (s *site) loopOf(f *topo.Face) (loop int, side bool) {
	if s.stack != nil {
		return s.stack.column(f)
	}
	loop, side, _ = displacedface.FaceLoop(f)
	return loop, side
}

// through reports whether the threaded wall runs from one end of the part to the other.
func (s *site) through() bool {
	if s.stack == nil {
		return true
	}
	c := s.stack.columns[s.loop]
	return c.Start == 0 && c.End == len(s.stack.Slabs)-1
}

// readShoulder admits a rod whose wall runs from the part's near end, along the part's own axis, to a shoulder, with a
// groove that stops inside it. The rod's one slab holds that loop alone, so its free end is the rod's own face.
func (s *site) readShoulder() bool {
	c := s.stack.columns[s.loop]
	if !s.req.External || !s.req.Stopped || s.down || c.LoopIndex != 0 || c.Start != 0 || c.End != 0 || len(s.stack.inSlab[0]) != 1 {
		return false
	}
	s.boss, s.shoulder = true, s.stack.Slabs[0].Z1
	return true
}

// wallEnds names the faces the wall's two ends lie on: the part's two ends, or for a rod the near end and the shoulder.
func (s *site) wallEnds() (near, far string) {
	near, far = s.ends()
	if s.boss {
		far = s.far
	}
	return near, far
}

// heights are the levels of the part's flat faces above its near end, in rising order. The last is the wall's length.
func (s *site) heights() []float64 {
	if s.stack == nil {
		return []float64{0, s.span()}
	}
	out := make([]float64, 0, len(s.stack.Slabs)+1)
	for _, slab := range s.stack.Slabs {
		if s.down {
			out = append(out, s.part.Z1-slab.Z0)
		} else {
			out = append(out, slab.Z0-s.part.Z0)
		}
	}
	if s.down {
		slices.Reverse(out)
		out = append([]float64{0}, out...)
	} else {
		out = append(out, 0)
	}
	out[len(out)-1] = s.span()
	return out
}

// rises reports whether the flat face of the given role looks along the wall's axis.
func (s *site) rises(role string) bool {
	var k, i int
	if n, err := fmt.Sscanf(role, "floor(%d,%d)", &k, &i); err == nil && n == 2 {
		return !s.down
	}
	if n, err := fmt.Sscanf(role, "ceiling(%d,%d)", &k, &i); err == nil && n == 2 {
		return s.down
	}
	_, far := s.ends()
	return role == far
}

// ringed builds the part with loops in place of its own.
func (s *site) ringed(ctx context.Context, env topo.Env, loops []sectionrecord.LoopRecord) (*topo.Body, error) {
	pp := s.part
	if s.stack == nil {
		return prismrecord.Build(ctx, env, prismrecord.Payload{
			Profile: momentinput.Profile{Outer: loops[0], Holes: loops[1:]}, Frame: pp.Frame, Xform: pp.Xform,
			Z0: pp.Z0, Z1: pp.Z1, Z0Denoted: pp.Z0Denoted, Z1Denoted: pp.Z1Denoted}, freeform.NewFreeformWork())
	}
	slabs := slices.Clone(s.stack.Slabs)
	for k := range slabs {
		var region momentinput.Profile
		for _, l := range s.stack.inSlab[k] { // in the section's own order, the outer loop first
			if l.Loop == 0 {
				region.Outer = loops[l.Column]
			} else {
				region.Holes = append(region.Holes, loops[l.Column])
			}
		}
		slabs[k].Regions = []momentinput.Profile{region}
	}
	between, err := stackedrecord.Derive(ctx, slabs, s.stack.Interfaces)
	if err != nil {
		return nil, err
	}
	return stackedrecord.Build(ctx, env, stackedrecord.Payload{Slabs: slabs, Interfaces: between, Frame: pp.Frame, Xform: pp.Xform},
		stackedrecord.OwnPlan{})
}

// flatFace is one flat face of a stack's plate in the plate's section, seen so that its facets turn counterclockwise.
type flatFace struct {
	level int
	tris  [][3]int
}

// column of the plate as faces reads it: the levels its wall runs between, and one of its corners.
type column struct{ low, high, corner int }

// shoulders lowers thin to the least clearance of the outline of each flat face, which shows that no such face overlaps
// itself (§5, step 10), and requires every wall that passes the level of a face to stand outside it (step 26).
func shoulders(work *proofbound.WorkBudget, flat [][2]float64, faces map[string]*flatFace, columns map[int]*column, thin float64) (float64, error) {
	for _, f := range faces {
		if err := take(work, 6*len(f.tris)); err != nil {
			return 0, err
		}
		sides := make(map[[2]int]struct{}, 3*len(f.tris))
		var outline [][2]int
		for _, t := range f.tris {
			for k := range t {
				sides[[2]int{t[k], t[(k+1)%3]}] = struct{}{}
			}
		}
		for _, t := range f.tris {
			for k := range t {
				a, b := t[k], t[(k+1)%3]
				if _, inner := sides[[2]int{b, a}]; !inner {
					outline = append(outline, [2]int{a, b})
				}
			}
		}
		room, err := screwshell.ClearanceWithin(work, flat, outline, thin, false)
		if err != nil {
			return 0, err
		}
		thin = min(thin, room)
		for _, c := range columns {
			if inside := c.low < f.level && f.level < c.high; !inside {
				continue
			}
			if err := work.SpendWork(uint64(len(f.tris))); err != nil {
				return 0, err
			}
			for _, t := range f.tris {
				if !screwshell.Outside(flat[c.corner], flat[t[0]], flat[t[1]], flat[t[2]]) {
					return 0, declined("a wall passes through a shoulder's face")
				}
			}
		}
	}
	return thin, nil
}

// step is a floor under the least distance between two of the heights.
func step(heights []float64) float64 {
	least := math.Inf(1)
	for i := 1; i < len(heights); i++ {
		least = min(least, heights[i]-heights[i-1])
	}
	return least * (1 - 0x1p-48)
}

// stepRole is the role of the flat face between the slabs k and k+1 of a turned tube, whose wider slab is the lower one
// or not.
func stepRole(k int, lower bool) string {
	if lower {
		return fmt.Sprintf("floor(%d,0)", k)
	}
	return fmt.Sprintf("ceiling(%d,0)", k)
}

// tubeStack is the stack of the prisms of a stepped tube, and the meridian segment behind each of its faces' roles.
func tubeStack(ctx context.Context, env topo.Env, steps []prismrecord.Payload, outer, flat []int, bore int) (*topo.Body, map[string]int, error) {
	of := map[string]int{"slab(0).region(0).side(1,0)": bore, provenance.RoleCapStart: flat[0], provenance.RoleCapEnd: flat[len(flat)-1]}
	sp := stackedrecord.Payload{Frame: steps[0].Frame, Xform: steps[0].Xform}
	sides := make([]stackedrecord.Interface, len(steps)-1) // which slab is the wider one
	for k, p := range steps {
		of[fmt.Sprintf("slab(%d).region(0).side(0,0)", k)] = outer[k]
		sp.Slabs = append(sp.Slabs, stackedrecord.Slab{Regions: []momentinput.Profile{p.Profile}, Z0: p.Z0, Z1: p.Z1})
		if k == 0 {
			continue
		}
		lower := radiusOf(steps[k-1]) > radiusOf(p)
		of[stepRole(k-1, lower)] = flat[k]
		if one := make([]momentinput.Profile, 1); lower {
			sides[k-1].LowerExposed = one
		} else {
			sides[k-1].UpperExposed = one
		}
	}
	var err error
	if sp.Interfaces, err = stackedrecord.Derive(ctx, sp.Slabs, sides); err != nil {
		return nil, nil, err
	}
	b, err := stackedrecord.Build(ctx, env, sp, stackedrecord.OwnPlan{})
	return b, of, err
}

// radiusOf is the outer radius of a turned step.
func radiusOf(p prismrecord.Payload) float64 {
	c, _ := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	return c.Radius.Base()
}
