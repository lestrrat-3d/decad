package capblend

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/capcontour"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/units"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// This file builds a chamfer band along part of a loop (agent-docs/modify-design.md Part G §4.3a): one strip per
// selected walk, a Plane over a line and a Cone over an arc, that join at exact tangent corners. It is BuildBand's wall
// pass for a chain with two free ends, over edges the caller has already built.

// OpenBand is the chain BuildOpenBand closes. Every slice has one entry per walk of the loop.
type OpenBand struct {
	Walks    []survey2d.SideWalk
	Selected []bool
	// Joins holds corner k, at walk k's start, with the cap contour's own recorded foot in M.
	Joins []offset2d.Join
	// Side and Cap are a selected walk's edges at the side level and on the face. Cap is nil where the contour is the
	// pole of an arc whose radius is the setback, and Pole is that arc's vertex.
	Side, Cap []*topo.Edge
	Pole      []*topo.Vertex
	// Terminal returns the end face's edge between the two vertices of a free end, nil where there is none.
	Terminal func(capV, sideV *topo.Vertex) *topo.Edge
	Delta    float64
}

// capEnds is selected walk i's two vertices on the face.
func (in OpenBand) capEnds(i int) (*topo.Vertex, *topo.Vertex) {
	if in.Cap[i] == nil {
		return in.Pole[i], in.Pole[i]
	}
	return in.Cap[i].Start, in.Cap[i].End
}

// BuildOpenBand builds the strips of in between F's level capZ and the side level. cbp is F's view as BuildBand takes
// it, and matSign points from F into the material. Two strips that meet share one slant edge, whose ends are the one
// recorded corner and the one recorded foot, so neither reads a point of its own there; each strip's area, normal and
// flux then charge in.Delta, the contour's distance from the true offset, and the side level's rounding.
func BuildOpenBand(ctx context.Context, env topo.Env, body *topo.Body, cbp Payload, capZ, matSign float64, in OpenBand) (BandResult, error) {
	pl := cbp.PrismLike(0, 0)
	setback := cbp.SetbackAt(matSign)
	sideZ := capZ + matSign*setback.Ds
	levelDelta := capband.BandLevelDelta(capZ, matSign, setback.Ds, setback.DsDelta)
	capDelta := cbp.CapBandLevel(capZ, matSign).Bound
	capLevelDelta := proofbound.AbsSumUpper(in.Delta, capDelta)
	budget := proofbound.NewWorkBudget(ctx)
	n := len(in.Walks)
	refuse := func(why string) error {
		return fmt.Errorf(`%w: a chamfer along part of a loop %s`, decaderr.ErrUnsupported, why)
	}

	// slants[k] is corner k's edge between the two levels, held its arithmetic length bound.
	slants, held := make([]*topo.Edge, n), make([]float64, n)
	for k := range n {
		prev := (k + n - 1) % n
		if !in.Selected[prev] && !in.Selected[k] {
			continue
		}
		var capV, sideV *topo.Vertex
		if in.Selected[k] {
			capV, _ = in.capEnds(k)
			sideV = in.Side[k].Start
		} else {
			_, capV = in.capEnds(prev)
			sideV = in.Side[prev].End
		}
		if in.Selected[prev] != in.Selected[k] {
			if slants[k] = in.Terminal(capV, sideV); slants[k] == nil {
				return BandResult{}, refuse(`has a free end without an edge on its end face`)
			}
			held[k] = slants[k].LengthBound
			continue
		}
		if _, end := in.capEnds(prev); end != capV || in.Side[prev].End != sideV {
			return BandResult{}, refuse(`has two strips that do not meet at one corner`)
		}
		j := in.Joins[k]
		var err error
		if slants[k], held[k], err = SlantEdge(env.Alloc, budget, j.M, capV, sideV, j.VertU, j.VertV, capZ, sideZ,
			capLevelDelta, levelDelta, survey2d.SideWalk{}, survey2d.SideWalk{}, Setback{}, true); err != nil {
			return BandResult{}, err
		}
	}

	out := BandResult{Delta: in.Delta}
	for i, on := range in.Selected {
		if !on {
			continue
		}
		next := (i + 1) % n
		s := openStrip{walk: in.Walks[i], start: in.Joins[i].M, end: in.Joins[next].M,
			side: in.Side[i], cap: in.Cap[i], pole: in.Pole[i], lead: slants[i], trail: slants[next],
			sideZ: sideZ, capZ: capZ, matSign: matSign, levelDelta: levelDelta, capDelta: capDelta, delta: in.Delta,
			setback: setback}
		s.slantUpper = math.Max(proofbound.AbsSumUpper(s.lead.Length, held[i]), proofbound.AbsSumUpper(s.trail.Length, held[next]))
		face, g, err := s.build(env, body, pl, len(out.Patches))
		if err != nil {
			return BandResult{}, err
		}
		if g.Circular && s.cap != nil {
			if err := capband.SetPatchLocusSpans(budget, &g, in.Walks, in.Joins, i, setback.Dc, setback.DcDelta, false, nil); err != nil {
				return BandResult{}, err
			}
		}
		out.Patches, out.Geom = append(out.Patches, face), append(out.Geom, g)
	}

	lengths := make([]float64, n)
	for k, e := range slants {
		if e != nil {
			lengths[k] = e.Length
		}
	}
	closure, ok := capband.ClosureOf(in.Walks, capband.ContourJoins(in.Joins), lengths, lengths, held, held)
	if !ok {
		return BandResult{}, capband.ErrHeldUnbounded
	}
	out.Closure = closure
	return out, nil
}

// openStrip is one strip of an OpenBand: its walk, its two feet on the face, and the edges around it.
type openStrip struct {
	walk            survey2d.SideWalk
	start, end      sectionrecord.Point2
	side, cap       *topo.Edge
	pole            *topo.Vertex
	lead, trail     *topo.Edge
	sideZ, capZ     float64
	matSign         float64
	levelDelta      float64
	capDelta, delta float64
	slantUpper      float64
	setback         Setback
}

// build makes the strip's face and its geometry. An arc keeps its material inside the circle, so its walk turns
// counter-clockwise and its windows already increase.
func (s openStrip) build(env topo.Env, body *topo.Body, pl prismrecord.Payload, index int) (*topo.Face, capband.Patch, error) {
	w := s.walk
	g := capband.Patch{SideZ: s.sideZ, CapZ: s.capZ, LevelDelta: s.levelDelta}
	capA, capB, chordUpper := s.pole, s.pole, 0.0
	if s.cap != nil {
		capA, capB = s.cap.Start, s.cap.End
		chordUpper = proofbound.AbsSumUpper(s.cap.Length, s.cap.LengthBound)
	}
	g.ContourAllow = proofbound.BandPatchAreaAllow(s.delta, chordUpper, s.slantUpper)
	var surf surfacegeom.Surface
	sample := pl.Point(w.StartU, w.StartV, s.sideZ)
	refU, refV := w.TanInV, -w.TanInU
	if w.IsCircular() {
		refU, refV = math.Cos(w.Th0), math.Sin(w.Th0)
		sample = pl.Point(w.CU+w.Radius*refU, w.CV+w.Radius*refV, s.sideZ)
		if err := s.arcPatch(&g); err != nil {
			return nil, capband.Patch{}, err
		}
		if s.cap != nil {
			surf = coneSurface(pl, w.CU, w.CV, w.Radius, g.CapRadius, s.sideZ, s.capZ)
		} else {
			// The cone ends in its tip on the face, at the arc's recorded centre.
			surf = surfacegeom.Cone{Origin: pl.Point(w.CU, w.CV, s.capZ), Axis: pl.Dir(0, 0, s.matSign),
				Radius: units.Millimeters(0), HalfAngle: units.Radians(math.Atan2(w.Radius, math.Abs(s.capZ-s.sideZ)))}
		}
	} else {
		if s.cap == nil {
			return nil, capband.Patch{}, fmt.Errorf(`%w: a chamfer's straight strip has no edge on its face`, decaderr.ErrUnsupported)
		}
		plane, err := PlaneFromThree(s.side.Start.Position, s.side.End.Position, capB.Position)
		if err != nil {
			return nil, capband.Patch{}, err
		}
		surf = plane
		g.SideA, g.SideB = sectionrecord.Point2{U: w.StartU, V: w.StartV}, sectionrecord.Point2{U: w.EndU, V: w.EndV}
		g.CapA, g.CapB = s.start, s.end
	}

	coedges := []topo.CoEdge{{Edge: s.side, Forward: true}, {Edge: s.trail, Forward: s.trail.Start == s.side.End}}
	if s.cap != nil {
		coedges = append(coedges, topo.CoEdge{Edge: s.cap, Forward: false})
	}
	coedges = append(coedges, topo.CoEdge{Edge: s.lead, Forward: s.lead.Start == capA})
	if !joinsEnds(s.lead, capA, s.side.Start) || !joinsEnds(s.trail, capB, s.side.End) {
		return nil, capband.Patch{}, fmt.Errorf(`%w: chamfer strip %d does not close on its contours`, decaderr.ErrUnsupported, index)
	}
	face := topobuild.NewFace(env.Alloc, topo.Face{Surface: surf, Body: body,
		Origins: []provenance.Ref{{Producer: env.Ref}},
		Loops:   []*topo.Loop{topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: coedges})}})
	if err := FixPatchOrientation(face, pl, sample, refU, refV, -s.matSign); err != nil {
		return nil, capband.Patch{}, err
	}
	for _, ce := range coedges {
		ce.Edge.Faces = append(ce.Edge.Faces, face)
		// The two contour edges keep the walked sense they came with (root topology.go's Edge.IsConvex): a
		// hole's rim stays concave.
		if ce.Edge != s.side && ce.Edge != s.cap {
			ce.Edge.Convex = true
		}
	}
	built := capband.PatchBuilt{SideDir: directrixFromEdge(s.side, s.side.Start, s.side.End)}
	if s.cap != nil {
		built.CapDir = directrixFromEdge(s.cap, capA, capB)
	} else {
		built.CapDir = capband.DirectrixRef{Center: s.pole.Position}
		for range built.SideDir.Ends {
			built.CapDir.Ends = append(built.CapDir.Ends, s.pole.Position)
		}
	}
	setPatchReadings(face, g, built, s.delta, s.capDelta)
	return face, g, nil
}

// arcPatch fills the cone's half of g: the side arc's window and radius, and the concentric arc on the face, or the
// tip where the setback is the arc's own radius.
func (s openStrip) arcPatch(g *capband.Patch) error {
	w := s.walk
	g.Circular, g.SweepCCW = true, true
	g.CU, g.CV, g.SideRadius = w.CU, w.CV, w.Radius
	g.Th0, g.Th1 = w.Th0, w.Th1
	side0, side1 := sectionrecord.Point2{U: w.StartU, V: w.StartV}, sectionrecord.Point2{U: w.EndU, V: w.EndV}
	if s.cap == nil {
		// Every ruling ends in the tip, so the window there is the side arc's own.
		g.CapTh0, g.CapTh1 = w.Th0, w.Th1
		a0, ok0 := capband.AngleAllow(w.CU, w.CV, side0, proofbound.WalkEndBoundAllow(w.StartBound), w.Th0)
		a1, ok1 := capband.AngleAllow(w.CU, w.CV, side1, proofbound.WalkEndBoundAllow(w.EndBound), w.Th1)
		if !ok0 || !ok1 {
			return capband.ErrHeldUnbounded
		}
		g.Held = capband.HeldAllow{Th0: a0, Th1: a1, CapTh0: a0, CapTh1: a1, SideRadius: w.RadiusBound}
		g.CapThAllow = proofbound.AbsSumUpper(a0, a1, proofarith.AddRoundError(w.Th1, -w.Th0, w.Th1-w.Th0))
		return nil
	}
	radius, err := capband.WallRadius(w, s.setback.Dc, offset2d.ShellTol)
	if err != nil {
		return err
	}
	var wraps int
	g.CapRadius = radius
	g.CapTh0, g.CapTh1, wraps = capband.WallSweep(w.CU, w.CV, s.start, s.end, w.Th1-w.Th0)
	g.CapThAllow = capcontour.CapSweepAllow(w.CU, w.CV, radius, s.start, s.end, g.CapTh1-g.CapTh0, wraps, s.delta)
	g.CapA, g.CapB = s.start, s.end
	if g.Held, err = capband.WallHeldAllow(w, radius, s.start, s.end, g.CapTh0, g.CapTh1); err != nil {
		return err
	}
	return capband.SetPatchSkews(g, side0, side1, s.start, s.end)
}

func joinsEnds(e *topo.Edge, a, b *topo.Vertex) bool {
	return e.Start == a && e.End == b || e.Start == b && e.End == a
}
