package brepmodify

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// mixedCapSelection is a selection of side edges together with whole cap loops of one prism: the side edges, and the
// loops of each cap by index.
type mixedCapSelection struct {
	lateral    []*topo.Edge
	start, end []int
	// wide holds the selected outline corners of interior angle 120 degrees or more, with sin(angle/2).
	wide []wideCorner
}

// wideCorner is one such corner: the recorded corner point and the fraction of the setback its bevel wall takes
// at a cap.
type wideCorner struct {
	at     sectionrecord.Point2
	factor float64
}

// splitMixedCapSelection reads edges as side edges of pp plus complete cap loops. ok is false for any other selection,
// including one that takes only part of a cap loop.
func splitMixedCapSelection(ctx context.Context, pp prismrecord.Payload, caps PrismCaps, edges []*topo.Edge) (mixedCapSelection, bool, error) {
	var out mixedCapSelection
	budget := proofbound.NewWorkBudget(ctx)
	corners, err := offset2d.ProfileCornerLoopsBudget(budget, pp.Profile)
	if err != nil {
		return out, false, err
	}
	rest := map[*topo.Edge]bool{}
	for _, e := range edges {
		li, ci, found, err := modifyselect.MatchCorner(budget, pp, corners, e)
		if err != nil {
			return out, false, err
		}
		if found {
			if li == 0 {
				if c, ok := wideCornerAt(corners[0].Walks, ci); ok {
					out.wide = append(out.wide, c)
				}
			}
			out.lateral = append(out.lateral, e)
			continue
		}
		rest[e] = true
	}
	if len(out.lateral) == 0 || len(rest) == 0 {
		return out, false, nil
	}
	// At an inward turn a cap rim takes a cone, which the two calls here would build as a sharp mitre instead.
	if inward, err := turnsInward(ctx, pp.Profile); err != nil || inward {
		return out, false, err
	}
	for _, c := range []struct {
		face  *topo.Face
		loops *[]int
	}{{caps.Start, &out.start}, {caps.End, &out.end}} {
		if c.face == nil {
			continue
		}
		for li, l := range c.face.Loops {
			all := topobuild.LoopEdges(l)
			taken := 0
			for _, e := range all {
				if rest[e] {
					taken++
				}
			}
			switch taken {
			case 0:
				continue
			case len(all):
				for _, e := range all {
					delete(rest, e)
				}
				*c.loops = append(*c.loops, li)
			default:
				return out, false, nil
			}
		}
	}
	return out, len(rest) == 0, nil
}

// chamferSidesThenCaps chamfers a mixed selection as two calls: the side edges, then every edge the named cap loops
// have on that result, which includes the edges the first chamfer added to them.
func chamferSidesThenCaps(ctx context.Context, env topo.Env, b *topo.Body, call ChamferCall, sel mixedCapSelection) (Result, error) {
	first := call
	first.Edges = sel.lateral
	mid, err := Chamfer(ctx, env, b, first)
	if err != nil {
		return Result{}, err
	}
	caps := CapsOf(mid.Body)
	second := call
	second.Edges = nil
	for _, c := range []struct {
		face  *topo.Face
		loops []int
	}{{caps.Start, sel.start}, {caps.End, sel.end}} {
		for _, li := range c.loops {
			second.Edges = append(second.Edges, topobuild.LoopEdges(c.face.Loops[li])...)
		}
	}
	short, err := shortWalls(ctx, mid.Body, sel.wide, call.D)
	if err != nil {
		return Result{}, err
	}
	if len(short) > 0 {
		second.ShortWall = short
		out, err := Chamfer(ctx, env, mid.Body, second)
		// A refusal keeps the answer the selection has with the whole setback on every wall.
		if err == nil || !errors.Is(err, decaderr.ErrUnsupported) && !errors.Is(err, decaderr.ErrDegenerate) {
			return out, err
		}
		second.ShortWall = nil
	}
	return Chamfer(ctx, env, mid.Body, second)
}

// wideCornerAt reads the corner at the start of walks[ci]. ok is false unless both walls are straight and the interior
// angle is at least 120 degrees, that is the outline turns by at most 60.
func wideCornerAt(walks []survey2d.SideWalk, ci int) (wideCorner, bool) {
	n := len(walks)
	a, b := walks[(ci+n-1)%n], walks[ci]
	if !a.IsLine() || !b.IsLine() {
		return wideCorner{}, false
	}
	cos := (a.TanOutU*b.TanInU + a.TanOutV*b.TanInV) /
		(math.Hypot(a.TanOutU, a.TanOutV) * math.Hypot(b.TanInU, b.TanInV))
	// The slack admits a regular hexagon drawn through rounded points.
	if !(cos >= 0.5-1e-9) {
		return wideCorner{}, false
	}
	return wideCorner{at: sectionrecord.Point2{U: b.StartU, V: b.StartV}, factor: math.Sqrt((1 + math.Min(cos, 1)) / 2)}, true
}

// shortWalls maps the bevel wall the side chamfer of setback d left at each wide corner of body's outline to that
// corner's factor. A bevel wall is the one whose two ends both lie within d of the corner.
func shortWalls(ctx context.Context, body *topo.Body, wide []wideCorner, d float64) (map[sectionrecord.Point2]float64, error) {
	pp, ok := body.Payload.(prismrecord.Payload)
	if !ok || len(wide) == 0 {
		return map[sectionrecord.Point2]float64{}, nil
	}
	loops, err := offset2d.ProfileCornerLoopsBudget(proofbound.NewWorkBudget(ctx), pp.Profile)
	if err != nil {
		return nil, err
	}
	out := map[sectionrecord.Point2]float64{}
	reach := d * (1 + 1e-9)
	for _, c := range wide {
		for _, w := range loops[0].Walks {
			if w.IsLine() && math.Hypot(w.StartU-c.at.U, w.StartV-c.at.V) <= reach &&
				math.Hypot(w.EndU-c.at.U, w.EndV-c.at.V) <= reach {
				out[sectionrecord.Point2{U: w.StartU, V: w.StartV}] = c.factor
			}
		}
	}
	return out, nil
}

// turnsInward reports a corner of profile at which the material turns away from itself: a walk that turns right, since
// the material lies on the left of every loop's walk.
func turnsInward(ctx context.Context, profile momentinput.Profile) (bool, error) {
	loops, err := offset2d.ProfileCornerLoopsBudget(proofbound.NewWorkBudget(ctx), profile)
	if err != nil {
		return false, err
	}
	for _, loop := range loops {
		n := len(loop.Walks)
		for i, b := range loop.Walks {
			a := loop.Walks[(i+n-1)%n]
			cross := a.TanOutU*b.TanInV - a.TanOutV*b.TanInU
			if cross < -1e-9*math.Hypot(a.TanOutU, a.TanOutV)*math.Hypot(b.TanInU, b.TanInV) {
				return true, nil
			}
		}
	}
	return false, nil
}
