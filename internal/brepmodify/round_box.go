package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Box is a rectangular block stated along a frame's U, V and N axes, with the
// faces a shell removes: Removed[axis][0] is the face at Lo and [1] at Hi.
type Box struct {
	Frame   r3.Frame
	Xform   r3.Transform
	Lo, Hi  [3]float64
	Removed [3][2]bool
}

// RoundBox builds the outward shell of a box with at most one face removed
// (agent-docs/modify-design.md §8). The box is read as the prism along the
// removed face's normal, so every record of one box gives one shell. taken is
// false where the box takes another route.
func RoundBox(ctx context.Context, env topo.Env, box Box, call ShellCall) (*topo.Body, bool, error) {
	axis, count, high := 2, 0, false
	for a := range box.Removed {
		for end, removed := range box.Removed[a] {
			if removed {
				axis, high = a, end == 1
				count++
			}
		}
	}
	if call.Inward || count > 1 {
		return nil, false, nil
	}
	axes := [3]r3.Vec{box.Frame.U(), box.Frame.V(), box.Frame.N()}
	u, v := (axis+1)%3, (axis+2)%3
	frame, err := r3.NewFrame(box.Frame.Origin(), axes[u], axes[v])
	if err != nil {
		return nil, false, err
	}
	corners := []sectionrecord.Point2{
		{U: box.Lo[u], V: box.Lo[v]}, {U: box.Hi[u], V: box.Lo[v]},
		{U: box.Hi[u], V: box.Hi[v]}, {U: box.Lo[u], V: box.Hi[v]},
	}
	var outer sectionrecord.LoopRecord
	for i, start := range corners {
		outer.Segments = append(outer.Segments, sectionrecord.LineSeg{
			Start: start, End: corners[(i+1)%len(corners)], TStart: 0, TEnd: 1,
		})
	}
	in := prismshell.CapShellInput{
		Prism: prismrecord.Payload{
			Profile: momentinput.Profile{Outer: outer}, Frame: frame,
			Z0: box.Lo[axis], Z1: box.Hi[axis], Xform: box.Xform,
		},
		KeptCaps: 2 - count, Sense: -1, Thickness: call.T,
		HeldThickness: call.Tmm, ThicknessDelta: call.TDelta,
	}
	return roundShell(ctx, env, roundShellCall{
		In: in, RemoveStart: count == 1 && !high, RemoveEnd: count == 1 && high, Hooks: call.Hooks,
	})
}

// prismBox reads a prism whose section is a rectangle along the axes of a
// frame that is itself along world axes, as a box.
func prismBox(pp prismrecord.Payload) (Box, bool) {
	if pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 4 {
		return Box{}, false
	}
	for _, axis := range []r3.Vec{pp.Frame.U(), pp.Frame.V()} {
		for _, c := range []float64{axis.X, axis.Y, axis.Z} {
			if c != 0 && c != 1 && c != -1 {
				return Box{}, false
			}
		}
	}
	box := Box{Frame: pp.Frame, Xform: pp.Xform, Lo: [3]float64{0, 0, pp.Z0}, Hi: [3]float64{0, 0, pp.Z1}}
	for i, segment := range pp.Profile.Outer.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok || line.TStart != 0 || line.TEnd != 1 || (line.Start.U != line.End.U) == (line.Start.V != line.End.V) {
			return Box{}, false
		}
		if i == 0 {
			box.Lo[0], box.Hi[0] = line.Start.U, line.Start.U
			box.Lo[1], box.Hi[1] = line.Start.V, line.Start.V
		}
		box.Lo[0], box.Hi[0] = min(box.Lo[0], line.Start.U), max(box.Hi[0], line.Start.U)
		box.Lo[1], box.Hi[1] = min(box.Lo[1], line.Start.V), max(box.Hi[1], line.Start.V)
	}
	// Four axis lines whose ends all lie on the two levels of each axis walk
	// the rectangle.
	for _, segment := range pp.Profile.Outer.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return Box{}, false
		}
		p := line.Start
		if p.U != box.Lo[0] && p.U != box.Hi[0] || p.V != box.Lo[1] && p.V != box.Hi[1] {
			return Box{}, false
		}
	}
	return box, true
}

// roundSideBox is RoundBox for a prism shell that removes one side wall of a
// rectangle, the outer segment side, and no cap.
func roundSideBox(ctx context.Context, env topo.Env, pp prismrecord.Payload, side int, call ShellCall) (*topo.Body, bool, error) {
	box, ok := prismBox(pp)
	if !ok || side < 0 || side >= len(pp.Profile.Outer.Segments) {
		return nil, false, nil
	}
	line, ok := pp.Profile.Outer.Segments[side].(sectionrecord.LineSeg)
	if !ok {
		return nil, false, nil
	}
	if line.Start.U == line.End.U {
		box.Removed[0][boxEnd(line.Start.U == box.Hi[0])] = true
	} else {
		box.Removed[1][boxEnd(line.Start.V == box.Hi[1])] = true
	}
	return RoundBox(ctx, env, box, call)
}

func boxEnd(high bool) int {
	if high {
		return 1
	}
	return 0
}
