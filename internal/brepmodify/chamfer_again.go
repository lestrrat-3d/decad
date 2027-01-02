package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// capChamferAgain chamfers further whole cap loops of a plain cap-loop chamfer
// (agent-docs/modify-design.md Part R §8.3.4). The result is the one chamfer of
// the receiver prism that names the old loops and the new ones together, so it
// passes that chamfer's gates and reads as it does. matched is false where the
// selection is anything but whole cap loops that no band of cbp holds, or where
// one chamfer cannot state both setbacks; the receiver's own refusal then
// stands.
func capChamferAgain(ctx context.Context, env topo.Env, b *topo.Body, cbp capblend.Payload,
	edges []*topo.Edge, setback capblend.Setback) (*topo.Body, bool, error) {
	if !cbp.PlainChamfer() || len(edges) == 0 {
		return nil, false, nil
	}
	startLoops, endLoops, ok := newCapLoops(CapsOf(b), cbp, edges)
	if !ok {
		return nil, false, nil
	}
	// One chamfer states one setback per cap, and one for a loop on both caps.
	start, end := cbp.Start, cbp.End
	if len(startLoops) > 0 {
		if len(cbp.StartLoops) > 0 && start != setback {
			return nil, false, nil
		}
		start = setback
	}
	if len(endLoops) > 0 {
		if len(cbp.EndLoops) > 0 && end != setback {
			return nil, false, nil
		}
		end = setback
	}
	for li := range cbp.StartLoops {
		startLoops[li] = true
	}
	for li := range cbp.EndLoops {
		endLoops[li] = true
	}
	for li := range startLoops {
		if endLoops[li] && start != end {
			return nil, false, nil
		}
	}
	body, err := capblend.BuildCheckedShortWalls(ctx, env, prismrecord.Payload{Profile: cbp.Profile, Frame: cbp.Frame,
		Xform: cbp.Xform, Z0: cbp.Z0, Z1: cbp.Z1, Z0Delta: cbp.Z0Delta, Z1Delta: cbp.Z1Delta},
		start, end, startLoops, endLoops, cbp.ShortWall)
	if err != nil {
		return nil, true, err
	}
	return body, true, nil
}

// newCapLoops reads edges as whole cap loops of a cap-loop chamfer's body that
// hold no band of cbp, by section loop index. ok is false for any other
// selection.
func newCapLoops(caps PrismCaps, cbp capblend.Payload, edges []*topo.Edge) (start, end map[int]bool, ok bool) {
	selected := make(map[*topo.Edge]bool, len(edges))
	for _, e := range edges {
		selected[e] = true
	}
	start, end = map[int]bool{}, map[int]bool{}
	taken := 0
	for _, c := range []struct {
		face      *topo.Face
		old, into map[int]bool
		isStart   bool
	}{{caps.Start, cbp.StartLoops, start, true}, {caps.End, cbp.EndLoops, end, false}} {
		if c.face == nil {
			return nil, nil, false
		}
		for li, l := range c.face.Loops {
			loop := topobuild.LoopEdges(l)
			n := 0
			for _, e := range loop {
				if selected[e] {
					n++
				}
			}
			if n == 0 {
				continue
			}
			section := caps.SectionLoop(c.isStart, li)
			if n != len(loop) || c.old[section] {
				return nil, nil, false
			}
			c.into[section] = true
			taken += n
		}
	}
	return start, end, taken == len(selected)
}
