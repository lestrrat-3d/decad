package coilshell

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// wallAreas encloses every recorded segment's wall area (Table CM's
// Area row), in rec.Profile.Segments order, each widened by the denoted
// map's defect: a line's closed form over its two ends, an arc's or a
// circle's §11.1 bracket.
//
// The second result holds the arc brackets before widening, zero at each line.
// They depend on the profile, the axis, the pitch and the turns alone, never on
// the placement, so a rebuild of the same record passes them back as arcs
// instead of integrating again. No caller mutates them.
func wallAreas(ctx context.Context, rec Record, arcs []coil.Iv) ([]coil.Iv, []coil.Iv, error) {
	segs := rec.Profile.Segments
	walls := make([]coil.Iv, len(segs))
	if arcs == nil {
		arcs = make([]coil.Iv, len(segs))
	}
	for i, seg := range segs {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		if seg.IsArc() {
			if arcs[i].Lo == nil {
				a, ok, err := coil.ArcArea(ctx, seg, rec.Axis, rec.Pitch, rec.Turns)
				if err != nil {
					return nil, nil, err
				}
				if !ok {
					return nil, nil, fmt.Errorf(`%w: the coil wall of profile loop %d segment %d has no area enclosure`, decaderr.ErrUnsupported, seg.Loop, seg.Index)
				}
				arcs[i] = a
			}
			walls[i] = rec.Stretched(arcs[i])
			continue
		}
		v, w := seg.First, rec.Profile.Segments[rec.Profile.Next(i)].First
		a, ok := coil.SegmentArea(rec.Rho[v], rec.Zeta[v], rec.Rho[w], rec.Zeta[w], rec.Pitch, rec.Turns)
		if !ok {
			return nil, nil, fmt.Errorf(`%w: the coil wall of profile loop %d segment %d has no area enclosure`, decaderr.ErrUnsupported, seg.Loop, seg.Index)
		}
		walls[i] = rec.Stretched(a)
	}
	return walls, arcs, nil
}
