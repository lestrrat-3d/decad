package classbgeom

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file is class B's Cut and Union of a brep body with blended loops
// (agent-docs/prism-boolean-design.md Part G §3 "Cut and Union of a body with
// blended loops"). The record's bands stay, so every face keeps its place in the record.

// wholeLoopBands reports whether every band of p blends one whole loop alone:
// no partial band, no loop network and no displaced rim, whose bands name more
// of the record than a face and a loop of it.
func wholeLoopBands(p breprecord.Payload) bool {
	return !p.InsetRim && !p.HasNetwork() && !slices.ContainsFunc(p.LoopBands, func(b breprecord.LoopBand) bool {
		return b.Selected != nil || len(b.Terminals) != 0 || len(b.Restore) != 0
	})
}

// bandsClear reports whether the tool meets none of the target's bands. A
// band's plan, read along its face's normal, is the strip between the loop's
// recorded outline and its contour on the face, and the face's region ends at
// the contour. So a tool whose section the face's region holds is clear of the
// band, and each reach proves that of every face its tube meets. The band of
// any other face must have its box strictly apart from the tube: its outline
// between the face's level and the side level, grown by the setback. A face the
// tool clears by its circle has bands to clear the same way (clearOfBand).
func bandsClear(cp Pair) (bool, error) {
	if len(cp.x.LoopBands) == 0 {
		return true, nil
	}
	tube, err := cp.tool.tube()
	if err != nil {
		return false, err
	}
	for _, b := range cp.x.LoopBands {
		f, record := cp.x.Faces[b.Face], cp.faces[b.Face]
		face, err := record.near()
		if err != nil {
			return false, err
		}
		if record.Axis[2] == cp.d() && !face.Apart(tube) {
			apart, err := cp.tool.clearOf(record)
			if err != nil {
				return false, err
			}
			// A displaced target's reaches read every face its tube meets,
			// by box alone.
			if !apart || cp.margin > 0 {
				continue
			}
			// The tube misses the face, so no reach reads it. A band between two
			// circles is clear of a tool on one side of both.
			if apart, err = cp.tool.clearOfBand(record, b); err != nil {
				return false, err
			}
			if apart {
				continue
			}
		}
		side, sideDelta := b.SideLevel(f)
		if b.Loop < 0 || b.Loop >= len(record.loops()) {
			return false, nil
		}
		// Every strip of the band lies between the outline and the contour. At a sharp
		// corner of a hole between slanted lines the contour reaches further than the setback.
		outlines := slices.Concat(b.Orig.Segments, record.loops()[b.Loop].Segments)
		box, err := FaceBox(outlines, min(f.Z0, side), max(f.Z0, side), sideDelta, sideDelta, record.Axis, record.Sign)
		if err != nil {
			return false, err
		}
		grow := new(big.Rat).Add(proofarith.FloatRat(b.Setback.Dc), proofarith.FloatRat(b.RadiusDelta()))
		if !box.Widened(grow.Add(grow, proofarith.FloatRat(cp.margin))).Apart(tube) {
			return false, nil
		}
	}
	return true, nil
}

// holedFaces is the target's faces with the tool's section as a hole of each
// slab. A target without bands lists its untouched faces and then the slabs,
// restated in g. One with bands keeps every face at its index: a planar slab
// takes the hole as its last, in its own frame, and a straight wall is restated.
func (cp Pair) holedFaces(ctx context.Context, budget *proofbound.WorkBudget, slabs []SlabFace) ([]breprecord.Face, error) {
	restated := func(s SlabFace) breprecord.Face {
		return breprecord.Face{Frame: cp.g, Region: &s.Region, Outward: s.Outward, Sweep: s.Sweep,
			Z0: s.Level, Z1: s.Level, Z0Delta: s.LevelDelta, Z1Delta: s.LevelDelta, Denoted: s.Denoted, Delta: s.Delta}
	}
	if len(cp.x.LoopBands) == 0 {
		var out []breprecord.Face
		for fi, f := range cp.x.Faces {
			if !slices.ContainsFunc(slabs, func(s SlabFace) bool { return s.Face == fi }) {
				out = append(out, f)
			}
		}
		for _, s := range slabs {
			out = append(out, restated(s))
		}
		return out, nil
	}
	out := slices.Clone(cp.x.Faces)
	for _, s := range slabs {
		f := &out[s.Face]
		if !f.Planar() {
			*f = restated(s)
			continue
		}
		e := cp.embeds[s.Face]
		own, err := RestateSlabFace(budget, SlabFaceInput{Region: &cp.y.Profile},
			brepgeom.Embed{Axis: cp.axis, Sign: cp.sign}, e.Axis, e.Sign, Slab{})
		if err != nil {
			return nil, err
		}
		hole, err := offset2d.ReverseLoopRecordContext(ctx, own.Region.Outer)
		if err != nil {
			return nil, err
		}
		f.Region = &momentinput.Profile{Outer: f.Region.Outer, Holes: append(slices.Clip(f.Region.Holes), hole)}
	}
	return out, nil
}
