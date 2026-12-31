package classbgeom

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file is the class-B Intersect of two perpendicular prisms that each cut
// the other's faces (agent-docs/prism-boolean-design.md Part G §3, "Intersect
// by the crossing reach"): the crossing reach's scenes, with each operand's part
// inside the other kept.

// tryCrossingIntersect attempts that build on an admitted pair. Every miss is
// silent, and so is a refusal of the build: the mesh path takes the pair, as it
// did before this reach. Only cancellation is an error.
func tryCrossingIntersect(ctx context.Context, x prismrecord.Payload, cp Pair) (breprecord.Payload, bool, error) {
	b, ok, err := newCBBuild(ctx, x, cp)
	if err != nil || !ok {
		return breprecord.Payload{}, false, ctx.Err()
	}
	b.intersect = true
	b.vertices.Tangent = true
	bp, err := b.run(ctx)
	if err != nil {
		return breprecord.Payload{}, false, ctx.Err()
	}
	return bp, true, nil
}

// faceTrace is one section trace in a face's plane.
type faceTrace struct {
	chords []TraceChord[cbCarrier]
	line   sectionrecord.LineSeg
}

// sectionFrame is the frame operand op's section is stated in.
func (b *cbBuild) sectionFrame(op int) CrossingFrame {
	frame := b.fX
	if op == cbY {
		frame = b.fG
	}
	return CrossingFrame{Frame: frame.frame, Axis: frame.axis, Sign: frame.sign}
}

// faceTrace is the trace of face f's carrier through operand op's section.
func (b *cbBuild) faceTrace(ctx context.Context, op int, f cbCarrier,
	geometry func(cbCarrier) (int, float64)) (faceTrace, error) {
	p := b.x
	if op == cbY {
		p = b.cp.y
	}
	chords, line, err := sectionTrace(ctx, op, f, p.Profile.Outer.Segments, b.sectionFrame(op),
		cbCarrierOf, geometry, errCBMiss)
	return faceTrace{chords: chords, line: line}, err
}

// traceAhead asks for every section trace the face builders will use, before
// any face is built, and misses on a trace of more than one chord
// (ChordRectangles). A pair this reach cannot take then costs its traces alone.
// The builders take the traces from here, so a pair it can take pays nothing.
func (b *cbBuild) traceAhead(ctx context.Context, geometry func(cbCarrier) (int, float64)) error {
	b.traces = map[cbCarrier]faceTrace{}
	sections := [2][]sectionrecord.CurveSegment{b.x.Profile.Outer.Segments, b.cp.y.Profile.Outer.Segments}
	// The section with more edges is the likelier to give a trace two chords,
	// so the faces that slice it, the other operand's, are traced first.
	order := [2]int{0, 1}
	if len(sections[0]) > len(sections[1]) {
		order = [2]int{1, 0}
	}
	for _, op := range order {
		segments := sections[op]
		faces := []cbCarrier{cbCarrierOf(op, -1), cbCarrierOf(op, -2)}
		for i, seg := range segments {
			f := cbCarrierOf(op, i)
			if _, ok := seg.(sectionrecord.LineSeg); !ok {
				continue
			}
			if axis, _ := geometry(f); axis == b.e() {
				faces = append(faces, f)
			}
		}
		for _, f := range faces {
			t, err := b.faceTrace(ctx, 1-op, f, geometry)
			if err != nil {
				return err
			}
			if len(t.chords) > 1 {
				return errCBMiss
			}
			b.traces[f] = t
		}
	}
	return nil
}
