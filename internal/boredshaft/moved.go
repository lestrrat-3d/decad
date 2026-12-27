package boredshaft

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file places a record under a further motion (agent-docs/bored-shaft-design.md,
// "Copies and placements"). The operands keep their frames, sections and levels, and all of them take one shared
// placement, so the moved record denotes exactly the image of the local solid: no operand is rounded against another.
// Rebuild proves the class again from the moved prisms. A record under no motion keeps its measured cuts. A moved record
// denotes its solid under the held placement, however that was composed (agent-docs/interference-design.md §3.2).

// Rebuild builds the body of rec as a placement or a copy of it. motion follows the record's own placement. ok is false
// for a record of another package, for a reflection and where the moved record is not proven to stay in the class. A
// mirrored prism would state other circles than its source, so no exact map would carry a point of one to the other.
func Rebuild(ctx context.Context, env topo.Env, rec topo.Payload, motion r3.Transform) (*topo.Body, bool) {
	if motion.IsReflection() {
		return nil, false
	}
	m := mover{ctx: ctx, env: env, motion: motion, still: motion == r3.Identity()}
	if !m.still && !m.share(rec) {
		return nil, false
	}
	var body *topo.Body
	var err error
	switch p := rec.(type) {
	case Payload:
		if p, ok := m.payload(p); ok {
			body, err = Build(ctx, env, p)
		}
	case Drilled:
		if p, ok := m.payload(p.Payload); ok {
			body, err = Build(ctx, env, p)
		}
	case Bars:
		if p, ok := m.bars(p); ok {
			body, err = BuildBars(ctx, env, p)
		}
	case Pipe:
		if p, ok := m.pipe(p); ok {
			body, err = BuildPipe(ctx, env, p)
		}
	case Holes:
		if p, ok := m.holes(p); ok {
			body, err = BuildHole(ctx, env, p)
		}
	}
	return body, err == nil && body != nil
}

type mover struct {
	ctx    context.Context //nolint:containedctx // one call's own
	env    topo.Env
	motion r3.Transform
	still  bool
	// from is the placement the operands share before the motion, and to the one they share after it.
	from, to r3.Transform
}

// share reads the placement every operand is written under before the motion, the shaft's, and composes the motion
// with it once.
func (m *mover) share(rec topo.Payload) bool {
	switch p := rec.(type) {
	case Payload:
		m.from = p.Shaft.Xform
	case Drilled:
		m.from = p.Shaft.Xform
	case Bars:
		m.from = p.Shaft.Xform
	case Pipe:
		m.from = p.Outer.Shaft.Xform
	case Holes:
		m.from = p.Target.Xform
	default:
		return false
	}
	to, err := m.from.Then(m.motion)
	if err != nil {
		return false
	}
	m.to = to
	return true
}

// Piped reports that rec is the record of a pipe with bores through its wall, one wall or both.
func Piped(rec topo.Payload) bool {
	switch p := rec.(type) {
	case Payload:
		return p.tube != nil
	case Drilled:
		return true
	}
	return false
}

// ExactImage reports that motion carries the solid rec denotes onto the solid its moved record denotes, exactly: the one
// placement the moved operands take is the shaft's followed by motion with no rounding.
func ExactImage(rec topo.Payload, motion r3.Transform) bool {
	m := mover{motion: motion}
	if !m.share(rec) {
		return false
	}
	step, from, to := motion.Basis(), m.from.Basis(), m.to.Basis()
	columns := [...]struct{ from, to r3.Vec }{
		{from.EX, to.EX}, {from.EY, to.EY}, {from.EZ, to.EZ}, {m.from.Translation(), m.to.Translation()},
	}
	for i, c := range columns {
		for k, held := range [3]float64{c.to.X, c.to.Y, c.to.Z} {
			sum := new(big.Rat)
			for j, axis := range [3]r3.Vec{step.EX, step.EY, step.EZ} {
				a := proof.FloatRat([3]float64{axis.X, axis.Y, axis.Z}[k])
				x := proof.FloatRat([3]float64{c.from.X, c.from.Y, c.from.Z}[j])
				if a == nil || x == nil {
					return false
				}
				sum.Add(sum, new(big.Rat).Mul(a, x))
			}
			// The last column is the translation, which the motion's own translation follows.
			if i == 3 {
				shift := motion.Translation()
				t := proof.FloatRat([3]float64{shift.X, shift.Y, shift.Z}[k])
				if t == nil {
					return false
				}
				sum.Add(sum, t)
			}
			if want := proof.FloatRat(held); want == nil || sum.Cmp(want) != 0 {
				return false
			}
		}
	}
	return true
}

// pipe moves a pipe. Its bores end on the flat ends of its bars; one shared placement carries both, so the openings
// stay the proven ones.
func (m mover) pipe(p Pipe) (Pipe, bool) {
	outer, okOuter := m.bars(p.Outer)
	inner, okInner := m.bars(p.Inner)
	if !okOuter || !okInner {
		return Pipe{}, false
	}
	return Pipe{Outer: outer, Inner: inner, Rings: p.Rings}, true
}

func (m mover) bars(p Bars) (Bars, bool) {
	moved, ok := m.payload(p.Payload)
	return Bars{Payload: moved, Common: p.Common}, ok
}

// holes moves a prism and the bores across its holes, and reads the moved prism's faces, which are stated in the world.
func (m mover) holes(p Holes) (Holes, bool) {
	if m.still {
		return p, true
	}
	var ok bool
	if p.Target, ok = m.prism(p.Target); !ok {
		return Holes{}, false
	}
	p.Crossings = append([]Crossing(nil), p.Crossings...)
	for i := range p.Crossings {
		tool := &p.Crossings[i].Tool
		if tool.Prism, ok = m.prism(tool.Prism); !ok {
			return Holes{}, false
		}
		built, err := prismrecord.Build(m.ctx, m.env, tool.Prism, freeform.NewFreeformWork())
		if err != nil {
			return Holes{}, false
		}
		read, ok := toolOf(built)
		if !ok {
			return Holes{}, false
		}
		tool.Surface, tool.Normal = read.Surface, read.Normal
	}
	target, err := p.Target.Placed(m.ctx, m.env, p.Target.Xform)
	if err != nil {
		return Holes{}, false
	}
	faces := topobuild.Faces(target)
	if len(faces) != len(p.faces) {
		return Holes{}, false
	}
	p.faces = append([]hostFace(nil), p.faces...)
	for i, f := range faces {
		p.faces[i].surface = f.Surface
	}
	return p, true
}

// prism places pp under the shared placement. A prism written under another one is first restated under it, exactly
// (revolveseat.PrismUnder); ok is false where that takes a rounding.
func (m mover) prism(pp prismrecord.Payload) (prismrecord.Payload, bool) {
	if pp.Xform != m.from {
		restated, ok := revolveseat.PrismUnder(pp, m.from)
		if !ok {
			return pp, false
		}
		pp = restated
	}
	pp.Xform = m.to
	return pp, true
}

func (m mover) payload(p Payload) (Payload, bool) {
	if m.still {
		return p, true
	}
	if p.host != nil {
		return Payload{}, false // the mesh of such a bore reads the turned solid where it was built
	}
	// p.proven and p.inner stay: they enclose what each bore takes in the shaft's own coordinates, and the moved
	// record denotes the image of that same local solid.
	var ok bool
	if p.Shaft, ok = m.prism(p.Shaft); !ok {
		return Payload{}, false
	}
	tools := append([]Tool(nil), p.Tools...)
	for i := range tools {
		if tools[i].Prism, ok = m.prism(tools[i].Prism); !ok {
			return Payload{}, false
		}
		// The wall's cylinder and normal record are stated in the world, so the moved prism states them anew.
		built, err := prismrecord.Build(m.ctx, m.env, tools[i].Prism, freeform.NewFreeformWork())
		if err != nil {
			return Payload{}, false
		}
		read, ok := toolOf(built)
		if !ok {
			return Payload{}, false
		}
		tools[i].Surface, tools[i].Normal = read.Surface, read.Normal
	}
	p.Tools = tools
	if p.tube != nil {
		record, ok := m.prism(p.tube.record)
		if !ok {
			return Payload{}, false
		}
		p.tube = &tube{record: record, radius: p.tube.radius}
	}
	return p, true
}
