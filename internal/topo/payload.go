package topo

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/r3"
)

// Env is what a builder needs from its caller: the document node it mints
// level and curve identities through and that owns the result, the producer
// the result's roles are minted under, and the allocator every node of the
// result comes from. Ref is not always Doc.NextProducer: a motion check
// builds under a transient producer, and a pattern builds a span of producers
// before it commits (agent-docs/evaluator-design.md §8).
type Env struct {
	Doc   *Document
	Ref   provenance.Producer
	Alloc Alloc
}

// Payload is the evaluator's own record of how a body was built: what
// Transform and Copy re-evaluate under a composed motion. Each payload carries
// its accumulated rigid placement and rebuilds the same record under a new one
// (agent-docs/evaluator-design.md §8).
type Payload interface {
	// Transform is the accumulated rigid placement.
	Transform() r3.Transform
	// Placed re-evaluates the same record under the composed motion, checking
	// ctx during any long rebuild. It never commits: the caller maps the
	// result to its handle and commits it.
	Placed(ctx context.Context, env Env, composed r3.Transform) (*Body, error)
}

// SimpleProver is implemented by a payload whose recorded body can already
// prove its own boundary does not self-intersect — Table V's leg 4
// (agent-docs/surface-design.md). A payload that does not implement it, and a nil
// payload, prove nothing. The two callers are the sheet-boundary audit, which
// asks it of a body's own payload, and Rule S and Rule P, which ask it of an
// operand's SOURCE payload before folding its faces into a curved-solid
// reading; asking through ProvesSimple keeps them from ever answering it two
// different ways. Payloads are stored by value in Body.Payload; a pointer
// payload is outside the contract, as for Transform and Placed. Admission is sound only in the proving direction: a method
// returns true only on an argument by construction (sketch's simple closed
// region, a build-time crossing audit, a full-turn axis argument), never on a
// residual, and every case it cannot decide answers false.
type SimpleProver interface {
	// ProvesSimple reports whether the payload's body proves leg 4, checking
	// ctx during any long reading.
	ProvesSimple(ctx context.Context) bool
}

// ProvesSimple reports whether p proves its own boundary simple: false for a
// nil payload and for one that does not implement SimpleProver.
func ProvesSimple(ctx context.Context, p Payload) bool {
	sp, ok := p.(SimpleProver)
	return ok && sp.ProvesSimple(ctx)
}

// SheetWalker is implemented by a payload whose builder fixes which way the loops of
// its sheet run: every face is walked along its recorded curve as in the unplaced
// body, and states the mirrored outward normal under a reflection. The mirror turns
// a walk's sense over and the builder does not turn it back, so every loop of a
// reflected sheet runs against its face's normal.
type SheetWalker interface {
	// SheetRunsAgainst reports whether the record's placement reflects such a sheet. It
	// reads no geometry, and false makes no claim.
	SheetRunsAgainst() bool
}

// RunsAgainst reports whether b is a mirrored sheet whose loops all run against their
// faces' normals. An operation that copies its faces runs them back
// (agent-docs/surface-design.md §6.7).
func RunsAgainst(b *Body) bool {
	if b == nil || b.Solid {
		return false
	}
	w, ok := b.ReadPayload().(SheetWalker)
	return ok && w.SheetRunsAgainst()
}

// SheetWalks holds RunsAgainst of the bodies one operation has asked for, so that a
// question per face or per edge reads each body's record once.
type SheetWalks map[*Body]bool

// Against is RunsAgainst of b.
func (w SheetWalks) Against(b *Body) bool {
	against, known := w[b]
	if !known {
		against = RunsAgainst(b)
		w[b] = against
	}
	return against
}
