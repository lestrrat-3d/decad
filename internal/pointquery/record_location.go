package pointquery

import (
	"context"
	"errors"
	"math/big"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/cavityrecord"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/slantprism"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// reading is a record read once for every later point query. Nothing writes to it after it is made. locate classifies the
// world point p against the solid the record denotes. decided is false for a point it leaves open.
type reading interface {
	locate(budget *proofbound.WorkBudget, p *queryPoint) (at Location, decided bool, err error)
}

// unread is the reading of a record no exact route reads.
type unread struct{}

func (unread) locate(*proofbound.WorkBudget, *queryPoint) (Location, bool, error) {
	return Undecided, false, nil
}

// LocateRecord classifies the world point p against the solid n's own analytic
// record denotes: a straight prism
// (agent-docs/point-containment-design.md §7), a stacked prism or a
// stack BRep (§9), a full solid Revolve (§10) and either one with turned holes and bosses. Every other payload, and
// every record or point those routes leave open, reports decided false; the
// caller then classifies against the verified mesh (§2). The first call keeps its reading of the
// record on n (§7.5). p must be finite.
func LocateRecord(ctx context.Context, p r3.Vec, n *topo.Body) (Location, bool, error) {
	if err := ctx.Err(); err != nil {
		return Undecided, false, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	kept, err := keptReading(ctx, budget, n)
	if err != nil {
		return Undecided, false, err
	}
	return kept.locate(budget, pointAt(p))
}

// keptRecord is what a body keeps for point queries: the reading of its record, and once it was asked for the map to the
// body it was moved from.
type keptRecord struct {
	reading
	motion atomic.Pointer[keptMotion]
}

// keptReading is n's reading, made and kept at the first call.
func keptReading(ctx context.Context, budget *proofbound.WorkBudget, n *topo.Body) (*keptRecord, error) {
	rim := rimOf(n)
	if rim != nil {
		// The description rests on the body's mesh having been built, so a check of it that has failed withdraws it.
		if _, err := topo.HeldChecksPassed(ctx, n); err != nil {
			return &keptRecord{reading: unread{}}, ctx.Err()
		}
	}
	if kept, ok := n.PointReading.Load().(*keptRecord); ok {
		return kept, nil
	}
	var r reading
	var err error
	if rim != nil {
		r, err = readRim(budget, *rim)
	} else {
		r, err = readRecord(ctx, budget, n.Payload)
	}
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil { // the budget does not ask at every step
		return nil, err
	}
	kept := &keptRecord{reading: r}
	if n.Payload != nil {
		n.PointReading.Store(kept)
	}
	return kept, nil
}

func readRecord(ctx context.Context, budget *proofbound.WorkBudget, payload topo.Payload) (reading, error) {
	switch pp := payload.(type) {
	case prismrecord.Payload:
		if pp.SectionDelta != 0 {
			return readDisplacedPrism(budget, pp)
		}
		return readPrism(budget, pp)
	case slantprism.Payload:
		return readSlant(budget, pp)
	case stackedrecord.Payload:
		return readStacked(budget, pp)
	case cupwall.Payload:
		return readCup(budget, pp)
	case breprecord.Payload:
		if shell, ok := pp.ProvenShell(); ok {
			return readRoundedShell(shell, pp.Xform), nil
		}
		if pp.PointQueryBlend != nil {
			return readBlend(ctx, budget, *pp.PointQueryBlend)
		}
		return readStackBrep(budget, pp)
	case capblend.Payload:
		return readCapBlend(ctx, budget, pp)
	case revolveplan.Payload:
		if chargedRevolve(pp) {
			return readMeasuredCharged(budget, pp)
		}
		return readRevolve(budget, pp)
	case revolveinset.Payload:
		return readInset(budget, pp)
	case revolveinset.Bored:
		return readBored(budget, pp)
	case revolveinset.Floored:
		// The host less the tool as given: the floor's face under the tool reads outside.
		base, err := readChargedRevolve(budget, pp.Host)
		if err != nil {
			return nil, err
		}
		tool, err := readPrism(budget, pp.Tool)
		if err != nil {
			return nil, err
		}
		return &insetReading{base: base, holes: []reading{tool}}, nil
	case sweeprecord.Payload:
		return readSweep(ctx, budget, pp)
	case coilshell.Payload:
		return readCoil(budget, pp)
	case apartrecord.Payload:
		return readApart(ctx, budget, pp)
	case cavityrecord.Payload:
		return readCavity(budget, pp)
	}
	return unread{}, nil
}

// readCavity reads the outer solid less the cavity's, as a prism with one turned hole is read.
func readCavity(budget *proofbound.WorkBudget, p cavityrecord.Payload) (reading, error) {
	outer, void := p.Parts()
	var base, hole reading
	var err, holeErr error
	switch solid := outer.Record.(type) {
	case revolveplan.Payload:
		base, err = readRevolve(budget, solid)
		switch tool := void.Record.(type) {
		case prismrecord.Payload:
			hole, holeErr = readPrism(budget, tool)
		case revolveplan.Payload:
			hole, holeErr = readRevolve(budget, tool)
		default:
			return unread{}, nil
		}
	case prismrecord.Payload:
		tool, ok := void.Record.(revolveplan.Payload)
		if !ok {
			return unread{}, nil
		}
		base, err = readPrism(budget, solid)
		hole, holeErr = readRevolve(budget, tool)
	default:
		return unread{}, nil
	}
	if err := errors.Join(err, holeErr); err != nil {
		return nil, err
	}
	return &insetReading{base: base, holes: []reading{hole}}, nil
}

// apartReading are the solids of a body of several that are apart.
type apartReading []reading

func readApart(ctx context.Context, budget *proofbound.WorkBudget, p apartrecord.Payload) (reading, error) {
	var out apartReading
	for _, part := range p.Parts() {
		r, err := readRecord(ctx, budget, part.Record)
		if err != nil {
			return nil, err
		}
		out = append(out, r)
	}
	return out, nil
}

// locate answers as soon as one solid holds p. A solid that leaves p open leaves it open here unless another holds it.
func (r apartReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	open := false
	for _, part := range r {
		at, decided, err := part.locate(budget, p)
		if err != nil {
			return Undecided, false, err
		}
		if decided && at != Outside {
			return at, true, nil
		}
		open = open || !decided
	}
	if open {
		return Undecided, false, nil
	}
	return Outside, true, nil
}

// insetReading is a prism or a turned host, the tools of its turned holes and those of its bosses.
type insetReading struct {
	base          reading
	holes, bosses []reading
}

func readInset(budget *proofbound.WorkBudget, in revolveinset.Payload) (reading, error) {
	var out insetReading
	var err error
	if in.Host != nil {
		out.base, err = readRevolve(budget, in.Host.Turned)
	} else {
		out.base, err = readPrism(budget, in.Prism)
	}
	if err != nil {
		return nil, err
	}
	for _, v := range in.Voids {
		var hole reading = unread{}
		if !v.Blurred {
			if hole, err = readRevolve(budget, v.Tool); err != nil {
				return nil, err
			}
		}
		out.holes = append(out.holes, hole)
	}
	for _, v := range in.Bosses {
		boss, err := readRevolve(budget, v.Tool)
		if err != nil {
			return nil, err
		}
		out.bosses = append(out.bosses, boss)
	}
	return &out, nil
}

// locate meets the base's answer with the complement of each hole's tool, and joins each boss's tool to that. No
// boss's tool reaches a hole.
func (r *insetReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	at, decided, err := r.base.locate(budget, p)
	for _, tool := range r.holes {
		if err != nil || !decided || at == Outside {
			break
		}
		var hole Location
		if hole, decided, err = tool.locate(budget, p); decided && err == nil {
			at = meet(at, complement(hole))
			decided = at != Undecided
		}
	}
	for _, tool := range r.bosses {
		if err != nil || !decided || at == Inside {
			break
		}
		var boss Location
		if boss, decided, err = tool.locate(budget, p); decided && err == nil {
			at = join(at, boss)
			decided = at != Undecided
		}
	}
	if err != nil || !decided {
		return Undecided, false, err
	}
	return at, true, nil
}

// boredReading is a whole Revolve, the prism between whose caps it was cut, and the prisms its holes left standing.
type boredReading struct {
	tool, plate reading
	posts       []reading
}

func readBored(budget *proofbound.WorkBudget, in revolveinset.Bored) (reading, error) {
	var out boredReading
	var err error
	if out.tool, err = readRevolve(budget, in.Tool); err != nil {
		return nil, err
	}
	if out.plate, err = readPrism(budget, in.Plate); err != nil {
		return nil, err
	}
	for _, record := range in.Posts {
		post, err := readPrism(budget, record)
		if err != nil {
			return nil, err
		}
		out.posts = append(out.posts, post)
	}
	return &out, nil
}

// locate meets the answers of the Revolve and the plate with the complement of each hole.
func (r *boredReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	at, decided, err := r.tool.locate(budget, p)
	for i := -1; i < len(r.posts); i++ {
		if err != nil || !decided || at == Outside {
			break
		}
		var part Location
		if i < 0 {
			part, decided, err = r.plate.locate(budget, p)
		} else if part, decided, err = r.posts[i].locate(budget, p); decided {
			part = complement(part)
		}
		if decided && err == nil {
			at = meet(at, part)
			decided = at != Undecided
		}
	}
	if err != nil || !decided {
		return Undecided, false, err
	}
	return at, true, nil
}

// prismMap reads a prism-family record's denoted affine map for the
// plane coordinates (u, v, z) of a world point. The map is
// x ↦ T + B·O + L·x with L = B·[U V N] (massmoment.PrismRotation): the
// frame's held axes and origin and the placement's held basis B and
// translation T, read as exact rationals (agent-docs/evaluator-design.md
// §5.1). The held L is orthonormal only to rounding, so its transpose is not
// its inverse; Cramer's rule over exact rationals is. It reports false for a
// non-finite field or a singular L.
func prismMap(frame r3.Frame, xform r3.Transform) (partMap, bool) {
	l, err := massmoment.PrismRotation(frame, xform)
	if err != nil {
		return partMap{}, false
	}
	b, err := massmoment.PlacementRotation(xform)
	if err != nil {
		return partMap{}, false
	}
	origin, translation := exactVec(frame.Origin()), exactVec(xform.Translation())
	if !finiteRatVec(origin) || !finiteRatVec(translation) {
		return partMap{}, false
	}
	var offset ratVec
	for i := range 3 {
		offset[i] = new(big.Rat).Add(translation[i], dot(b[i], origin))
	}
	return newPartMap(l, offset)
}

// finiteRatVec reports that every component read as a rational.
func finiteRatVec(v ratVec) bool { return v[0] != nil && v[1] != nil && v[2] != nil }

// regionLocation reads a plane class as a point class, for a point strictly
// between two levels.
func regionLocation(class regionClass) Location {
	switch class {
	case regionOutside:
		return Outside
	case regionInside:
		return Inside
	case regionBoundary:
		return OnBoundary
	}
	return Undecided
}
