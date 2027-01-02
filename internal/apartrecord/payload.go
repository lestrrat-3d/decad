// Package apartrecord joins solids that are proven apart into one body that keeps each one's own record
// (agent-docs/prism-boolean-design.md Part L).
package apartrecord

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// MaxParts bounds the solids of one record.
const MaxParts = 64

// Part is one solid of the record.
type Part struct {
	Record topo.Payload
	// Names are the names of the faces that the result's come from, in the order the build of Record lists its own.
	Names []revolveinset.Names
	// Ref is the operation that made the solid, whose roles its builders look up. Solid tells the solids that one operation
	// changed from each other in the roles a caller sees, and is zero for the first.
	Ref   provenance.Producer
	Solid int
	// Box holds the solid that Record denotes.
	Box measurement.Box
}

// shown is ref with p's number, where ref is a plain role of the operation that made p.
func (p Part) shown(ref provenance.Ref) provenance.Ref {
	if p.Solid != 0 && ref.Producer == p.Ref {
		ref.Role = fmt.Sprintf("solid(%d).%s", p.Solid, ref.Role)
	}
	return ref
}

// Payload is the record of solids that are apart. Base and BaseGap are what the Union proved, and Xform moves them all:
// a move builds from them, so the rounding of one move never adds to that of another.
type Payload struct {
	Base []Part
	// BaseGap is a proven distance between any two of Base, and infinite where there is only one.
	BaseGap float64
	Xform   r3.Transform
	// Gap is a proven distance between any two parts under Xform, and now are those parts.
	Gap float64
	// MeshRead marks the record of a Cut (Join): a reading of a mesh, a pair or a survey, and a later operation, take the
	// body's second shape, as they did before the Cut had a record. A move keeps the mark.
	MeshRead bool
	now      []Part
}

// Transform returns the placement of all parts together.
func (p Payload) Transform() r3.Transform { return p.Xform }

// Parts are the solids as they stand under p's placement. A caller only reads them.
func (p Payload) Parts() []Part { return p.now }

// Placed builds the parts under composed. It refuses a placement whose rounding could close the distance between them.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Xform = composed
	return build(ctx, env, p)
}

// Union joins a and b where every solid of one is proven further than the document's gap reach from every solid of the
// other. ok is false where that is not proven or a record is of no such kind; another route must then answer.
func Union(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	return UnionAll(ctx, env, []*topo.Body{a, b})
}

// UnionAll is Union of any number of bodies, built once. ok is false for more than MaxParts solids in all.
func UnionAll(ctx context.Context, env topo.Env, bodies []*topo.Body) (*topo.Body, bool, error) {
	var parts []Part
	gap, reach := math.Inf(1), gaptol.Reach(ctx)
	for _, body := range bodies {
		next, between, ok := partsOf(ctx, body)
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		if !ok || len(parts)+len(next) > MaxParts {
			return nil, false, nil
		}
		gap = math.Min(gap, between)
		for _, x := range parts {
			for _, y := range next {
				between := distance(x.Box, y.Box)
				if !(between > reach) {
					return nil, false, nil
				}
				gap = math.Min(gap, between)
			}
		}
		parts = append(parts, next...)
	}
	body, err := build(ctx, env, Payload{Base: parts, BaseGap: gap, Xform: r3.Identity()})
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// Join is UnionAll, marked MeshRead, of bodies whose caller has proven every two further than gap apart, where their boxes may not show it:
// one can lie inside a hole of another. ok is false where a record is of no kind kept here; another route must then answer.
func Join(ctx context.Context, env topo.Env, bodies []*topo.Body, gap float64) (*topo.Body, bool, error) {
	var parts []Part
	for _, body := range bodies {
		next, between, ok := partsOf(ctx, body)
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		if !ok || len(parts)+len(next) > MaxParts {
			return nil, false, nil
		}
		gap = math.Min(gap, between)
		if len(parts) != 0 { // the roles of the first solid stay plain
			next[0].Solid = len(parts)
		}
		parts = append(parts, next...)
	}
	body, err := build(ctx, env, Payload{Base: parts, BaseGap: gap, Xform: r3.Identity(), MeshRead: true})
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// partsOf are the solids of body as they stand, and a distance proven between any two of them. ok is false for a body
// that states a check still to run or wider bounds than its record's, and for a record of another kind.
func partsOf(ctx context.Context, body *topo.Body) ([]Part, float64, bool) {
	if body.Kind != topo.BodySolid || !body.Solid || body.Wide != nil || body.LateWide != nil || len(body.UnrunChecks()) != 0 {
		return nil, 0, false
	}
	switch p := body.Payload.(type) {
	case Payload:
		return p.now, p.Gap, true
	case prismrecord.Payload:
		if p.SurfaceResult {
			return nil, 0, false
		}
	case stackedrecord.Payload, breprecord.Payload:
	case revolveplan.Payload:
		if !p.Full || p.SurfaceResult {
			return nil, 0, false
		}
	case revolveinset.Payload, revolveinset.Bored, revolveinset.Floored:
	default:
		return nil, 0, false
	}
	part, ok := PartOf(ctx, body)
	if !ok {
		return nil, 0, false
	}
	return []Part{part}, math.Inf(1), true
}

// PartOf reads body's record, face names and proven box as one solid of a record. The caller has admitted the body and
// the kind of its record.
func PartOf(ctx context.Context, body *topo.Body) (Part, bool) {
	box, ok := body.ProvenBounds(ctx)
	if !ok {
		return Part{}, false
	}
	part := Part{Record: body.Payload, Ref: body.Origin.Producer, Box: box}
	if prism, ok := part.Record.(prismrecord.Payload); ok {
		prism.Carriers = nil // its owner is the operand's body
		part.Record = prism
	}
	for _, face := range topobuild.Faces(body) {
		part.Names = append(part.Names, revolveinset.Names{Origins: slices.Clone(face.Origins), Upstream: slices.Clone(face.Upstream)})
	}
	return part, true
}

// distance is a proven distance between the solids in two boxes: the widest gap on an axis less both bounds, rounded down.
// It is not positive where no axis parts them.
func distance(a, b measurement.Box) float64 {
	widest := math.Inf(-1)
	for _, ends := range [][2]float64{{a.Max.X, b.Min.X}, {b.Max.X, a.Min.X}, {a.Max.Y, b.Min.Y}, {b.Max.Y, a.Min.Y},
		{a.Max.Z, b.Min.Z}, {b.Max.Z, a.Min.Z}} {
		widest = math.Max(widest, math.Nextafter(ends[1]-ends[0], math.Inf(-1)))
	}
	return math.Nextafter(widest-proofbound.AbsSumUpper(a.Bound.Base(), b.Bound.Base()), math.Inf(-1))
}

// movedGap is a proven distance between any two of p.Base under p.Xform. Every part moves by that one map, which scales a
// distance by at least one less its stretch. Each part's own placement then rounds, which moves it by at most rounding.
func (p Payload) movedGap() (float64, error) {
	if p.Xform == r3.Identity() || len(p.Base) == 1 { // one solid has no other to meet
		return p.BaseGap, nil
	}
	linear, err := massmoment.PlacementRotation(p.Xform)
	if err != nil {
		return 0, err
	}
	charge, err := massmoment.MapChargeOf(linear)
	if err != nil {
		return 0, err
	}
	round := 0.0
	for _, part := range p.Base {
		round = math.Max(round, rounding(part, p.Xform))
	}
	gap, lost := proofarith.FloatRat(p.BaseGap), proofarith.FloatRat(round)
	stretch := proofarith.FloatRat(charge.Stretch)
	if gap == nil || lost == nil || stretch == nil {
		return 0, fmt.Errorf("%w: the distance between the parts of this body is not finite", decaderr.ErrUnsupported)
	}
	gap.Mul(gap, new(big.Rat).Sub(big.NewRat(1, 1), stretch))
	return proofbound.RatFloatDown(gap.Sub(gap, lost.Mul(lost, big.NewRat(2, 1)))), nil
}

// rounding is at least the distance between a point of part under the exact composition of its placement and motion and the
// same point under the composition that is held.
func rounding(part Part, motion r3.Transform) float64 {
	placed := part.Record.Transform()
	basis, at := placed.Basis(), proofbound.VecMaxAbs(placed.Translation())
	// A point of the record is its image less the translation, turned back, which at most doubles a coordinate.
	local := proofbound.ProductUpper(2, proofbound.AbsSumUpper(proofbound.VecMaxAbs(part.Box.Min),
		proofbound.VecMaxAbs(part.Box.Max), part.Box.Bound.Base(), at))
	input := max(proofbound.VecMaxAbs(basis.EX), proofbound.VecMaxAbs(basis.EY), proofbound.VecMaxAbs(basis.EZ))
	return proofbound.AbsSumUpper(proofbound.RigidRoundAllow(at, proofbound.VecMaxAbs(motion.Translation())),
		proofbound.ProductUpper(proofbound.ProductUpper(3, local), proofbound.RigidRoundAllow(input, 0)))
}

// Bodies builds each part under p's placement as a body of its own, with its faces' names. Those are the
// ones its builders know, or where shown is set the ones a caller sees.
func (p Payload) Bodies(ctx context.Context, env topo.Env, shown bool) ([]*topo.Body, error) {
	out := make([]*topo.Body, len(p.Base))
	for i, part := range p.Base {
		at := part.Record.Transform()
		if p.Xform != r3.Identity() {
			var err error
			if at, err = at.Then(p.Xform); err != nil {
				return nil, err
			}
		}
		env.Ref = part.Ref
		body, err := part.Record.Placed(ctx, env, at)
		if err != nil {
			return nil, err
		}
		faces := topobuild.Faces(body)
		if len(faces) != len(part.Names) {
			return nil, fmt.Errorf("%w: a part of this body was built with other faces", decaderr.ErrUnsupported)
		}
		for j, face := range faces {
			face.Origins, face.Upstream = slices.Clone(part.Names[j].Origins), slices.Clone(part.Names[j].Upstream)
			for k, ref := range face.Origins {
				if shown {
					face.Origins[k] = part.shown(ref)
				}
			}
		}
		out[i] = body
	}
	return out, nil
}

// build makes the body of p's parts, each with its own lumps.
func build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	var err error
	if p.Gap, err = p.movedGap(); err != nil {
		return nil, err
	}
	if !(p.Gap > 0) {
		return nil, fmt.Errorf("%w: the parts of this body are not proven apart under this placement", decaderr.ErrUnsupported)
	}
	parts, err := p.Bodies(ctx, env, true)
	if err != nil {
		return nil, err
	}
	body := env.Alloc.NewBody()
	body.Solid, body.Kind, body.Doc = true, topo.BodySolid, env.Doc
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	body.Volume, body.Centroid, body.Bounds = parts[0].Volume, parts[0].Centroid, parts[0].Bounds
	p.now = make([]Part, len(parts))
	for i, part := range parts {
		box, ok := part.ProvenBounds(ctx)
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if !ok || part.Wide != nil || part.LateWide != nil || len(part.UnrunChecks()) != 0 {
			return nil, fmt.Errorf("%w: a part of this body leaves a check open", decaderr.ErrUnsupported)
		}
		p.now[i] = p.Base[i]
		p.now[i].Record, p.now[i].Box = part.Payload, box
		for _, face := range topobuild.Faces(part) {
			face.Body = body
		}
		body.Lumps = append(body.Lumps, part.Lumps...)
		body.Bounds = revolveinset.Hull(body.Bounds, part.Bounds)
	}
	if err := revolvebore.Add(body, parts[1:]...); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}
