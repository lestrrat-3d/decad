package revolveinset

import (
	"context"
	"errors"
	"fmt"
	"maps"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Cut removes tool from target, a straight prism, a turned body or one of the two with turned parts. The tool is a full
// Revolve along the sweep or, for a prism, square to a flat side wall, which becomes one more hole, or, where target has
// turned parts already, a straight prism that cuts the section. ok is false where the result is not proven to be such a
// record; another route must then answer.
func Cut(ctx context.Context, env topo.Env, target, tool *topo.Body) (*topo.Body, bool, error) {
	p, ok := recordOf(target, tool)
	if !ok {
		return nil, false, nil
	}
	ok = false
	var err error
	switch k := tool.Payload.(type) {
	case revolveplan.Payload:
		p, ok, err = p.cutTurned(ctx, tool)
	case prismrecord.Payload:
		if len(p.Voids)+len(p.Bosses) != 0 {
			was := p
			if p, ok, err = p.cutStraight(ctx, tool, k); err == nil && !ok {
				// A round tool that ends in the prism, or that meets a turned hole, may be a turned hole itself.
				if turned, round := revolveseat.TurnedCylinder(ctx, tool, was.Prism.Xform); round {
					p, ok, err = was.cutTurned(ctx, turned)
				}
			}
		}
	}
	return p.built(ctx, env, ok, err)
}

// cutTurned removes a full Revolve along the sweep: as a hole of its own, or joined with the hole on its axis.
func (p Payload) cutTurned(ctx context.Context, tool *topo.Body) (Payload, bool, error) {
	in, ok, err := p.AddVoid(ctx, tool, p.origins)
	if err != nil || ok {
		p.Inset = in
		return p, ok, err
	}
	in, at, ok, err := p.JoinVoid(ctx, tool, p.origins)
	if err != nil || ok {
		if ok && at < len(p.made[0]) {
			p.made[0] = slices.Delete(slices.Clone(p.made[0]), at, at+1)
		}
		p.Inset = in
		return p, ok, err
	}
	in, at, ok, err = p.JoinHole(ctx, tool, p.allOrigins)
	if err != nil || !ok {
		return Payload{}, false, err
	}
	// The section's later holes move up by one place.
	names := maps.Clone(p.Names)
	for l := at + 1; l <= len(p.Prism.Profile.Holes); l++ {
		for s := range p.Prism.Profile.Holes[l-1].Segments {
			delete(names, fmt.Sprintf("side(%d,%d)", l, s))
		}
	}
	for l := at + 1; l <= len(in.Prism.Profile.Holes); l++ {
		for s := range in.Prism.Profile.Holes[l-1].Segments {
			names[fmt.Sprintf("side(%d,%d)", l, s)] = p.Names[fmt.Sprintf("side(%d,%d)", l+1, s)]
		}
	}
	p.Inset, p.Names = in, names
	return p, true, nil
}

// Union adds a full Revolve that stands out of a cap or a flat side wall. A prism carrying turned parts also takes a
// straight round boss, which TurnedCylinder restates with its source face names. The answers are Cut's.
func Union(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	for _, pair := range [2][2]*topo.Body{{a, b}, {b, a}} {
		p, ok := recordOf(pair[0], pair[1])
		if !ok {
			continue
		}
		tool := pair[1]
		if _, turned := tool.Payload.(revolveplan.Payload); !turned {
			if _, inset := pair[0].Payload.(Payload); !inset || p.Host != nil {
				continue
			}
			tool, ok = revolveseat.TurnedCylinder(ctx, tool, p.Prism.Xform)
			if !ok {
				continue
			}
		}
		var err error
		p.Inset, ok, err = p.AddBoss(ctx, tool, p.origins)
		return p.built(ctx, env, ok, err)
	}
	return nil, false, nil
}

// recordOf reads a straight prism, a turned body that tool stands in, or either with turned parts, as the record.
func recordOf(target, tool *topo.Body) (Payload, bool) {
	p := Payload{Names: make(map[string]Names)}
	switch t := target.Payload.(type) {
	case Payload:
		return t, true
	case prismrecord.Payload:
		p.Prism = named(t)
	case revolveplan.Payload:
		k, ok := tool.Payload.(revolveplan.Payload)
		if !ok || !target.Solid || target.Kind != topo.BodySolid {
			return Payload{}, false
		}
		if p.Inset, ok = revolveseat.OnRing(t, k); !ok {
			return Payload{}, false
		}
	default:
		return Payload{}, false
	}
	for role, face := range topobuild.FacesByRole(target) {
		p.Names[role] = namesOf(face)
	}
	return p, true
}

// namesAt are the names of the face that the prism's face of the given role lies in.
func (p Payload) namesAt(role string) Names {
	if c := slices.Index(caps[:], role); c >= 0 {
		role = p.capRoles()[c]
	}
	return p.Names[role]
}

// origins names the face that the prism's face of the given role lies in.
func (p Payload) origins(role string) []provenance.Ref { return p.namesAt(role).Origins }

// allOrigins is origins with the older names, for a wall that becomes a turned part's, whose record has one list.
func (p Payload) allOrigins(role string) []provenance.Ref {
	n := p.namesAt(role)
	return slices.Concat(n.Origins, n.Upstream)
}

// built is the body of p where admitted says that p was proven.
func (p Payload) built(ctx context.Context, env topo.Env, admitted bool, err error) (*topo.Body, bool, error) {
	if err != nil || !admitted {
		return nil, false, err
	}
	body, err := Build(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// cutStraight removes a straight tool from the prism by the exact section cut. The holes stay as they are, provided that
// the new section again holds each of them strictly inside. The tool is first restated in the prism's own frame, exactly,
// because the section cut takes no pair whose normals oppose, such as a plate drawn on its top and a hole from above.
func (p Payload) cutStraight(ctx context.Context, tool *topo.Body, k prismrecord.Payload) (Payload, bool, error) {
	if p.Host != nil || len(k.Profile.Holes) != 0 || !revolveseat.ExactPrism(k) || !classbgeom.NaturalRecord(loopsOf(k.Profile)) {
		return Payload{}, false, nil
	}
	plate, by := p.Prism.PlacementOperand(), k.PlacementOperand()
	relative, stated, err := prismplacement.ComposeExact(plate, by)
	if err != nil || !stated {
		return Payload{}, false, ctx.Err()
	}
	loop, low, high, exact, err := classbgeom.ReexpressAxialBoreTool(ctx, k.Profile.Outer, relative, plate, by)
	if err != nil || !exact {
		return Payload{}, false, err
	}
	k = prismrecord.Payload{Profile: momentinput.Profile{Outer: loop}, Frame: p.Prism.Frame, Xform: p.Prism.Xform, Z0: low, Z1: high}
	next, ok, err := prismcells.TryAnalytic(ctx, meshbool.OpCut, p.Prism, k)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return Payload{}, false, ctx.Err()
	}
	if err != nil || !ok {
		return Payload{}, false, err
	}
	in, ok := p.On(next, loop)
	if !ok {
		return Payload{}, false, nil
	}
	names, ok := p.renamed(next, loop, tool, !relative.Identity && relative.Map.Basis().EZ.Z < 0)
	return Payload{Inset: in, Names: names, made: p.made}, ok, nil
}

// renamed names the faces of next, the prism less a straight tool whose outer loop in the prism's frame is loop. backwards
// says that loop runs against the tool's own order. Each segment of next is a whole segment of the prism or of the tool, or
// a line that is a piece of one, as where a notch splits an edge of the outline. The prism's segments are asked first.
func (p Payload) renamed(next prismrecord.Payload, loop sectionrecord.LoopRecord, tool *topo.Body, backwards bool) (map[string]Names, bool) {
	old, now := loopsOf(p.Prism.Profile), loopsOf(next.Profile)
	if !classbgeom.NaturalRecord(old) || !classbgeom.NaturalRecord(now) {
		return nil, false
	}
	walled, cut := newSources(), newSources()
	for l, loop := range old {
		for s, seg := range loop.Segments {
			if names, named := p.Names[fmt.Sprintf("side(%d,%d)", l, s)]; !named || !walled.add(seg, names) {
				return nil, false
			}
		}
	}
	walls := topobuild.FacesByRole(tool)
	for s, seg := range loop.Segments {
		if backwards {
			s = len(loop.Segments) - 1 - s
		}
		wall := walls[fmt.Sprintf("side(0,%d)", s)]
		if wall == nil || walled.has(seg) || !cut.add(seg, namesOf(wall)) {
			return nil, false
		}
	}
	out := map[string]Names{caps[0]: p.Names[caps[0]], caps[1]: p.Names[caps[1]]}
	for l, loop := range now {
		for s, seg := range loop.Segments {
			// A segment on a wall of the prism is that wall: the prism has material on one side of it alone, so the tool
			// can leave nothing of its own there.
			names, found := walled.of(seg)
			if found == 0 {
				names, found = cut.of(seg)
			}
			if found != 1 {
				return nil, false
			}
			out[fmt.Sprintf("side(%d,%d)", l, s)] = names
		}
	}
	return out, true
}

// sources are the named segments of one operand of a straight cut.
type sources struct {
	whole map[[7]float64]Names
	lines []sectionrecord.LineSeg
}

func newSources() sources { return sources{whole: make(map[[7]float64]Names)} }

// has reports whether a segment with seg's key is recorded.
func (f sources) has(seg sectionrecord.CurveSegment) bool {
	_, ok := f.whole[keyOf(seg)]
	return ok
}

// add records seg under names, and reports false where a segment of the same key is there already.
func (f *sources) add(seg sectionrecord.CurveSegment, names Names) bool {
	if f.has(seg) {
		return false
	}
	f.whole[keyOf(seg)] = names
	if line, ok := seg.(sectionrecord.LineSeg); ok {
		f.lines = append(f.lines, line)
	}
	return true
}

// of returns the names of the segment that seg is, or is a piece of, and how many there are: for a line, every recorded line
// that holds it, and for an arc or a circle, the one with its ends and centre. The names are good only where found is 1.
func (f sources) of(seg sectionrecord.CurveSegment) (names Names, found int) {
	piece, ok := seg.(sectionrecord.LineSeg)
	if !ok {
		if names, ok = f.whole[keyOf(seg)]; ok {
			found = 1
		}
		return names, found
	}
	for _, line := range f.lines {
		if liesOn(piece.Start, line) && liesOn(piece.End, line) {
			names = f.whole[keyOf(line)]
			found++
		}
	}
	return names, found
}

// liesOn reports whether q lies on line, ends included, by exact arithmetic on the recorded coordinates.
func liesOn(q sectionrecord.Point2, line sectionrecord.LineSeg) bool {
	sub := func(a, b float64) *big.Rat {
		return new(big.Rat).Sub(new(big.Rat).SetFloat64(a), new(big.Rat).SetFloat64(b))
	}
	du, dv := sub(line.End.U, line.Start.U), sub(line.End.V, line.Start.V)
	pu, pv := sub(q.U, line.Start.U), sub(q.V, line.Start.V)
	if new(big.Rat).Mul(du, pv).Cmp(new(big.Rat).Mul(dv, pu)) != 0 {
		return false
	}
	along := new(big.Rat).Add(new(big.Rat).Mul(du, pu), new(big.Rat).Mul(dv, pv))
	length := new(big.Rat).Add(new(big.Rat).Mul(du, du), new(big.Rat).Mul(dv, dv))
	return along.Sign() >= 0 && along.Cmp(length) <= 0
}

func loopsOf(p momentinput.Profile) []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{p.Outer}, p.Holes...)
}

// keyOf tells whole segments apart whichever way they are walked: a line by its ends, an arc by its ends and centre, and
// a circle by its centre and radius. Two kinds that share a key count as one segment named twice.
func keyOf(seg sectionrecord.CurveSegment) [7]float64 {
	var a, b, c sectionrecord.Point2
	var radius float64
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		a, b = s.Start, s.End
	case sectionrecord.ArcSeg:
		a, b, c = s.Start, s.End, s.Center
	case sectionrecord.CircleSeg:
		c, radius = s.Center, s.Radius.Base()
	}
	if a.U > b.U || a.U == b.U && a.V > b.V {
		a, b = b, a
	}
	return [7]float64{a.U, a.V, b.U, b.V, c.U, c.V, radius}
}
