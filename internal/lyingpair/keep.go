package lyingpair

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Boolean builds op on a and b where its result is one of them or nothing. ok is false where that is not proven or the
// record of the result carries no names; another route must then answer. An empty result is the error the mesh route
// gives for one.
func Boolean(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	how, err := relate(ctx, op, a, b)
	var flush map[*topo.Face][]provenance.Ref
	if err == nil && how == neither {
		how, flush, err = touching(ctx, op, a, b)
	}
	if err != nil || how == neither {
		return nil, false, err
	}
	kept, twin := a, (*topo.Body)(nil)
	empty := false
	switch op {
	case meshbool.OpCut:
		if how == secondInside {
			return nil, false, nil
		}
		empty = how != apart
	case meshbool.OpIntersect:
		empty = how == apart
		if how == secondInside {
			kept = b
		}
	case meshbool.OpUnion:
		if how == apart {
			return nil, false, nil
		}
		if how == firstInside {
			kept = b
		}
	default:
		return nil, false, nil
	}
	if empty {
		return nil, false, meshbool.ExpectedBoolean(meshbool.BooleanExpectedEmpty,
			fmt.Errorf("%w: the %s result is empty", decaderr.ErrBooleanFailed, op))
	}
	if how == equal {
		twin = b
	}
	return keep(ctx, env, kept, twin, flush)
}

// PutBack answers the Union of back with cut, the mesh result of target less tool, where back is tool's solid and lies in the
// prism target: (target − tool) ∪ tool is then target (agent-docs/prism-boolean-design.md Part L §2). Each face takes the
// names that the Union of target and back gives it, and those of every face of cut that shares one. ok is false where that
// is not proven.
func PutBack(ctx context.Context, env topo.Env, cut, back, target, tool *topo.Body) (*topo.Body, bool, error) {
	_, mesh := cut.Payload.(facetedrecord.Payload)
	_, straight := target.Payload.(prismrecord.Payload)
	// An inset tube denotes a thickness its record does not hold, so two of one record may be two solids.
	inset := prismrecord.HasInset(tool.Payload) || prismrecord.HasInset(back.Payload)
	if !mesh || !straight || inset || !sameSolid(tool.Payload, back.Payload) {
		return nil, false, nil
	}
	how, err := relate(ctx, meshbool.OpUnion, target, back)
	var flush map[*topo.Face][]provenance.Ref
	if err == nil && how == neither {
		how, flush, err = touching(ctx, meshbool.OpUnion, target, back)
	}
	if err != nil || how != secondInside {
		return nil, false, err
	}
	names := make(map[*topo.Face][]provenance.Ref)
	held := topobuild.Faces(cut)
	for _, face := range topobuild.Faces(target) {
		refs := flush[face]
		for _, h := range held {
			if slices.ContainsFunc(face.AllOrigins(), h.HasOrigin) {
				refs = append(refs, h.AllOrigins()...)
			}
		}
		names[face] = refs
	}
	out, ok, err := keep(ctx, env, target, nil, names)
	if ok {
		// The held mesh of cut, and any check left on it, is no part of the result.
		out.RecordSources = []*topo.Body{target, back}
	}
	return out, ok, err
}

// keep builds b's record again as the body of env. Each face takes a role of its own and inherits every role of b's face,
// and of twin's where the two records are the same. flush are further names for faces of b, which must be a prism then.
func keep(ctx context.Context, env topo.Env, b, twin *topo.Body, flush map[*topo.Face][]provenance.Ref) (*topo.Body, bool, error) {
	var out *topo.Body
	var err error
	switch p := b.Payload.(type) {
	case facetedrecord.Payload:
		// The groups of a held mesh name the operand's faces as its Boolean results do.
		if out, err = p.CopyUnchanged(ctx, env, b); err != nil {
			return nil, false, err
		}
		if held, ok := out.Payload.(facetedrecord.Payload); ok {
			held.CopyLineage = nil // the result is no copy of a live body
			out.Payload = held
		}
		return out, true, nil
	case prismrecord.Payload, stackedrecord.Payload, breprecord.Payload:
		out, err = p.Placed(ctx, env, p.Transform())
	case revolveplan.Payload:
		if !p.Full {
			return nil, false, nil // a cap has no place for a role it inherits
		}
		sides, ok := sideOrigins(p, b, twin)
		if !ok {
			return nil, false, nil
		}
		p.SourceSideOrigins = sides
		out, err = p.Placed(ctx, env, p.Xform)
		return out, err == nil, err
	default:
		return nil, false, nil
	}
	if err != nil {
		return nil, false, err
	}
	if !boolupstream.AttachKept(out, b, twin, flush) {
		return nil, false, nil
	}
	out.UnionSources, out.HeldCorners = b.UnionSources, b.HeldCorners
	return out, true, nil
}

// sideOrigins is every role of the wall of each segment of p's meridian on b, and on twin unless it is nil. ok is false
// where some face of theirs is no such wall. A wall of several segments has its roles at the first one.
func sideOrigins(p revolveplan.Payload, b, twin *topo.Body) ([][][]provenance.Ref, bool) {
	loops := append([]sectionrecord.LoopRecord{p.Profile.Outer}, p.Profile.Holes...)
	out := make([][][]provenance.Ref, len(loops))
	for l, loop := range loops {
		out[l] = make([][]provenance.Ref, len(loop.Segments))
	}
	for _, body := range []*topo.Body{b, twin} {
		if body == nil {
			continue
		}
		walls, read := topobuild.FacesByRole(body), make(map[*topo.Face]struct{})
		for l := range out {
			for s := range out[l] {
				wall := walls[fmt.Sprintf("side(%d,%d)", l, s)]
				if _, done := read[wall]; done || wall == nil {
					continue
				}
				read[wall] = struct{}{}
				for _, ref := range wall.AllOrigins() {
					if !slices.Contains(out[l][s], ref) {
						out[l][s] = append(out[l][s], ref)
					}
				}
			}
		}
		if len(read) != len(topobuild.Faces(body)) {
			return nil, false
		}
	}
	return out, true
}
