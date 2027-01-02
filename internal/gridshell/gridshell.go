// Package gridshell shells a Boolean result whose every face squares to a world
// axis through its exact sections, so a reflex edge of the solid gives the cavity
// a rounded edge (agent-docs/orthogonal-design.md, the Shell part §1 O13).
package gridshell

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Applies reports whether payload is a Boolean result, as a mesh a caller made a
// solid is not, with exact held vertices.
func Applies(payload facetedrecord.Payload) bool {
	if !payload.FromBoolean() {
		return false
	}
	_, ok := orthoshell.FacetedPart(payload)
	return ok
}

// Shell builds the inward shell of a body Applies admits. The solid is read
// along each world axis, from either end, as a stack of its sections, first along
// an axis where it is one prism, and that record takes brepmodify.Shell. removed says which
// triangles lie on a removed face. ok=false with a nil error leaves the body to
// the grid walls: a triangle that squares to no axis, a stack no record holds, or
// a shell the record's own routes refuse. Only cancellation returns an error. The
// result is not committed.
func Shell(ctx context.Context, env topo.Env, payload facetedrecord.Payload, removed []bool,
	call brepmodify.ShellCall) (*topo.Body, bool, error) {
	grid, err := orthoshell.NewSections(payload.Verts, payload.Tris)
	if err != nil {
		return nil, false, ctx.Err()
	}
	var stacks []stack
	for _, axis := range [3]int{2, 0, 1} {
		if s, ok := readStack(ctx, grid, payload.Verts, payload.Tris, axis); ok {
			stacks = append(stacks, s)
			if len(s.layers) > 1 {
				stacks = append(stacks, s.flipped())
			}
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	for _, prism := range []bool{true, false} {
		for _, s := range stacks {
			if prism != (len(s.layers) == 1) {
				continue
			}
			out, err := s.shell(ctx, env, payload, removed, call)
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, false, ctxErr
			}
			if err == nil {
				return out, true, nil
			}
			// The other stacks state the same solid, so a survey past its work
			// limit ends the attempts.
			if _, limited := errors.AsType[*proofbound.WorkLimitError](err); limited {
				return nil, false, nil
			}
		}
	}
	return openSide(ctx, env, stacks, payload, removed, call)
}

// errNotHeld says that no record holds a stack, or that the removed faces are not
// whole faces of it.
var errNotHeld = errors.New("decad: the sections hold no shell")

// shell builds the stack's body and shells it.
func (s stack) shell(ctx context.Context, env topo.Env, payload facetedrecord.Payload, removed []bool,
	call brepmodify.ShellCall) (*topo.Body, error) {
	record, ok, err := s.record(ctx)
	if err != nil {
		return nil, err
	}
	if !ok {
		return nil, errNotHeld
	}
	body, err := prismboolean.AnalyticBody(ctx, env, record)
	if err != nil {
		return nil, err
	}
	faces, ok := matchFaces(body, payload.Verts, payload.Tris, removed)
	if !ok {
		return nil, errNotHeld
	}
	call.Removed = faces
	return brepmodify.Shell(ctx, env, body, call)
}
