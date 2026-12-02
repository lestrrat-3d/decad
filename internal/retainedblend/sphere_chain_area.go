package retainedblend

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/r3"
)

// The exact area change of a sphere chain (agent-docs/modify-design.md Part E §4.11, "Reach and bounds", D6.7): the
// blend added, the band patches removed and each open end's lune and cap, and the exact area of the window bands
// for Claim F′.

// areas encloses the exact area change (D6.7): the blend added, each member's base patch between its edge and its
// contact T1 and its wall patch between the edge and T2 removed, up to its junctions or, at an open end, to the
// end column's roots on rows 0 and m, and each open end's lune and cap (endChange). It also returns the upper bound
// of the blend's exact area.
func (r *chainRewrite) areas(ctx context.Context, plan *chainWindows) (float64, float64, float64, error) {
	ch := r.ch
	lo, hi := 0.0, 0.0
	blendHi := 0.0
	baseSurf := spherepipe.BaseSurface(ch.sphere)
	olds, ok := r.oldBoundaries()
	if !ok {
		return 0, 0, 0, errWindow(r.faceIndex[ch.base])
	}
	for k, m := range ch.members {
		s := r.strips[k]
		lo = intervaljet.Down(lo + s.proof.AreaLo)
		hi = intervaljet.Up(hi + s.proof.AreaHi)
		blendHi = intervaljet.Up(blendHi + s.proof.AreaHi)
		b0, b1 := s.rangeAt(0)
		bl, bh, err := chainBandArea(ctx, r.faceIndex[ch.base], baseSurf, olds[k].base, m.pipe.Contact(0), b0, b1)
		if err != nil {
			return 0, 0, 0, err
		}
		// The wall patch is the sum over the old boundary's wall pieces.
		var wl, wh float64
		for i, p := range olds[k].wall {
			l, h, err := chainBandArea(ctx, r.faceIndex[m.wall], spherepipe.WallSurface(m.spec), p.curve,
				m.pipe.Contact(1), p.u0, p.u1)
			if err != nil {
				return 0, 0, 0, err
			}
			if i == 0 {
				wl, wh = l, h
				continue
			}
			wl, wh = intervaljet.Down(wl+l), intervaljet.Up(wh+h)
		}
		lo = intervaljet.Down(lo - bh - wh)
		hi = intervaljet.Up(hi - bl - wl)
		if m.bridge == nil {
			continue
		}
		// A bridged corner also removes its cap and its flat's corner (D4.6).
		c, err := r.cornerAreas(ctx, k)
		if err != nil {
			return 0, 0, 0, err
		}
		lo = intervaljet.Down(intervaljet.Down(lo-c[1]) - c[3])
		hi = intervaljet.Up(intervaljet.Up(hi-c[0]) - c[2])
	}
	for i, end := range ch.ends {
		if end == nil {
			continue
		}
		el, eh, err := r.endChange(plan, i)
		if err != nil {
			return 0, 0, 0, err
		}
		lo, hi = intervaljet.Down(lo+el), intervaljet.Up(hi+eh)
	}
	return lo, hi, blendHi, nil
}

// chainBandArea is spherepipe.BandArea with D7 row 18's text, which names the face.
func chainBandArea(ctx context.Context, face int, s spherepipe.Surface, from, to spherepipe.Curve,
	u0, u1 intervaljet.Interval) (float64, float64, error) {
	l, h, err := spherepipe.BandArea(ctx, s, from, to, u0, u1)
	if err == nil {
		return l, h, nil
	}
	return 0, 0, bandRefusal(ctx, face)
}

// bandRefusal is D7 row 18's text for face, or the context's error when the band area stopped on it.
func bandRefusal(ctx context.Context, face int) error {
	if ctx.Err() != nil {
		return ctx.Err()
	}
	return fmt.Errorf("%w: the sphere chain's band area on face %d has no decided enclosure",
		decaderr.ErrUnsupported, face)
}

// bandsTrue bounds from above the exact area of the surface the bands stand for (D6.4's bandArea.trueHi): per
// window side, spherepipe.BandAreaUpper over the patch from the contact curve to the side's curve between its two
// corners' stations. A side's ends lie in its sector planes, which hold the contact point and the corner of their
// station, so the patches tile each window's band region. Every base side lies within one member: a junction's
// corner keeps its station. An open end's base side ends on the end plane's circle, from T1 ∩ G to Q_end, where
// the patch's great-circle end misses the band's by the lune between them, which the bound adds; a wall's side ends
// on the generator G ∩ wall, and the end plane's closing side has no patch.
func (r *chainRewrite) bandsTrue(ctx context.Context, plan *chainWindows) (float64, error) {
	ch := r.ch
	total := 0.0
	side := func(face int, s spherepipe.Surface, k, which int, a, b cornerAt, qa, qb r3.Vec) error {
		u0, u1 := a.u, b.u
		if b.k != k {
			u1 = r.strips[k].u1
		}
		pipe := ch.members[k].pipe
		h, err := spherepipe.BandAreaUpper(ctx, s, pipe.Contact(which), spherepipe.WindowSide(s, pipe, qa, qb, u0, u1),
			u0, u1)
		if err != nil {
			return bandRefusal(ctx, face)
		}
		total = proofbound.AbsSumUpper(total, h)
		return nil
	}
	base := plan.base
	baseSurf := spherepipe.BaseSurface(ch.sphere)
	for g := range base.span() {
		a, b := plan.baseCorners[g], plan.baseCorners[(g+1)%len(plan.baseCorners)]
		if err := side(base.face, baseSurf, a.k, 0, a, b, base.corners[g], base.corners[(g+1)%len(base.corners)]); err != nil {
			return 0, err
		}
	}
	for i, ec := range plan.ends {
		if ec == nil {
			continue
		}
		// endLune's rule needs G off the base's centre. Through it, G ∩ base is a great circle but the patch's
		// end is the great circle through the float corners, whose gap from it no bound here charges: refuse.
		if side, ok := r.endSide(i); !ok || side == 0 {
			return 0, bandRefusal(ctx, base.face)
		}
		t1 := r.strips[ec.k].grid[ec.col][0]
		q := r.verts[ec.baseCorner]
		_, lh := r.endLune(i, r.verts[t1], q, r.exactBound[t1], circleGap(ch.sphere.Centre, ch.sphere.Radius,
			ch.ends[i].plane, q))
		total = proofbound.AbsSumUpper(total, lh)
	}
	for k, win := range plan.walls {
		if win == nil {
			continue
		}
		cs := plan.wallCorners[k]
		s := spherepipe.WallSurface(ch.members[k].spec)
		for i := range win.span() {
			if win.hasClose && i == win.close {
				continue
			}
			if err := side(win.face, s, k, 1, cs[i], cs[i+1], win.corners[i], win.corners[i+1]); err != nil {
				return 0, err
			}
		}
	}
	return total, nil
}
