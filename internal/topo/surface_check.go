package topo

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// SurfacePatch states that within Radius of the segment A–B the held and the true boundary lie within Bound of each other,
// and that the areas of the two there differ by at most Area more than the body's held area bound says.
type SurfacePatch struct {
	A, B                r3.Vec
	Radius, Bound, Area float64
}

// NewSurfaceCheck returns a check whose answer is also a value: the patches read gives (SurfacePatches). It refuses where
// read finds no bound. edges lists where the patches lie, known without a read: their Bound says nothing. read answers in
// their order. It finds the bounds of those that want names, all where want is nil, and says nothing about the rest. Its
// calls never overlap. from lists the checks whose patches read already includes.
func NewSurfaceCheck(edges []SurfacePatch, read func(ctx context.Context, want []bool) ([]SurfacePatch, error), from []*HeldCheck) *HeldCheck {
	c := NewHeldCheck(nil)
	c.surface, c.edges, c.from, c.part = true, edges, from, read
	c.run = func(ctx context.Context) error {
		var err error
		c.patches, err = read(ctx, nil)
		return err
	}
	return c
}

// SurfaceChecks is the checks of b that state patches.
func (b *Body) SurfaceChecks() []*HeldCheck { return SurfaceChecks(b.UnrunChecks()) }

// SurfaceChecks is those of checks that state patches.
func SurfaceChecks(checks []*HeldCheck) []*HeldCheck {
	var out []*HeldCheck
	for _, c := range checks {
		if c.surface {
			out = append(out, c)
		}
	}
	return out
}

// SurfacePatches reads checks, on the first call for each, and returns their patches together.
func SurfacePatches(ctx context.Context, checks []*HeldCheck) ([]SurfacePatch, error) {
	var out []SurfacePatch
	for _, c := range checks {
		if err := c.Run(ctx); err != nil {
			return nil, err
		}
		out = append(out, c.patches...)
	}
	return out, nil
}

// SurfacePatchesOf is SurfacePatches for the patches that want names, in the order of SurfaceEdges. It keeps checks
// unanswered, so a patch without a bound among the others is not noticed.
func SurfacePatchesOf(ctx context.Context, checks []*HeldCheck, want []bool) ([]SurfacePatch, error) {
	var out []SurfacePatch
	for _, c := range checks {
		mine := want[:len(c.edges)]
		want = want[len(c.edges):]
		if !slices.Contains(mine, true) {
			continue
		}
		patches, err := c.patchesOf(ctx, mine)
		if err != nil {
			return nil, err
		}
		for i, p := range patches {
			if mine[i] {
				out = append(out, p)
			}
		}
	}
	return out, nil
}

func (c *HeldCheck) patchesOf(ctx context.Context, want []bool) ([]SurfacePatch, error) {
	if err := c.take(ctx); err != nil {
		return nil, err
	}
	defer c.release()
	if answered, err := c.Answer(); answered {
		return c.patches, err
	}
	return c.part(ctx, want)
}

// SurfaceEdges lists where the patches of checks lie, without reading them.
func SurfaceEdges(checks []*HeldCheck) []SurfacePatch {
	var out []SurfacePatch
	for _, c := range checks {
		out = append(out, c.edges...)
	}
	return out
}

// SurfaceBound is the largest bound of b's patches, 0 where b has none.
func (b *Body) SurfaceBound(ctx context.Context) (float64, error) {
	patches, err := SurfacePatches(ctx, b.SurfaceChecks())
	bound := 0.0
	for _, p := range patches {
		bound = max(bound, p.Bound)
	}
	return bound, err
}

// SurfaceArea is how much more than its held area bound says b's area, or that of one of its faces, may be off: the sum
// over b's patches. It is 0 where b has none, and where one has no bound, which SettledWide covers.
func (b *Body) SurfaceArea(ctx context.Context) float64 {
	patches, err := SurfacePatches(ctx, b.SurfaceChecks())
	if err != nil {
		return 0
	}
	sum := 0.0
	for _, p := range patches {
		sum = proofbound.AbsSumUpper(sum, p.Area)
	}
	return sum
}

// MovedSurfaces returns checks with each one that states patches replaced by one that states them under place, which may
// stretch a length by stretch and round a point by round.
func MovedSurfaces(checks []*HeldCheck, place func(r3.Vec) r3.Vec, stretch, round float64) []*HeldCheck {
	out := slices.Clone(checks)
	for i, c := range out {
		if !c.surface {
			continue
		}
		source := []*HeldCheck{c}
		move := func(patches []SurfacePatch) []SurfacePatch {
			moved := make([]SurfacePatch, len(patches))
			for k, p := range patches {
				grow := func(x float64) float64 { return proofbound.AbsSumUpper(proofbound.ProductUpper(x, stretch), 2*round) }
				moved[k] = SurfacePatch{A: place(p.A), B: place(p.B), Radius: grow(p.Radius), Bound: grow(p.Bound),
					Area: proofbound.ProductUpper(proofbound.ProductUpper(p.Area, stretch), stretch)}
			}
			return moved
		}
		out[i] = NewSurfaceCheck(move(c.edges), func(ctx context.Context, want []bool) ([]SurfacePatch, error) {
			if want == nil {
				patches, err := SurfacePatches(ctx, source)
				return move(patches), err
			}
			patches, err := c.patchesOf(ctx, want)
			return move(patches), err
		}, source)
	}
	return out
}

// SurfaceBound is how far apart m and the true boundary lie at most: Bound, or the largest patch bound of the body m is
// the held mesh of. It reads the patches on the first call. Where they have no bound it is the late WideBound's reach.
func (m *Mesh) SurfaceBound(ctx context.Context) (float64, error) {
	if len(m.Surface) == 0 {
		return m.Bound, nil
	}
	patches, err := SurfacePatches(ctx, m.Surface)
	if err != nil {
		return max(m.Bound, m.LateReach), ctx.Err()
	}
	bound := m.Bound
	for _, p := range patches {
		bound = max(bound, p.Bound)
	}
	return bound, nil
}

// WideNow is b's WideBound: the one its builder stated, or the late one once a check that states patches has refused.
func (b *Body) WideNow() *WideBound {
	if b.Wide != nil || b.LateWide == nil || !b.Unproven() {
		return b.Wide
	}
	return b.LateWide
}

// SettledWide is WideNow after b's surface is read.
func (b *Body) SettledWide() *WideBound {
	if b.LateWide != nil {
		for _, c := range b.SurfaceChecks() {
			_ = c.Run(context.Background())
		}
	}
	return b.WideNow()
}
