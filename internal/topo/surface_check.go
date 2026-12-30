package topo

import (
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// SurfacePatch states that within Radius of the segment A–B the held and the true boundary lie within Bound of each other,
// and that the areas of the two there differ by at most Area more than the body's held area bound says.
type SurfacePatch struct {
	A, B                r3.Vec
	Radius, Bound, Area float64
	// Loose says that Bound is a witness reading (meshbool.witnessBound): it holds, but it is too wide for an operation to
	// work on. A check with such a patch refuses as one without a bound does, and still states its patches.
	Loose bool
}

// ErrLoosePatch is the refusal of a read under WithoutLoose that met a loose patch.
var ErrLoosePatch = errors.New("a surface patch has a loose bound only")

type withoutLooseKey struct{}

// WithoutLoose is ctx for a reader of SurfacePatchesOf that drops every patch it asked for once one of them is loose. A
// read may then end at the first loose patch, with ErrLoosePatch and no patches. A read of a whole check is never cut
// short: its answer is kept, and other readers state the loose bounds.
func WithoutLoose(ctx context.Context) context.Context {
	return context.WithValue(ctx, withoutLooseKey{}, true)
}

// RefusesLoose reports whether ctx comes from WithoutLoose.
func RefusesLoose(ctx context.Context) bool { return ctx.Value(withoutLooseKey{}) != nil }

// NewSurfaceCheck returns a check whose answer is also a value: the patches read gives (SurfacePatches). It refuses where
// read finds no bound. edges lists where the patches lie, known without a read: their Bound says nothing. read answers in
// their order. It finds the bounds of those that want names, all where want is nil, and says nothing about the rest. Its
// calls never overlap. from lists the checks whose patches read already includes.
func NewSurfaceCheck(edges []SurfacePatch, read func(ctx context.Context, want []bool) ([]SurfacePatch, error), from []*HeldCheck) *HeldCheck {
	c := NewHeldCheck(nil)
	c.surface, c.edges, c.from, c.part = true, edges, from, read
	for _, f := range from {
		c.own += len(f.edges)
	}
	c.run = func(ctx context.Context) error {
		var err error
		c.patches, err = read(ctx, nil)
		c.stated = err != nil && c.patches != nil
		return err
	}
	return c
}

// statedPatches is SurfacePatches for a reader that only states how far apart the surfaces lie: a check that refuses over
// a loose patch alone still gives its patches. ok is false where one gives none.
func statedPatches(ctx context.Context, checks []*HeldCheck) (patches []SurfacePatch, ok bool) {
	for _, c := range checks {
		if err := c.Run(ctx); err != nil {
			if answered, _ := c.Answer(); !answered || !c.stated {
				return nil, false
			}
		}
		patches = append(patches, c.patches...)
	}
	return patches, true
}

// StatedPatches is SurfacePatches for a reader that needs a bound for every patch and can use a loose one: a check that
// refuses over a loose patch alone still gives its patches. ok is false where one gives none.
func StatedPatches(ctx context.Context, checks []*HeldCheck) (patches []SurfacePatch, ok bool) {
	return statedPatches(ctx, checks)
}

// StatedSurface is the largest bound of the patches of checks, loose ones included. ok is false where one has no bound.
func StatedSurface(ctx context.Context, checks []*HeldCheck) (bound float64, ok bool) {
	patches, ok := statedPatches(ctx, checks)
	for _, p := range patches {
		bound = max(bound, p.Bound)
	}
	return bound, ok
}

// SurfaceChecks is the checks of b that state patches, each patch once. A check that another one of b's stands for is left
// out here and stays in UnrunChecks, where a refusal it has given can be read before the other one has run.
func (b *Body) SurfaceChecks() []*HeldCheck { return SurfaceChecks(b.UnrunChecks()) }

// SurfaceChecks is those of checks that state patches, without the ones another of them stands for.
func SurfaceChecks(checks []*HeldCheck) []*HeldCheck {
	var out []*HeldCheck
	for _, c := range checks {
		if c.surface {
			out = append(out, c)
		}
	}
	if len(out) < 2 {
		return out
	}
	covered := standsFor(out)
	return slices.DeleteFunc(out, func(c *HeldCheck) bool {
		_, ok := covered[c]
		return ok
	})
}

// standsFor is the checks whose patches those of checks already include, directly or through a check they stand for. An
// operation of several steps assumes the checks of its earlier steps too, and the last one covers those only through the
// ones between.
func standsFor(checks []*HeldCheck) map[*HeldCheck]struct{} {
	out := map[*HeldCheck]struct{}{}
	for next := slices.Clone(checks); len(next) > 0; {
		c := next[len(next)-1]
		next = next[:len(next)-1]
		for _, f := range c.from {
			if _, seen := out[f]; !seen {
				out[f] = struct{}{}
				next = append(next, f)
			}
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

// ReadSurface has checks read under ctx, so that no later reading computes them without it. It reads every check: one
// that refuses does not stop a reader that states bounds (StatedSurface), which goes on to the next. A refusal is an
// answer: the only error is that of ctx.
func ReadSurface(ctx context.Context, checks []*HeldCheck) error {
	for _, c := range checks {
		_ = c.Run(ctx)
		if err := ctx.Err(); err != nil {
			return err
		}
	}
	return nil
}

// SurfacePatchesOf is SurfacePatches for the patches that want names, in the order of SurfaceEdges. It keeps checks
// unanswered, so a patch without a bound among the others is not noticed. Where the checks refuse over loose patches
// alone, loose reports it, and the patches come with the refusal: each of them has a bound.
func SurfacePatchesOf(ctx context.Context, checks []*HeldCheck, want []bool) (out []SurfacePatch, loose bool, err error) {
	var refusal error
	for _, c := range checks {
		mine := want[:len(c.edges)]
		want = want[len(c.edges):]
		if !slices.Contains(mine, true) {
			continue
		}
		patches, err := c.patchesOf(ctx, mine)
		if err != nil {
			if ctx.Err() != nil || len(patches) != len(mine) {
				return nil, false, err
			}
			for i, p := range patches {
				if mine[i] && !(p.Bound < math.Inf(1)) {
					return nil, false, err
				}
			}
			refusal = err
		}
		for i, p := range patches {
			if mine[i] {
				out = append(out, p)
			}
		}
	}
	return out, refusal != nil, refusal
}

func (c *HeldCheck) patchesOf(ctx context.Context, want []bool) ([]SurfacePatch, error) {
	if err := c.take(ctx); err != nil {
		return nil, err
	}
	defer c.release()
	if answered, err := c.Answer(); answered && (err == nil || c.stated) {
		return c.patches, c.refusalFor(c.patches, want, err) // Every patch has a bound, whatever the answer.
	}
	// Whether the whole check has refused says nothing here, or the answer would depend on who has read it before.
	patches, err := c.part(ctx, want)
	return patches, c.refusalFor(patches, want, err)
}

// refusalFor is the refusal err of a read that gave patches, for a reader of those that want names. A refusal over loose
// patches alone concerns that reader only where one of its own patches is loose, or where one of them is a patch the
// check read itself while one it stands for is loose: the check reads its own patches with those in the facets' bounds.
// A loose patch elsewhere is dropped, so that a read of the whole check, which refuses over it, changes no later answer.
// Every other refusal stays: one without patches for every edge is a missing bound or the caller's context.
func (c *HeldCheck) refusalFor(patches []SurfacePatch, want []bool, err error) error {
	if err == nil || len(patches) != len(want) {
		return err
	}
	inherited, own := false, false
	for i, p := range patches {
		switch {
		case want[i] && (p.Loose || !(p.Bound < math.Inf(1))):
			return err
		case i < c.own:
			inherited = inherited || p.Loose
		default:
			own = own || want[i]
		}
	}
	if inherited && own {
		return err
	}
	return nil
}

// PartialSurface reports whether one of checks does not list all its edges (HeldCheck.Partial).
func PartialSurface(checks []*HeldCheck) bool {
	return slices.ContainsFunc(checks, func(c *HeldCheck) bool { return c.Partial })
}

// SurfaceEdges lists where the patches of checks lie, without reading them.
func SurfaceEdges(checks []*HeldCheck) []SurfacePatch {
	var out []SurfacePatch
	for _, c := range checks {
		out = append(out, c.edges...)
	}
	return out
}

// quickSurface is what a quick reading says: whether every patch has a bound that is not loose, and the sum of their areas where ok is set.
type quickSurface struct {
	area float64
	ok   bool
}

// SetQuick gives c, which states patches, a cheaper reading of whether each of them has a bound that is not loose, and
// of a sum of areas that holds as the sum of their Area does. ok is false where it cannot tell. c calls it in turn with its other
// reads. It MUST be called before c is shared.
func (c *HeldCheck) SetQuick(read func(ctx context.Context) (area float64, ok bool)) { c.quick = read }

// readQuick is the answer of c's quick reading, which it makes on the first call. A canceled one is not kept.
func (c *HeldCheck) readQuick(ctx context.Context) quickSurface {
	if c.quick == nil {
		return quickSurface{}
	}
	if kept := c.quickly.Load(); kept != nil {
		return *kept
	}
	if c.take(ctx) != nil {
		return quickSurface{}
	}
	defer c.release()
	if kept := c.quickly.Load(); kept != nil {
		return *kept
	}
	var q quickSurface
	q.area, q.ok = c.quick(proofbound.WithWork(ctx, nil))
	if ctx.Err() != nil {
		return quickSurface{}
	}
	c.quickly.Store(&q)
	return q
}

// SurfaceBounded reports whether b is a Union whose box needs no patch (unionBox) and the quick reading of each of its
// surface checks bounds all their patches, none of them loosely, and the sum of the patches' areas then. The answer does not depend on whether
// someone has read the patches themselves.
func (b *Body) SurfaceBounded(ctx context.Context) (area float64, ok bool) {
	if _, ok := b.unionBox(); !ok {
		return 0, false
	}
	checks := b.SurfaceChecks()
	for i, c := range checks {
		q := c.readQuick(ctx)
		if !q.ok {
			return 0, false
		}
		if i == 0 {
			area = q.area // A sum with 0 would round up once more than the patches' own.
			continue
		}
		area = proofbound.AbsSumUpper(area, q.area)
	}
	return area, len(checks) > 0
}

// RunCheck is c.Run for the verification of b. A surface check of a body that SurfaceBounded answers for passes: the
// check refuses only over a patch without a bound or with a loose one, and there is none.
func (b *Body) RunCheck(ctx context.Context, c *HeldCheck) error {
	if c.surface {
		if _, ok := b.SurfaceBounded(ctx); ok {
			return nil
		}
	}
	return c.Run(ctx)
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
	if area, ok := b.SurfaceBounded(ctx); ok {
		return area
	}
	patches, ok := statedPatches(ctx, b.SurfaceChecks())
	if !ok {
		return 0
	}
	sum := 0.0
	for _, p := range patches {
		sum = proofbound.AbsSumUpper(sum, p.Area)
	}
	return sum
}

// MovedSurfaces returns checks with each one that states patches replaced by one that states them under place, which may
// stretch a length by stretch and round a point by round. pointRound bounds how far place's image of a point lies from
// its exact image; a moved patch's Radius takes the larger of its two ends' figures, because an end may be no vertex.
func MovedSurfaces(checks []*HeldCheck, place func(r3.Vec) r3.Vec, pointRound func(r3.Vec) float64,
	stretch, round float64) []*HeldCheck {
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
				radius := grow(p.Radius)
				if off := max(pointRound(p.A), pointRound(p.B)); off > 0 {
					radius = proofbound.AbsSumUpper(radius, off)
				}
				moved[k] = SurfacePatch{A: place(p.A), B: place(p.B), Radius: radius, Bound: grow(p.Bound),
					Area: proofbound.ProductUpper(proofbound.ProductUpper(p.Area, stretch), stretch), Loose: p.Loose}
			}
			return moved
		}
		out[i] = NewSurfaceCheck(move(c.edges), func(ctx context.Context, want []bool) ([]SurfacePatch, error) {
			if want == nil {
				err := c.Run(ctx)
				if answered, _ := c.Answer(); !answered || err != nil && !c.stated {
					return nil, err
				}
				return move(c.patches), err
			}
			patches, err := c.patchesOf(ctx, want)
			if patches == nil {
				return nil, err
			}
			return move(patches), err
		}, source)
		out[i].Partial, out[i].own = c.Partial, c.own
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
		if stated, ok := StatedSurface(ctx, m.Surface); ok {
			return max(m.Bound, stated), ctx.Err()
		}
		if m.LateReach == 0 {
			return math.MaxFloat64, ctx.Err() // Nothing states how far off the surface is.
		}
		return max(m.Bound, m.LateReach), ctx.Err()
	}
	bound := m.Bound
	for _, p := range patches {
		bound = max(bound, p.Bound)
	}
	return bound, nil
}

// SettledWide is b's WideBound for a reading of one edge or face: the one its builder stated, or the late one where a
// check that states patches refuses. A patch bounds how far apart the two whole boundaries lie, and says nothing of
// which edge or face a point belongs to, so a check that refuses over a loose patch alone widens these readings like
// any other refusal. It reads b's surface for that, on the first call. A canceled read answers the late one, which
// holds either way.
func (b *Body) SettledWide(ctx context.Context) *WideBound { return b.settledWide(ctx, false) }

// StatedWide is SettledWide for a reading of the whole boundary, which the patches of a check bound although one of them
// is loose (StatedSurface, SurfaceArea).
func (b *Body) StatedWide(ctx context.Context) *WideBound { return b.settledWide(ctx, true) }

func (b *Body) settledWide(ctx context.Context, stated bool) *WideBound {
	if b.Wide != nil {
		return b.Wide
	}
	if stated {
		if _, ok := b.SurfaceBounded(ctx); ok {
			return nil
		}
	}
	for _, c := range b.SurfaceChecks() {
		if c.Run(ctx) == nil {
			continue
		}
		if answered, _ := c.Answer(); stated && answered && c.stated {
			continue // Its patches all have a bound, and the readers of SurfaceBound state it.
		}
		if b.LateWide == nil {
			return &WideBound{Reach: math.MaxFloat64, Area: math.MaxFloat64}
		}
		return b.LateWide
	}
	return nil
}

// UnplacedWide is the widest bound the unplaced corners among vs state (VertexNote.Wide), nil where none of them is one.
// An edge or a face that ends at such a corner follows it: its true points lie within its own bound of the held ones, or
// within the corner's reach of the corner.
func UnplacedWide(vs ...*Vertex) *WideBound {
	var out *WideBound
	for _, v := range vs {
		if v == nil {
			continue
		}
		if w := v.WideBound(); w != nil && (out == nil || w.Reach > out.Reach) {
			out = w
		}
	}
	return out
}

// CornerWide is UnplacedWide for the corners of f.
func (f *Face) CornerWide() *WideBound {
	var out *WideBound
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			if ce.Edge == nil {
				continue
			}
			if w := UnplacedWide(ce.Edge.Start, ce.Edge.End); w != nil && (out == nil || w.Reach > out.Reach) {
				out = w
			}
		}
	}
	return out
}

// wideAtMost is a WideBound that holds for b whatever its surface checks answer, without a read: nil for a body that needs
// none. ok is false where b needs one and states none.
func (b *Body) wideAtMost() (w *WideBound, ok bool) {
	switch {
	case b.Wide != nil:
		return b.Wide, true
	case b.AssumesCorner():
		return nil, false
	case len(b.SurfaceChecks()) > 0:
		return b.LateWide, b.LateWide != nil
	}
	return nil, true
}
