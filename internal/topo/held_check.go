package topo

import (
	"context"
	"fmt"
	"slices"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// HeldCheck is a check of a held mesh that its builder left unrun, because its
// failure can only refuse the mesh (agent-docs/command-api-design.md §3.1).
// Verification runs it, and the answer is kept. It is safe for concurrent use.
type HeldCheck struct {
	// turn holds one token while a call runs the check. A channel, not a mutex,
	// so a caller waiting for another's run still answers its own cancellation.
	turn   chan struct{}
	run    func(context.Context) error // nil once the answer is kept
	answer atomic.Pointer[heldAnswer]
	// before lists the checks the first body to hold this one had inherited, nil
	// until InheritHeldChecks sees the check and never changed after. A body an
	// operation builds from that one inherits them too, ahead of this check. A
	// transient placement of its payload carries only the payload's own checks.
	before atomic.Pointer[[]*HeldCheck]
	// unproven marks a check of no mesh: the body's bounds assume a proof that nothing gave (NewUnprovenCheck).
	unproven bool
	// refusal is set when the builder already holds a refusal that no run of the check can lift (SetRefusal).
	refusal error
	// surface marks a check whose answer is also a value (NewSurfaceCheck), patches is that value, set before the answer is
	// kept, and from lists the checks it stands for.
	surface bool
	// stated says that the check refused over loose patches alone, so patches still holds a bound for every edge.
	stated bool
	// quick, where it is not nil, answers whether every patch has a bound that is not loose, without the bounds (SetQuick), and
	// quickly is its kept answer.
	quick   func(ctx context.Context) (area float64, ok bool)
	quickly atomic.Pointer[quickSurface]
	patches []SurfacePatch
	edges   []SurfacePatch
	from    []*HeldCheck
	// own is the index of the first edge the check reads itself: the ones before it are those of from, in order.
	own int
	// Partial says that edges lacks some of a surface check's edges, because the walk that lists them stopped. The check
	// then has no answer but a refusal, and a reader that asks for listed edges only must count it as refused.
	Partial bool
	// part reads the patches whose edges want names. Run and part take turns.
	part func(ctx context.Context, want []bool) ([]SurfacePatch, error)
	// onMesh marks a check of a mesh that the body's own geometry does not rest on (NewMeshCheck).
	onMesh bool
	// postponed is set once verification has judged the body and left the check to the mesh's first reader.
	postponed atomic.Bool
}

type heldAnswer struct{ err error }

// NewHeldCheck returns a check that run answers. run MUST read only immutable
// data and MUST return ctx.Err() when ctx is canceled.
func NewHeldCheck(run func(context.Context) error) *HeldCheck {
	return &HeldCheck{run: run, turn: make(chan struct{}, 1)}
}

// SetRefusal records that c will refuse: its builder found err and no run can lift it. It MUST be called before c is
// shared. It says that c cannot pass, not that err is what Verify reports, which the check's run still decides.
func (c *HeldCheck) SetRefusal(err error) { c.refusal = err }

// Refusal is a refusal c is known to give without a run: the one a completed run kept, or else the one SetRefusal
// recorded. It is nil when none is known. It lets a command that builds its own tools replace them before a result that
// is bound to be refused leaves it.
func (c *HeldCheck) Refusal() error {
	if _, err := c.Answer(); err != nil {
		return err
	}
	return c.refusal
}

// NewMeshCheck returns the check of a mesh that a payload makes on demand beside its exact record. Verification of the
// body postpones it (PostponeMeshCheck), and a body rebuilt from the record does not inherit it.
func NewMeshCheck(run func(context.Context) error) *HeldCheck {
	c := NewHeldCheck(run)
	c.onMesh = true
	return c
}

// read is Answer, after the run that verification postponed.
func (c *HeldCheck) read(ctx context.Context) (answered bool, err error) {
	if c.postponed.Load() {
		if err := c.Run(ctx); ctx.Err() != nil {
			return false, err
		}
	}
	return c.Answer()
}

// Run returns the kept answer, or runs the check and keeps its answer. An
// answer reached under a canceled ctx is not kept. While another call runs the
// check, Run waits for its answer or for ctx.
func (c *HeldCheck) Run(ctx context.Context) error {
	if err := c.take(ctx); err != nil {
		return err
	}
	defer c.release()
	if answered, err := c.Answer(); answered {
		return err
	}
	err := c.run(proofbound.WithWork(ctx, nil)) // the answer is kept, so no caller's budget may decide it
	if ctxErr := ctx.Err(); ctxErr != nil {
		return ctxErr
	}
	c.answer.Store(&heldAnswer{err: err})
	c.run = nil
	if err == nil {
		c.part = nil // A refusal keeps it: some of the patches may still have a bound (patchesOf).
	}
	return err
}

func (c *HeldCheck) take(ctx context.Context) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	select {
	case c.turn <- struct{}{}:
		return nil
	case <-ctx.Done():
		return ctx.Err()
	}
}

func (c *HeldCheck) release() { <-c.turn }

// Answer returns the kept answer without running the check. answered is false
// while no run has completed.
func (c *HeldCheck) Answer() (answered bool, err error) {
	kept := c.answer.Load()
	if kept == nil {
		return false, nil
	}
	return true, kept.err
}

// Moot reports whether verification leaves c unrun for the body whose checks
// are held: c's first holder inherited a check that held also lists, and that
// check has refused. The refusal answers for the body ahead of c, and for every
// other body an operation gave c to.
func (c *HeldCheck) Moot(held []*HeldCheck) bool {
	before := c.before.Load()
	return before != nil && slices.ContainsFunc(*before, func(b *HeldCheck) bool {
		_, err := b.Answer()
		return err != nil && slices.Contains(held, b)
	})
}

// HeldChecker is implemented by a payload whose builder leaves a check of its
// own held mesh unrun.
type HeldChecker interface {
	// HeldMeshCheck is that check, or nil on a payload with no check of its own.
	HeldMeshCheck() *HeldCheck
}

// UnrunChecks lists the checks b's geometry rests on that no operation ran: the
// ones it inherited, then its own payload's. A listed check may have been
// answered since.
func (b *Body) UnrunChecks() []*HeldCheck {
	checks := slices.Clip(b.HeldChecks)
	if c, ok := b.Payload.(HeldChecker); ok {
		if own := c.HeldMeshCheck(); own != nil {
			checks = append(checks, own)
		}
	}
	return checks
}

// ownMeshCheck is the check of a mesh b's payload makes on demand, or nil.
func (b *Body) ownMeshCheck() *HeldCheck {
	if c, ok := b.Payload.(HeldChecker); ok {
		if own := c.HeldMeshCheck(); own != nil && own.onMesh {
			return own
		}
	}
	return nil
}

// BodyChecks is UnrunChecks without the check of a mesh b makes on demand: the checks that b's own geometry rests on.
func (b *Body) BodyChecks() []*HeldCheck {
	own := b.ownMeshCheck()
	return slices.DeleteFunc(b.UnrunChecks(), func(c *HeldCheck) bool { return own != nil && c == own })
}

// PostponeMeshCheck leaves the check of a mesh b makes on demand to the first reader that rests on that mesh.
func (b *Body) PostponeMeshCheck() {
	if own := b.ownMeshCheck(); own != nil {
		own.postponed.Store(true)
	}
}

// MeshCheckPostponed reports whether verification left the check of a mesh b makes on demand to a reader and none has run it.
func (b *Body) MeshCheckPostponed() bool {
	own := b.ownMeshCheck()
	if own == nil || !own.postponed.Load() {
		return false
	}
	answered, _ := own.Answer()
	return !answered
}

// AssumedChecks collects the checks one modeling operation assumed to pass.
type AssumedChecks struct {
	mu     sync.Mutex
	checks []*HeldCheck
	// outer is the record of the operation that a trial is part of, or nil.
	outer *AssumedChecks
	// recipe is set by MarkMeshRecipe.
	recipe atomic.Bool
	// mayAsk is set by LetAskMeshRecipe.
	mayAsk atomic.Bool
	// booleans is set by MarkBooleanRecipe.
	booleans atomic.Bool
}

func (a *AssumedChecks) add(checks []*HeldCheck) {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.checks = appendNewChecks(a.checks, checks)
}

func (a *AssumedChecks) list() []*HeldCheck {
	a.mu.Lock()
	defer a.mu.Unlock()
	return slices.Clone(a.checks)
}

type assumedChecksKey struct{}

type verifyingKey struct{}

type meshChecksKey struct{}

// meshChecks records the checks of one mesh build, for the build's cache entry.
type meshChecks struct {
	AssumedChecks
	outer *meshChecks
}

// record adds checks to m and to every mesh build around it.
func (m *meshChecks) record(checks []*HeldCheck) {
	for ; m != nil; m = m.outer {
		m.add(checks)
	}
}

// WithMeshChecks returns the context one mesh is built under. taken lists the
// checks SettleMeshChecks was given during that build, so a cache of the mesh
// can settle them again for each later reader.
func WithMeshChecks(ctx context.Context) (context.Context, func() []*HeldCheck) {
	outer, _ := ctx.Value(meshChecksKey{}).(*meshChecks)
	m := &meshChecks{outer: outer}
	return context.WithValue(ctx, meshChecksKey{}, m), m.list
}

// WithAssumedChecks returns the context a modeling operation builds under:
// SettleHeldChecks then records the checks for the operation's result.
func WithAssumedChecks(ctx context.Context) context.Context {
	return context.WithValue(ctx, assumedChecksKey{}, new(AssumedChecks))
}

// WithoutAssumedChecks returns ctx for a question whose answer must hold by itself, asked inside a modeling operation.
func WithoutAssumedChecks(ctx context.Context) context.Context {
	return context.WithValue(ctx, assumedChecksKey{}, nil)
}

// WithTrialChecks returns a context whose checks are recorded apart from ctx's
// own until the returned function hands them over. A modeling operation uses it
// to try a construction it may drop, so that its result inherits no check of a
// mesh it does not rest on.
func WithTrialChecks(ctx context.Context) (context.Context, func()) {
	keep := func() {}
	trial := ctx
	if outer, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok {
		own := &AssumedChecks{outer: outer}
		trial = context.WithValue(trial, assumedChecksKey{}, own)
		keep = func() { outer.add(own.list()) }
	}
	if outer, _ := ctx.Value(meshChecksKey{}).(*meshChecks); outer != nil {
		own := new(meshChecks)
		trial = context.WithValue(trial, meshChecksKey{}, own)
		keepAssumed := keep
		keep = func() {
			keepAssumed()
			outer.record(own.list())
		}
	}
	return trial, keep
}

// AssumesChecks reports whether ctx is a modeling operation's, which leaves the
// checks of what it builds to verification.
func AssumesChecks(ctx context.Context) bool {
	_, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks)
	return ok
}

// MarkMeshRecipe records in ctx's modeling operation that it read the exact
// record of a body that also keeps the recipe of a mesh. It does nothing under
// any other context.
func MarkMeshRecipe(ctx context.Context) {
	a, _ := ctx.Value(assumedChecksKey{}).(*AssumedChecks)
	for ; a != nil; a = a.outer {
		a.recipe.Store(true)
	}
}

// ReadMeshRecipe reports whether MarkMeshRecipe was called in ctx's operation.
func ReadMeshRecipe(ctx context.Context) bool {
	a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks)
	return ok && a.recipe.Load()
}

// MarkBooleanRecipe records in ctx's modeling operation that it read the exact
// record of a body whose Booleans read its mesh. It does nothing under any
// other context.
func MarkBooleanRecipe(ctx context.Context) {
	a, _ := ctx.Value(assumedChecksKey{}).(*AssumedChecks)
	for ; a != nil; a = a.outer {
		a.booleans.Store(true)
	}
}

// ReadBooleanRecipe reports whether MarkBooleanRecipe was called in ctx's operation.
func ReadBooleanRecipe(ctx context.Context) bool {
	a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks)
	return ok && a.booleans.Load()
}

// LetAskMeshRecipe allows ctx's modeling operation to end itself and ask for a
// run on meshes. It does nothing under any other context.
func LetAskMeshRecipe(ctx context.Context) {
	if a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok {
		a.mayAsk.Store(true)
	}
}

// MayAskMeshRecipe reports whether LetAskMeshRecipe was called for ctx's
// operation, or for the one that ctx is a trial of.
func MayAskMeshRecipe(ctx context.Context) bool {
	a, _ := ctx.Value(assumedChecksKey{}).(*AssumedChecks)
	for ; a != nil; a = a.outer {
		if a.mayAsk.Load() {
			return true
		}
	}
	return false
}

// WithVerifying returns the context a verification reads under:
// SettleHeldChecks then runs the checks.
func WithVerifying(ctx context.Context) context.Context {
	return context.WithValue(ctx, verifyingKey{}, true)
}

// SettleHeldChecks is called before b's held mesh is read as embedded.
//
//   - A modeling operation records b's checks for its result to inherit.
//   - A verification runs all of them but the moot ones (HeldCheck.Moot) and
//     returns the first refusal.
//   - Any other reader runs none. It returns the first refusal a verification
//     has already found, and otherwise reads b as its operations built it. A
//     check that states patches (NewSurfaceCheck) refuses no such reader.
func SettleHeldChecks(ctx context.Context, b *Body) error {
	checks := b.UnrunChecks()
	if a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok {
		a.add(checks)
		return nil
	}
	verifying := ctx.Value(verifyingKey{}) != nil
	var refusal error
	for _, c := range checks {
		if c.surface && !verifying {
			continue // Its refusal widens what the reader states (SettledWide), read before or after this call.
		}
		var err error
		if verifying && !c.Moot(checks) {
			err = c.Run(ctx)
			if ctxErr := ctx.Err(); ctxErr != nil {
				return ctxErr
			}
		} else {
			_, err = c.Answer()
		}
		if refusal == nil {
			refusal = err
		}
	}
	return refusal
}

// SettleMeshChecks settles the checks of a mesh the caller is building or reading
// from a cache, which no body holds. A modeling operation records them for its result to inherit.
// Every other caller runs them, because no later verification could: the mesh
// states a proof that its caller asked for.
func SettleMeshChecks(ctx context.Context, checks []*HeldCheck) error {
	m, _ := ctx.Value(meshChecksKey{}).(*meshChecks)
	m.record(checks)
	if a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok {
		a.add(checks)
		return nil
	}
	for _, c := range checks {
		if err := c.Run(ctx); err != nil {
			return err
		}
	}
	return nil
}

// HeldChecksPending reports whether a reader outside a modeling operation reads
// b before verification answered all its checks. Such a reader states no proof
// that rests on them. A verification runs the checks itself, so none is pending
// for it. A moot check (HeldCheck.Moot) is not pending: verification never runs it.
// A check that verification postponed runs here.
func HeldChecksPending(ctx context.Context, b *Body) bool {
	if _, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok || ctx.Value(verifyingKey{}) != nil {
		return false
	}
	checks := b.UnrunChecks()
	return slices.ContainsFunc(checks, func(c *HeldCheck) bool {
		if c.surface {
			return false
		}
		answered, _ := c.read(ctx)
		return !answered && !c.Moot(checks)
	})
}

// HeldChecksPassed reports whether every check b's geometry rests on has
// passed, and returns the first refusal. It reads each check's answer and error
// together, so a verification that ends meanwhile cannot hide a refusal. A
// caller that states a proof of its own reads this in place of SettleHeldChecks.
// Inside a modeling operation the checks count as passed and are recorded; a
// verification runs them.
func HeldChecksPassed(ctx context.Context, b *Body) (bool, error) {
	return heldChecksPassed(ctx, b, false)
}

// heldChecksPassed is HeldChecksPassed. With stated, a surface check that refused over a loose patch alone counts as
// passed (RequireHeldChecksStated).
func heldChecksPassed(ctx context.Context, b *Body, stated bool) (bool, error) {
	if AssumesChecks(ctx) || ctx.Value(verifyingKey{}) != nil {
		err := SettleHeldChecks(ctx, b)
		return err == nil, err
	}
	passed := true
	var refusal error
	for _, c := range b.UnrunChecks() {
		answered, err := c.read(ctx)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return false, ctxErr
		}
		if !answered && c.surface {
			if err = c.Run(ctx); ctx.Err() != nil {
				return false, ctx.Err()
			}
			answered = true
		}
		if stated && c.surface && answered && err != nil && c.stated {
			err = nil // Every patch has a bound, and the caller's readings take it in.
		}
		passed = passed && answered && err == nil
		if refusal == nil {
			refusal = err
		}
	}
	return passed, refusal
}

// RequireHeldChecksPassed is the gate of a call that certifies an answer about
// bodies and has no undecided form to return: it returns the first refusal a
// check has given, and ErrUnsupported while one is unrun (HeldChecksPassed).
func RequireHeldChecksPassed(ctx context.Context, bodies ...*Body) error {
	return requireHeldChecks(ctx, false, bodies)
}

// RequireHeldChecksStated is RequireHeldChecksPassed for a call that only states how far apart surfaces lie, and reads
// every held mesh with the bounds of its surface patches taken in (Mesh.SurfaceBound, facetedrecord.Settled). A surface
// check that refused over a loose patch alone does not refuse such a call: each of its patches has a proven bound, and
// the answer states it.
func RequireHeldChecksStated(ctx context.Context, bodies ...*Body) error {
	return requireHeldChecks(ctx, true, bodies)
}

func requireHeldChecks(ctx context.Context, stated bool, bodies []*Body) error {
	passed := true
	for _, b := range bodies {
		ok, err := heldChecksPassed(ctx, b, stated)
		if err != nil {
			return err
		}
		passed = passed && ok
	}
	if !passed {
		return fmt.Errorf("%w: a body carries checks that only Document.Verify runs, and it has not run them",
			decaderr.ErrUnsupported)
	}
	return nil
}

// InheritHeldChecks gives produced every check its operation assumed and every
// check its sources rest on, except those already answered with a pass. A
// payload rebuilt from its record keeps its source's checks beside its own: its
// own check reads other triangles and does not answer them.
func InheritHeldChecks(ctx context.Context, produced *Body, sources []*Body) {
	// The sources' checks come first, ahead of the produced body's own: Verify reports the first failure, and a
	// defect a source already holds explains one the operation assumed.
	var checks []*HeldCheck
	if produced.RecordSources != nil {
		sources = produced.RecordSources
	}
	// A body whose mesh was built from its own records rests on nothing its sources' meshes hold.
	rebuilt, _ := produced.Payload.(interface{ BuiltFromRecords() bool })
	for _, source := range sources {
		produced.SharpWall = produced.SharpWall || source.SharpWall
		produced.SharpOuter = produced.SharpOuter || source.SharpOuter
		if rebuilt != nil && rebuilt.BuiltFromRecords() {
			continue
		}
		if produced.ownMeshCheck() != nil {
			checks = appendNewChecks(checks, source.BodyChecks()) // rebuilt from the record, not from a mesh
			continue
		}
		checks = appendNewChecks(checks, source.UnrunChecks())
	}
	if a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok {
		a.mu.Lock()
		checks = appendNewChecks(checks, a.checks)
		a.mu.Unlock()
	}
	for _, c := range checks {
		// Another body already holds c, so what produced inherits says nothing about c's other holders.
		c.before.CompareAndSwap(nil, new([]*HeldCheck))
	}
	own, _ := produced.Payload.(HeldChecker)
	checks = slices.DeleteFunc(checks, func(c *HeldCheck) bool {
		answered, err := c.Answer()
		if c.surface {
			return slices.ContainsFunc(produced.HeldChecks, func(k *HeldCheck) bool { return slices.Contains(k.from, c) })
		}
		return answered && err == nil || own != nil && c == own.HeldMeshCheck()
	})
	inherited := slices.Clone(checks)
	for _, c := range produced.HeldChecks {
		c.before.CompareAndSwap(nil, &inherited)
	}
	produced.HeldChecks = appendNewChecks(checks, produced.HeldChecks)
	widen(produced, sources)
}

func appendNewChecks(to, checks []*HeldCheck) []*HeldCheck {
	for _, c := range checks {
		if !slices.Contains(to, c) {
			to = append(to, c)
		}
	}
	return to
}
