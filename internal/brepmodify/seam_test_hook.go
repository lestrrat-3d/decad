package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

type seamTestKey struct{}

// SeamTestHook injects a scoped fault and observes junction checks in tests.
type SeamTestHook struct {
	// Snap alters the rewritten profile before closeSeams snaps it.
	Snap func(*momentinput.Profile)
	// Rewrite alters the profile after closeSeams.
	Rewrite func(*momentinput.Profile)
	// Record alters the rewrite record before the seam gate reads it.
	Record func(*prismrecord.CarrierRecord)
	// Assemble alters the seam gate's inputs before it assembles junctions.
	Assemble func(*prismrecord.Payload, *momentinput.Profile, []map[int]*offset2d.Blend, *prismrecord.CarrierRecord)
	// Pair replaces the recorded curves at a junction.
	Pair func(int) (sectionrecord.CurveSegment, sectionrecord.CurveSegment, bool)
	// Arc observes each arc correspondence check.
	Arc func(int, bool)
	// Junction observes each junction check, the recorded section first.
	Junction func(denoted bool, index int, ok bool, err error)
}

// WithSeamTestHook confines a test fault to calls using the returned context.
func WithSeamTestHook(ctx context.Context, hook *SeamTestHook) context.Context {
	return context.WithValue(ctx, seamTestKey{}, hook)
}

func seamTestHookFrom(ctx context.Context) *SeamTestHook {
	hook, _ := ctx.Value(seamTestKey{}).(*SeamTestHook)
	return hook
}
