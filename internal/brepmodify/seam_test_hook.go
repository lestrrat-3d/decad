package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

type seamTestKey struct{}

// SeamTestHook injects a scoped fault and observes junction checks in tests.
type SeamTestHook struct {
	Rewrite  func(*momentinput.Profile)
	Record   func(*prismrecord.CarrierRecord)
	Pair     func(int) (sectionrecord.CurveSegment, sectionrecord.CurveSegment, bool)
	Arc      func(int, bool)
	Junction func(int, bool, error)
}

// WithSeamTestHook confines a test fault to calls using the returned context.
func WithSeamTestHook(ctx context.Context, hook *SeamTestHook) context.Context {
	return context.WithValue(ctx, seamTestKey{}, hook)
}

func seamTestHookFrom(ctx context.Context) *SeamTestHook {
	hook, _ := ctx.Value(seamTestKey{}).(*SeamTestHook)
	return hook
}
