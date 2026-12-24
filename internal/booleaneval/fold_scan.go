package booleaneval

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/r3"
)

// foldScan holds the scan for a moved operand mesh that folds through itself,
// which one shifted attempt leaves until its gates have passed. The scan costs
// as much as the gates, and a retry's attempts are mostly refused there.
type foldScan struct {
	scan func() error // nil when no scan is left
}

type foldScanKey struct{}

// takeFoldScan returns the scan holder foldLast gave this attempt, nil when it
// gave none, and a context without it. The attempt keeps its context for the
// check it leaves to verification, and that check scans first.
func takeFoldScan(ctx context.Context) (context.Context, *foldScan) {
	fold, _ := ctx.Value(foldScanKey{}).(*foldScan)
	if fold == nil {
		return ctx, nil
	}
	return context.WithValue(ctx, foldScanKey{}, (*foldScan)(nil)), fold
}

func (f *foldScan) leave(scan func() error) { f.scan = scan }

// settle runs the scan left, if any, and returns errShiftDeclined when the
// moved mesh folds. It runs the scan once.
func (f *foldScan) settle() error {
	if f == nil || f.scan == nil {
		return nil
	}
	scan := f.scan
	f.scan = nil
	return scan()
}

// unscannedContactError is the contact refusal of an attempt whose moved mesh was
// not scanned for a fold.
type unscannedContactError struct {
	error
	fold *foldScan
}

func (u unscannedContactError) Unwrap() error { return u.error }

// growsAll reports whether shifts grow pieces and move none, as every attempt
// of growShifted does.
func growsAll(shifts map[int]pieceShift) bool {
	for _, sh := range shifts {
		if sh.Grow == 0 || sh.Move != (r3.Vec{}) {
			return false
		}
	}
	return len(shifts) > 0
}

// foldLast is attempt with the fold scan left until the gates have passed. The
// outcome is the one of an attempt that scans first, but for a contact refusal,
// which carries the scan: a caller that reads its contacts calls settleFold
// before it uses them, because a folded mesh declines the shift instead.
func foldLast(ctx context.Context, attempt func(context.Context, map[int]pieceShift) (Evaluation, error)) func(map[int]pieceShift) (Evaluation, error) {
	return func(shifts map[int]pieceShift) (Evaluation, error) {
		fold := &foldScan{}
		ev, err := attempt(context.WithValue(ctx, foldScanKey{}, fold), shifts)
		if err == nil || fold.scan == nil || errors.Is(err, errShiftDeclined) {
			return ev, err
		}
		if _, touch := errors.AsType[*meshbool.TouchContactError](err); touch {
			return ev, unscannedContactError{error: err, fold: fold}
		}
		if ferr := fold.settle(); ferr != nil {
			return Evaluation{}, ferr
		}
		return ev, err
	}
}

// settleFold runs the scan err left (foldLast), if any.
func settleFold(err error) error {
	if u, ok := errors.AsType[unscannedContactError](err); ok {
		return u.fold.settle()
	}
	return nil
}
