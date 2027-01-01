package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/opcommand"
)

// errNilBody is the refusal of a nil body, which a constructor with a body
// operand records, because the operation reports it right after the nil ctx
// check.
var errNilBody = fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)

// runCommand is the shared Do of every operation command
// (agent-docs/command-api-design.md §3). It consumes the command, refuses a
// nil ctx, returns a fault a constructor or method recorded, and only then
// calls run, which holds the operation's own gate order, build and commit.
// Every error except cancellation leaves tagged with kind. run gets a context
// that records the held checks the build assumes, for its result to inherit.
// A run that cannot read an exact record is run once more on meshes (runOnShapes).
//
// It is a root adapter because the tags it applies are root-owned: it calls
// operationError for the OperationKind and OperationError, and names a
// recorded subject in OperationSubject. The consumed flag and the recorded
// fault live in internal/opcommand.
//
// Each Do that calls it carries go:noinline: inlined into the wrapper of a
// method value, Do would leave the command's stack address in a heap object
// (agent-docs/command-api-design.md §3).
func runCommand[T any](ctx context.Context, s *opcommand.State, kind OperationKind,
	run func(context.Context) (T, error)) (T, error) {
	return runCommandOr(ctx, s, kind, run, nil)
}

// runCommandOr is runCommand with further forms of the operation, each run where every shape refuses the ones before it
// (orElse).
func runCommandOr[T any](ctx context.Context, s *opcommand.State, kind OperationKind,
	run func(context.Context) (T, error), others ...func(context.Context) (T, error)) (T, error) {
	var zero T
	if err := admitCommand(ctx, s, kind); err != nil {
		return zero, err
	}
	out, err := orElse(ctx, run, others...)
	if err != nil {
		return out, operationError(kind, err)
	}
	return out, nil
}

// runCommandEach is runCommand for an operation that runs several builds, each of which takes its own retries
// (runOnShapes): run is called once, so a retry of one build never changes what another reads.
func runCommandEach[T any](ctx context.Context, s *opcommand.State, kind OperationKind,
	run func(context.Context) (T, error)) (T, error) {
	var zero T
	if err := admitCommand(ctx, s, kind); err != nil {
		return zero, err
	}
	out, err := run(ctx)
	if err != nil {
		return out, operationError(kind, err)
	}
	return out, nil
}

// admitCommand consumes the command and returns the refusal that comes ahead of its run, tagged with kind.
func admitCommand(ctx context.Context, s *opcommand.State, kind OperationKind) error {
	if !s.Consume() {
		return operationError(kind, fmt.Errorf(`%w: build a new %s command to run it again`, ErrConsumed, kind))
	}
	if ctx == nil {
		return operationError(kind, fmt.Errorf(`%w: a nil context cannot control a %s command`, ErrDegenerate, kind))
	}
	if subject, err := s.Fault(); err != nil {
		return subjectError(kind, subject, err)
	}
	return nil
}

// subjectError tags err with kind and names subject — the constructor
// argument or method that recorded err — in each of its diagnostics that
// names no subject yet.
func subjectError(kind OperationKind, subject string, err error) error {
	tagged := operationError(kind, err)
	opErr, ok := tagged.(*OperationError)
	if !ok || subject == "" {
		return tagged
	}
	diagnostics := opErr.OperationDiagnostics()
	for i := range diagnostics {
		if diagnostics[i].Subject.Name == "" {
			diagnostics[i].Subject.Name = subject
		}
	}
	return &OperationError{err: err, diagnostics: diagnostics}
}

// subjectFault names subject, the method or constructor argument a stored value came from, in err, which
// the implementation returns untagged. An empty subject leaves err as it is: a
// composite that calls the implementation with a value it computed clears it
// (agent-docs/command-api-design.md §11).
func subjectFault(kind OperationKind, subject string, err error) error {
	if err == nil || subject == "" {
		return err
	}
	return subjectError(kind, subject, err)
}
