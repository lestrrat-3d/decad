package exactcut

import (
	"context"
	"fmt"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// Snapshot owns the ordered shell records and their triangle contacts. Source
// IDs are caller labels; the caller must separately authenticate producers.
type Snapshot struct {
	mu       sync.RWMutex
	closed   bool
	shells   [2]Shell
	contacts []Contact
}

// Capture copies both shells, scans the copies, and returns no partial result
// on error. Callers must keep the input stable until the call returns.
func Capture(ctx context.Context, a, b Shell) (*Snapshot, error) {
	if ctx == nil {
		return nil, fmt.Errorf("%w: nil context", decaderr.ErrUnsupported)
	}
	x, err := copyShell(ctx, a)
	if err != nil {
		return nil, err
	}
	y, err := copyShell(ctx, b)
	if err != nil {
		return nil, err
	}
	contacts, err := Scan(ctx, x, y)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return &Snapshot{shells: [2]Shell{x, y}, contacts: contacts}, nil
}

func copyShell(ctx context.Context, in Shell) (Shell, error) {
	return copyShellLimit(ctx, in, 100000)
}

func copyShellLimit(ctx context.Context, in Shell, triangleLimit int) (Shell, error) {
	if len(in.Triangles) > triangleLimit || len(in.Vertices) > 3*triangleLimit {
		return Shell{}, fmt.Errorf("%w: rational shell size limit", decaderr.ErrUnsupported)
	}
	out := Shell{SourceID: in.SourceID, Vertices: make([]proof.Xpt, len(in.Vertices)), Triangles: make([][3]int, len(in.Triangles))}
	for i, p := range in.Vertices {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return Shell{}, err
			}
		}
		if p.X == nil || p.Y == nil || p.Z == nil || p.W == nil || p.W.Sign() <= 0 {
			return Shell{}, fmt.Errorf("%w: invalid rational vertex", decaderr.ErrUnsupported)
		}
		for _, v := range []*big.Int{p.X, p.Y, p.Z, p.W} {
			if v.BitLen() > 4096 {
				return Shell{}, fmt.Errorf("%w: rational vertex width", decaderr.ErrUnsupported)
			}
		}
		out.Vertices[i] = clonePoint(p)
	}
	for i, tri := range in.Triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return Shell{}, err
			}
		}
		out.Triangles[i] = tri
	}
	return out, nil
}

// Authenticate compares a fresh ordered derivation with the captured records.
// The caller still must verify the real producer identities and revisions.
func (s *Snapshot) Authenticate(ctx context.Context, a, b Shell) error {
	if s == nil || ctx == nil {
		return fmt.Errorf("%w: invalid snapshot", decaderr.ErrUnsupported)
	}
	s.mu.RLock()
	defer s.mu.RUnlock()
	if s.closed {
		return fmt.Errorf("%w: closed snapshot", decaderr.ErrUnsupported)
	}
	for side, candidate := range [2]Shell{a, b} {
		fresh, err := copyShell(ctx, candidate)
		if err != nil {
			return err
		}
		old := s.shells[side]
		if fresh.SourceID != old.SourceID || len(fresh.Vertices) != len(old.Vertices) || len(fresh.Triangles) != len(old.Triangles) {
			return fmt.Errorf("%w: changed rational shell", decaderr.ErrUnsupported)
		}
		for i, p := range fresh.Vertices {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			q := old.Vertices[i]
			for _, pair := range [][2]*big.Int{{p.X, q.X}, {p.Y, q.Y}, {p.Z, q.Z}} {
				if new(big.Int).Mul(pair[0], q.W).Cmp(new(big.Int).Mul(pair[1], p.W)) != 0 {
					return fmt.Errorf("%w: changed rational vertex", decaderr.ErrUnsupported)
				}
			}
		}
		for i, tri := range fresh.Triangles {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			if tri != old.Triangles[i] {
				return fmt.Errorf("%w: changed directed triangle", decaderr.ErrUnsupported)
			}
		}
	}
	return ctx.Err()
}

// Contacts returns independent contact records. Triangle indices address the
// ordered shells captured by this snapshot, not another snapshot's triangles.
func (s *Snapshot) Contacts(ctx context.Context) ([]Contact, error) {
	if s == nil || ctx == nil {
		return nil, fmt.Errorf("%w: invalid snapshot", decaderr.ErrUnsupported)
	}
	s.mu.RLock()
	defer s.mu.RUnlock()
	if s.closed {
		return nil, fmt.Errorf("%w: closed snapshot", decaderr.ErrUnsupported)
	}
	out := make([]Contact, len(s.contacts))
	for i, c := range s.contacts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if c.Kind == meshbool.ContactPoint || c.Kind == meshbool.ContactSegment {
			c.P0, c.P1 = clonePoint(c.P0), clonePoint(c.P1)
		}
		out[i] = c
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return out, nil
}

// Triangle returns copied exact corners from one captured shell.
func (s *Snapshot) Triangle(ctx context.Context, side, index int) ([3]proof.Xpt, error) {
	var out [3]proof.Xpt
	if s == nil || ctx == nil {
		return out, fmt.Errorf("%w: invalid snapshot", decaderr.ErrUnsupported)
	}
	s.mu.RLock()
	defer s.mu.RUnlock()
	if s.closed || side < 0 || side >= len(s.shells) || index < 0 || index >= len(s.shells[side].Triangles) {
		return out, fmt.Errorf("%w: invalid triangle", decaderr.ErrUnsupported)
	}
	for i, vertex := range s.shells[side].Triangles[index] {
		out[i] = clonePoint(s.shells[side].Vertices[vertex])
	}
	if err := ctx.Err(); err != nil {
		return [3]proof.Xpt{}, err
	}
	return out, nil
}

// Close discards the captured shells and invalidates future reads.
func (s *Snapshot) Close() {
	if s == nil {
		return
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	s.closed = true
	s.shells = [2]Shell{}
	s.contacts = nil
}
