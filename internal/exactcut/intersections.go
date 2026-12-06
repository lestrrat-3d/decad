// Package exactcut contains the private rational-shell Cut prerequisites.
package exactcut

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// Shell is borrowed for Scan. Each triangle indexes nondegenerate rational
// vertices. The caller authenticates the shell and keeps it stable during Scan.
type Shell struct {
	SourceID  uint64
	Vertices  []proof.Xpt
	Triangles [][3]int
}

// Contact identifies the source triangles and their exact intersection. A
// coplanar overlap names both complete triangles for a planar arrangement.
type Contact struct {
	A, B     int
	Kind     meshbool.ContactKind
	P0, P1   proof.Xpt
	Coplanar bool
}

type facet struct {
	x      [3]proof.Xpt
	n      proof.Xpt
	lo, hi [3]float64
}

func prepare(ctx context.Context, shell Shell) ([]facet, error) {
	return prepareLimit(ctx, shell, 100000)
}

func prepareLimit(ctx context.Context, shell Shell, triangleLimit int) ([]facet, error) {
	if len(shell.Triangles) > triangleLimit || len(shell.Vertices) > 3*triangleLimit {
		return nil, fmt.Errorf("%w: rational shell triangle limit", decaderr.ErrUnsupported)
	}
	for i, p := range shell.Vertices {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if p.X == nil || p.Y == nil || p.Z == nil || p.W == nil || p.W.Sign() <= 0 {
			return nil, fmt.Errorf("%w: invalid rational vertex", decaderr.ErrUnsupported)
		}
		for _, v := range []*big.Int{p.X, p.Y, p.Z, p.W} {
			if v.BitLen() > 4096 {
				return nil, fmt.Errorf("%w: rational vertex width", decaderr.ErrUnsupported)
			}
		}
	}
	out := make([]facet, len(shell.Triangles))
	for i, tri := range shell.Triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		f := &out[i]
		for j, id := range tri {
			if id < 0 || id >= len(shell.Vertices) {
				return nil, fmt.Errorf("%w: invalid triangle index", decaderr.ErrUnsupported)
			}
			f.x[j] = shell.Vertices[id]
			p := f.x[j].Vec()
			for k, c := range [3]float64{p.X, p.Y, p.Z} {
				lo, hi := math.Nextafter(c, math.Inf(-1)), math.Nextafter(c, math.Inf(1))
				if j == 0 || lo < f.lo[k] {
					f.lo[k] = lo
				}
				if j == 0 || hi > f.hi[k] {
					f.hi[k] = hi
				}
			}
		}
		f.n = proof.Xcross(proof.Xsub(f.x[1], f.x[0]), proof.Xsub(f.x[2], f.x[0]))
		if f.n.X.Sign() == 0 && f.n.Y.Sign() == 0 && f.n.Z.Sign() == 0 {
			return nil, fmt.Errorf("%w: degenerate rational triangle", decaderr.ErrUnsupported)
		}
	}
	return out, nil
}

// Scan enumerates triangle contacts without using held-mesh filters. It does
// not authenticate the shells, establish a closed boundary or perform a Cut.
// The outward float boxes enclose each rational vertex, including infinities.
// A coplanar overlap is returned as a pair of source triangles for Sketch.
func Scan(ctx context.Context, first, second Shell) ([]Contact, error) {
	if ctx == nil {
		return nil, fmt.Errorf("%w: nil context", decaderr.ErrUnsupported)
	}
	a, err := prepare(ctx, first)
	if err != nil {
		return nil, err
	}
	b, err := prepare(ctx, second)
	if err != nil {
		return nil, err
	}
	var out []Contact
	for i, x := range a {
		for j, y := range b {
			if j%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			separate := false
			for k := range 3 {
				if x.hi[k] < y.lo[k] || y.hi[k] < x.lo[k] {
					separate = true
					break
				}
			}
			if separate {
				continue
			}
			var sa, sb [3]int
			for k := range 3 {
				sa[k] = proof.XdotDiffSign(y.n, x.x[k], y.x[0])
				sb[k] = proof.XdotDiffSign(x.n, y.x[k], x.x[0])
			}
			span, err := meshbool.TriTriContactSpanCore([3]r3.Vec{}, [3]r3.Vec{}, x.x, y.x, x.n, y.n,
				nil, nil, &sa, &sb, false, r3.Vec{}, r3.Vec{}, false)
			if err != nil {
				return nil, err
			}
			if span.Kind == meshbool.ContactNone {
				continue
			}
			if len(out) >= 500000 {
				return nil, fmt.Errorf("%w: rational contact limit", decaderr.ErrUnsupported)
			}
			c := Contact{A: i, B: j, Kind: span.Kind, Coplanar: span.Coplanar}
			if span.Kind == meshbool.ContactPoint || span.Kind == meshbool.ContactSegment {
				c.P0, c.P1 = clonePoint(span.P0), clonePoint(span.P1)
			}
			out = append(out, c)
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return out, nil
}

func clonePoint(p proof.Xpt) proof.Xpt {
	return proof.Xpt{X: new(big.Int).Set(p.X), Y: new(big.Int).Set(p.Y), Z: new(big.Int).Set(p.Z), W: new(big.Int).Set(p.W)}
}
