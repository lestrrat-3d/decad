package booleaneval

import (
	"context"
	"sync"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// preparedKey carries the preparedMeshes of one evaluation.
type preparedKey struct{}

// preparedMeshes keeps the exact lift of the two operand meshes that the
// attempts of one evaluation read last. A retry often reads the same mesh
// again, and the lift depends on nothing but the mesh. close drops both, so a
// check that keeps the evaluation's context keeps no mesh with it.
type preparedMeshes struct {
	mu     sync.Mutex
	last   [2]preparedOperand // the most recent first
	closed bool
}

type preparedOperand struct {
	mesh     *topo.Mesh
	prepared meshbool.Prepared
}

// withPreparedMeshes returns a context whose attempts share prepared operands
// until the returned function is called.
func withPreparedMeshes(ctx context.Context) (context.Context, func()) {
	p := &preparedMeshes{}
	return context.WithValue(ctx, preparedKey{}, p), p.close
}

func (p *preparedMeshes) close() {
	p.mu.Lock()
	defer p.mu.Unlock()
	p.last, p.closed = [2]preparedOperand{}, true
}

func (p *preparedMeshes) find(m *topo.Mesh) (meshbool.Prepared, bool) {
	p.mu.Lock()
	defer p.mu.Unlock()
	if p.last[1].mesh == m {
		p.last[0], p.last[1] = p.last[1], p.last[0]
	}
	return p.last[0].prepared, p.last[0].mesh == m
}

func (p *preparedMeshes) keep(m *topo.Mesh, prepared meshbool.Prepared) {
	p.mu.Lock()
	defer p.mu.Unlock()
	if p.closed || p.last[0].mesh == m {
		return
	}
	p.last[0], p.last[1] = preparedOperand{mesh: m, prepared: prepared}, p.last[0]
}

// preparedMesh is meshbool.PrepContext of m, shared between the attempts of
// ctx's evaluation.
func preparedMesh(ctx context.Context, m *topo.Mesh, src []int) (*meshbool.BoolMesh, error) {
	p, _ := ctx.Value(preparedKey{}).(*preparedMeshes)
	if p != nil {
		if prepared, ok := p.find(m); ok {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			return prepared.Mesh(src), nil
		}
	}
	bm, err := meshbool.PrepContext(ctx, m.Vertices, m.Triangles, src)
	if err != nil {
		return nil, err
	}
	if p != nil {
		p.keep(m, bm.Prepared())
	}
	return bm, nil
}
