package raster

import (
	"context"

	"github.com/lestrrat-3d/r3"
)

// KeptDepths holds the memory of one depth buffer, so that drawings made one
// after the other do not each need their own. Its owner releases it when the last
// of them is done. The zero value is ready for use. Drawings that run at the same
// time must not share one.
type KeptDepths struct {
	depths []float64
}

// DepthBuffer is [DepthBuffer] in the kept memory: the buffer stays valid until
// the next one is drawn there. A nil KeptDepths gives each buffer its own memory.
func (k *KeptDepths) DepthBuffer(ctx context.Context, verts []r3.Vec, tris [][3]int, proj Projection) ([]float64, error) {
	if err := checkMesh(verts, tris); err != nil {
		return nil, err
	}
	return draw(ctx, verts, tris, nil, Back, proj, nil, nil, k)
}

// buffer returns memory for n depths. It holds whatever the last drawing left in
// it, so the caller sets every depth that is read later, and the last drawing's
// buffer is no longer valid. A nil KeptDepths gives new memory each time.
func (k *KeptDepths) buffer(n int) []float64 {
	if k == nil {
		return make([]float64, n)
	}
	if len(k.depths) != n {
		k.depths = nil // not held beside the new one
		k.depths = make([]float64, n)
	}
	return k.depths
}

// Release lets the memory go.
func (k *KeptDepths) Release() { k.depths = nil }
