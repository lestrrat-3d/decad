package revolvemesh

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// revolveCornerAxes holds the candidate axes RevolveVertexIsolated builds from
// one triangle and one of its corners: the two edge-fan axes and the chord
// axis. They depend on nothing but the triangle, the corner and delta.
type revolveCornerAxes struct {
	axes [3]*RevolveSepAxis
}

// axis builds a candidate only when the contact test reaches it. The two
// edge fans come first, followed by the chord between the opposite corners.
func (c *revolveCornerAxes) axis(k int, off *[2]RevolveOffset, normal RevolveSepAxis, e float64,
	cache *revolveAxisCache) RevolveSepAxis {
	if c.axes[k] == nil {
		c.axes[k] = cache.storeAxis(revolveCornerAxis(k, off, normal, e))
	}
	return *c.axes[k]
}

func revolveCornerAxis(k int, off *[2]RevolveOffset, normal RevolveSepAxis, e float64) RevolveSepAxis {
	if k < 2 {
		return revolveEdgeFanAxis(normal, off[k], e)
	}
	chord := RevolveOffsetOf(proofarith.DvSub(off[0].V, off[1].V), RevIvSubVec(off[0].F, off[1].F))
	return revolveEdgeFanAxis(normal, chord, e)
}

// revolveAxisCache memoises those axes, and each triangle's normal axis, for
// one RevolveContactAudit call, so a pole fan's triangles build them once
// rather than once per partner.
type revolveAxisCache struct {
	normal   []RevolveSepAxis
	normalOK []bool
	corners  [][3]*revolveCornerAxes
	// Slabs keep returned pointers stable without allocating every corner up front.
	spare     []revolveCornerAxes
	axisSpare []RevolveSepAxis
	// fans is certifiedRevolveFans' answer. A pair that shares only a vertex it
	// names needs no axis.
	fans []bool
}

// storeAxis gives each computed corner axis a stable slot in this audit's cache.
func (c *revolveAxisCache) storeAxis(axis RevolveSepAxis) *RevolveSepAxis {
	if len(c.axisSpare) == 0 {
		c.axisSpare = make([]RevolveSepAxis, 64)
	}
	slot := &c.axisSpare[0]
	*slot = axis
	c.axisSpare = c.axisSpare[1:]
	return slot
}

func newRevolveAxisCache(n int) *revolveAxisCache {
	return &revolveAxisCache{
		normal:   make([]RevolveSepAxis, n),
		normalOK: make([]bool, n),
		corners:  make([][3]*revolveCornerAxes, n),
	}
}

func (c *revolveAxisCache) normalAxis(i int, a *RevolveAuditTri, delta float64) RevolveSepAxis {
	if !c.normalOK[i] {
		c.normal[i] = RevolveNormalAxis(*a, delta)
		c.normalOK[i] = true
	}
	return c.normal[i]
}

func (c *revolveAxisCache) corner(i, at int) *revolveCornerAxes {
	if c.corners[i][at] == nil {
		if len(c.spare) == 0 {
			c.spare = make([]revolveCornerAxes, 64)
		}
		out := &c.spare[0]
		c.spare = c.spare[1:]
		c.corners[i][at] = out
	}
	return c.corners[i][at]
}

// auditRevolvePairCached is AuditRevolvePair with the vertex case reading
// both triangles' axes from cache.
func auditRevolvePairCached(data []RevolveAuditTri, tris [][3]int, shared [3]int, count, i, j int, delta float64,
	cache *revolveAxisCache) error {
	if count != 1 {
		return AuditRevolvePair(data, tris, shared, count, i, j, delta)
	}
	if cache.fans != nil && cache.fans[shared[0]] {
		return nil
	}
	if revolveVertexIsolated(&data[i], tris[i], &data[j], tris[j], shared[0], delta, cache, i) ||
		revolveVertexIsolated(&data[j], tris[j], &data[i], tris[i], shared[0], delta, cache, j) {
		return nil
	}
	return fmt.Errorf(`%w: revolve facets %d and %d do not provably meet only at the vertex they share`, decaderr.ErrUnsupported, i, j)
}
