package rimextension

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// settledIn is stock's payload with the surface patches that may reach into w, a window in the coordinates chart gives,
// taken into its vertex bounds (facetedrecord.SettledNear). The checks of the window and the bound of the edit read each
// facet's vertex bounds as the distance to its true face.
func settledIn(ctx context.Context, stock *topo.Body, w SourceWindow, chart func(r3.Vec) r3.Vec) (facetedrecord.Payload, bool, error) {
	slope := (w.Side1.Z - w.Side0.Z) / (w.Side1.X - w.Side0.X)
	// In these coordinates Z is the offset from the side line, as in w.
	off := func(v r3.Vec) r3.Vec {
		v = chart(v)
		return r3.Vec{X: v.X, Y: v.Y, Z: v.Z - w.Side0.Z - slope*(v.X-w.Side0.X)}
	}
	in := facetedrecord.InBox(r3.Vec{X: w.XMin, Y: w.YMin, Z: w.OffsetMin}, r3.Vec{X: w.XMax, Y: w.YMax, Z: w.OffsetMax})
	return facetedrecord.SettledNear(ctx, stock, func(p topo.SurfacePatch) bool {
		size := max(math.Abs(w.Side0.X), math.Abs(w.Side0.Z), math.Abs(w.Side1.X), math.Abs(w.Side1.Z))
		return in(topo.SurfacePatch{A: off(p.A), B: off(p.B), Radius: (p.Radius + 1e-12*size) * (1 + math.Abs(slope))})
	})
}

func sameChart(v r3.Vec) r3.Vec { return v }
