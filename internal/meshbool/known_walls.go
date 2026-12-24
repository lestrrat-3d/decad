package meshbool

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

type threadWallsKey struct{}

// ThreadWalls names the exact surface of each wall of a thread's groove by the role the wall was built under. The role
// stays with every piece of the wall that a Boolean keeps.
type ThreadWalls map[provenance.Ref]surfacegeom.Screw

// WithThreadWalls gives the mesh Booleans under ctx the exact surfaces of a groove's walls, which its faces do not state.
func WithThreadWalls(ctx context.Context, walls ThreadWalls) context.Context {
	return context.WithValue(ctx, threadWallsKey{}, walls)
}

// ThreadWallsOf returns the walls WithThreadWalls gave ctx, or nil.
func ThreadWallsOf(ctx context.Context) ThreadWalls {
	walls, _ := ctx.Value(threadWallsKey{}).(ThreadWalls)
	return walls
}

// SplitSurfaces names the exact surfaces that split faces are parts of.
type SplitSurfaces map[*topo.SplitFace]TrueSurface

type splitSurfacesKey struct{}

// WithSplitSurfaces gives the mesh Booleans under ctx the surfaces a cutter's split faces stand for. The surfaces hold
// where the cutter was built, so ctx must not reach a Boolean of a moved one.
func WithSplitSurfaces(ctx context.Context, surfaces SplitSurfaces) context.Context {
	return context.WithValue(ctx, splitSurfacesKey{}, surfaces)
}

// SplitSurfacesOf returns the surfaces WithSplitSurfaces gave ctx, or nil.
func SplitSurfacesOf(ctx context.Context) SplitSurfaces {
	surfaces, _ := ctx.Value(splitSurfacesKey{}).(SplitSurfaces)
	return surfaces
}
