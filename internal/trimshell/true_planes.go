package trimshell

import (
	"context"
	"errors"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/anasurf"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/trimgraph"
	"github.com/lestrrat-3d/r3"
)

// truePlanes holds, face by face, the planes the receiver really has (agent-docs/trim-graph-design.md, Component 6,
// "Walls whose tag is rounded"). A tag is the float image of the plane its feature recorded, and the bound of a cavity
// corner reaches the corner of the recorded planes.
type truePlanes struct {
	planes []anasurf.Enclosed
	exact  []bool // the tag holds the plane exactly
	// anyRounded is false when every tag holds its plane exactly: the planes the caller already has are then the true ones.
	anyRounded bool
}

// truePlanesOf reads the true plane of every face, from the face's TruePlane where it names the tag and from the face's
// own corners and their bounds otherwise.
func truePlanesOf(g trimgraph.Graph, tags []anasurf.Plane) (truePlanes, error) {
	out := truePlanes{planes: make([]anasurf.Enclosed, len(g.Faces)), exact: make([]bool, len(g.Faces))}
	for i, f := range g.Faces {
		tag, ok := f.PlaneTag()
		if !ok {
			return truePlanes{}, refuse("face %d is not a plane (trim TG3)", i)
		}
		truth := f.Node.TruePlane
		if truth.Unproven() {
			return truePlanes{}, refuse("the parts of face %d are not proven to share one plane (trim TG3)", i)
		}
		if !truth.Names(tag) {
			truth = facetedrecord.FaceTruePlane(tag, f.Node)
		}
		var err error
		if truth.Exact() {
			out.exact[i] = true
			out.planes[i], err = anasurf.Enclose(tags[i], tag.Frame.Origin())
		} else {
			out.anyRounded = true
			corners, ok := truth.Corners()
			if !ok {
				return truePlanes{}, refuse("the plane of face %d has no three corners (trim TG3)", i)
			}
			out.planes[i], err = anasurf.Through(corners, tags[i].N)
		}
		if err != nil {
			return truePlanes{}, refuse("the corners of face %d do not fix its plane (trim TG3): %w", i, err)
		}
	}
	return out, nil
}

// rounded returns the true plane of face i where the tag does not hold it exactly, else nil.
func (r truePlanes) rounded(i int) *anasurf.Enclosed {
	if r.exact[i] {
		return nil
	}
	return &r.planes[i]
}

// check proves the gate of Claim C1 for the true planes and returns a bound of every cavity corner that covers its distance
// from the corner they meet in. held holds the corners the tags meet in, and meets and bounds their enclosures and bounds.
// No bound falls, and each stays where all three planes of a corner are exact. What the tags already decided is decided
// again only where a rounded plane takes part.
func (r truePlanes) check(ctx context.Context, g trimgraph.Graph, meets []anasurf.Point, held []r3.Vec, bounds []float64,
	t *big.Rat) ([]float64, error) {
	out := append([]float64(nil), bounds...)
	for vi, v := range g.Vertices {
		a, b, c := v.Faces[0], v.Faces[1], v.Faces[2]
		at := meets[vi].Box
		known := r.exact[a] && r.exact[b] && r.exact[c]
		if !known {
			miss, err := anasurf.MeetNear(r.planes[a], r.planes[b], r.planes[c], t, held[vi])
			if errors.Is(err, anasurf.ErrSingular) {
				return nil, refuse("the recorded planes at %v are not proven to meet in one point (trim TG3)", v.Pos)
			}
			if err != nil {
				return nil, err
			}
			// The root of both squares is below neither: a later operation may read the tag for the plane, and Claim C2
			// needs both distances together.
			out[vi] = rootOfSquares(bounds[vi], anasurf.Radius(miss))
			near, ok := proofbound.IvVec3Of(held[vi])
			if !ok || proofbound.IsNonFinite(out[vi]) {
				return nil, refuse("the cavity vertex at %v has no finite bound (trim TG3)", v.Pos)
			}
			at = proofbound.IvVec3Add(near, miss)
		}
		for j := range g.Faces {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			if j == a || j == b || j == c || known && r.exact[j] {
				continue
			}
			if r.planes[j].Beyond(t, at).Hi.Sign() >= 0 {
				return nil, refuse("the cavity vertex at %v is not proven inside the offset of the recorded plane of face %d (trim TG6)",
					held[vi], j)
			}
		}
	}
	return out, nil
}

// rootOfSquares is an upper bound of the root of a*a + b*b.
func rootOfSquares(a, b float64) float64 {
	x, okX := proofbound.RatOf(a)
	y, okY := proofbound.RatOf(b)
	if !okX || !okY {
		return math.Inf(1)
	}
	return proofbound.RatSqrtUp(proofbound.RatAdd(new(big.Rat).Mul(x, x), new(big.Rat).Mul(y, y)))
}

// roundedDeparture bounds how far the stored plane (frame through origin) lies from the true plane p moved t inward: the
// distance of its origin, and the turn of its normal.
func roundedDeparture(p anasurf.Enclosed, frame r3.Frame, reversed bool, origin r3.Vec, t *big.Rat) (float64, error) {
	n, ok := ratNormal(frame.U(), frame.V())
	if !ok {
		return 0, errors.New("a frame vector is not finite")
	}
	if reversed {
		for k := range n {
			n[k].Neg(n[k])
		}
	}
	return p.Departure(t, n, origin)
}
