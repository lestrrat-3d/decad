package meshslice

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/meshbody"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// FrameCuts cuts the exact held mesh by the exact span of frame's U and V.
// A plane through a mesh vertex or a cut over 64 loops or 2048 edges is
// declined. Each returned vertex is exact.
func FrameCuts(ctx context.Context, verts []r3.Vec, tris [][3]int, frame r3.Frame) ([][][3]*big.Rat, bool, error) {
	normal := proofarith.DvCross(proofarith.DyVec(frame.U()), proofarith.DyVec(frame.V()))
	s := &exactSlicer{verts: verts, origin: proofarith.DyVec(frame.Origin()), normal: normal,
		cuts: make(map[edgeKey]exactCut)}
	above := make([]bool, len(verts))
	for i := range verts {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
		}
		side := s.distance(i).Sign()
		if side == 0 {
			return nil, false, nil
		}
		above[i] = side > 0
	}
	segments := make(map[edgeKey]segment)
	for ti, tri := range tris {
		if ti%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
		}
		var up, down edgeKey
		crossings := 0
		for k := range tri {
			a, b := tri[k], tri[(k+1)%3]
			if above[a] == above[b] {
				continue
			}
			crossings++
			if above[b] {
				up = keyOf(a, b)
			} else {
				down = keyOf(a, b)
			}
		}
		if crossings != 2 {
			continue
		}
		a, b, c := proofarith.DyVec(verts[tri[0]]), proofarith.DyVec(verts[tri[1]]), proofarith.DyVec(verts[tri[2]])
		if meshbody.IsDegenerate(tri, proofarith.DvCross(proofarith.DvSub(b, a), proofarith.DvSub(c, a))) {
			continue
		}
		if _, dup := segments[down]; dup {
			return nil, false, fmt.Errorf("%w: an edge starts two segments", ErrOpen)
		}
		segments[down] = segment{from: down, to: up}
	}
	chains, err := chain(ctx, segments)
	if err != nil {
		return nil, false, err
	}
	if len(chains) > 64 {
		return nil, false, nil
	}
	count := 0
	for _, keys := range chains {
		count += len(keys)
		if count > 2048 {
			return nil, false, nil
		}
	}
	loops := make([][][3]*big.Rat, len(chains))
	for i, keys := range chains {
		loops[i] = make([][3]*big.Rat, len(keys))
		for j, key := range keys {
			if j%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, false, err
				}
			}
			cut := s.cut(key)
			for axis := range 3 {
				loops[i][j][axis] = new(big.Rat).Quo(cut.q[axis].Rat(), cut.w.Rat())
			}
		}
	}
	return loops, true, nil
}
