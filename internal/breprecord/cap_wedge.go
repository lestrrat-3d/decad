package breprecord

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// BlendSource states a blended body as its receiver's record and the wedges the blend took away or filled, for point
// queries alone (agent-docs/point-containment-design.md §13). It is set only where the blend did nothing else.
type BlendSource struct {
	From   topo.Payload
	Wedges []CapWedge
}

// CapWedge is the band along edges of one loop of a planar face. Region is the face as the receiver had it, at Level along
// Frame's normal. The walls beside the edges leave the face square to it, toward Into (1 or -1) times the normal. Selected
// names the loop's blended segments, and nil is all of them. A chamfer reaches Dc along the face and Ds along the wall, and
// a Round one touches both at its radius Dc. Fills is set for a band in a concave corner.
type CapWedge struct {
	Frame        r3.Frame
	Region       momentinput.Profile
	Loop         int
	Selected     []bool
	Level        float64
	LevelDelta   float64
	Denoted      prismplacement.LevelDenotation
	Into         float64
	Dc, Ds       float64
	Round, Fills bool
}

// ExactLevel is the level the wedge's face denotes, or nil when no record proves it.
func (w CapWedge) ExactLevel() *big.Rat {
	return prismplacement.DenotedLevel(w.Level, w.LevelDelta, w.Denoted)
}

// KeepBlendSource sets source on the BRep record of the body just built from it.
func KeepBlendSource(ctx context.Context, body *topo.Body, source *BlendSource) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	built, ok := body.Payload.(Payload)
	if !ok {
		return fmt.Errorf("%w: the BRep build did not retain its payload", decaderr.ErrUnsupported)
	}
	built.PointQueryBlend = source
	body.Payload = built
	return nil
}
