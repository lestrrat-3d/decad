package exactcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// PlanePoint is an exact coordinate after dropping one plane axis.
type PlanePoint struct{ X, Y *big.Rat }

// PlaneContact carries one original triangle-pair contact into a plane scene.
// Coplanar contacts include the partner's complete directed outline.
type PlaneContact struct {
	Contact       int
	OtherTriangle int
	Kind          meshbool.ContactKind
	P0, P1        PlanePoint
	OtherOutline  [3]PlanePoint
}

// PlaneScene is a copied description of one source triangle and all of its
// contacts. Contact indices belong to the producing snapshot only.
type PlaneScene struct {
	SourceID                                 uint64
	Side, Triangle, DroppedAxis, Orientation int
	Outline                                  [3]PlanePoint
	Contacts                                 []PlaneContact
}

func planePoint(p proof.Xpt, axis int) PlanePoint {
	values := [3]*big.Int{p.X, p.Y, p.Z}
	var coords [2]*big.Rat
	n := 0
	for i := range 3 {
		if i == axis {
			continue
		}
		coords[n] = new(big.Rat).SetFrac(values[i], p.W)
		n++
	}
	return PlanePoint{X: coords[0], Y: coords[1]}
}

// Scene projects one triangle and every recorded contact using an exact
// invertible axis drop. It does not prove upstream intersection completeness.
func (s *Snapshot) Scene(ctx context.Context, side, index int) (PlaneScene, error) {
	var out PlaneScene
	if s == nil || ctx == nil {
		return out, fmt.Errorf("%w: invalid snapshot", decaderr.ErrUnsupported)
	}
	s.mu.RLock()
	defer s.mu.RUnlock()
	if s.closed || side < 0 || side > 1 || index < 0 || index >= len(s.shells[side].Triangles) {
		return out, fmt.Errorf("%w: invalid triangle", decaderr.ErrUnsupported)
	}
	shell := s.shells[side]
	ids := shell.Triangles[index]
	a, b, c := shell.Vertices[ids[0]], shell.Vertices[ids[1]], shell.Vertices[ids[2]]
	n := proof.Xcross(proof.Xsub(b, a), proof.Xsub(c, a))
	axis, sign := 0, n.X.Sign()
	if sign == 0 {
		axis, sign = 1, -n.Y.Sign()
	}
	if sign == 0 {
		axis, sign = 2, n.Z.Sign()
	}
	if sign == 0 {
		return out, fmt.Errorf("%w: degenerate triangle", decaderr.ErrUnsupported)
	}
	out = PlaneScene{SourceID: shell.SourceID, Side: side, Triangle: index, DroppedAxis: axis, Orientation: sign}
	for i, p := range [3]proof.Xpt{a, b, c} {
		out.Outline[i] = planePoint(p, axis)
	}
	for i, contact := range s.contacts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return PlaneScene{}, err
			}
		}
		own, other := contact.A, contact.B
		if side == 1 {
			own, other = other, own
		}
		if own != index {
			continue
		}
		item := PlaneContact{Contact: i, OtherTriangle: other, Kind: contact.Kind}
		if contact.Kind == meshbool.ContactRegion {
			partner := s.shells[1-side]
			for k, vertex := range partner.Triangles[other] {
				item.OtherOutline[k] = planePoint(partner.Vertices[vertex], axis)
			}
		} else {
			item.P0, item.P1 = planePoint(contact.P0, axis), planePoint(contact.P1, axis)
		}
		out.Contacts = append(out.Contacts, item)
	}
	if err := ctx.Err(); err != nil {
		return PlaneScene{}, err
	}
	return out, nil
}
