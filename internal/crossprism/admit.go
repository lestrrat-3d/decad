package crossprism

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Two coordinates are the same, or at least apart times the operands' reach from each other. An arc's recorded end is at
// a quarter of its circle where it is within snap times the reach of it.
const (
	apart = 0x1p-30
	snap  = 0x1p-46
)

// maxWalls bounds the walls of one outline.
const maxWalls = 256

// operand is one extrusion as the gates read it.
type operand struct {
	prism prismrecord.Payload
	walks []survey2d.SideWalk
	names [][]provenance.Ref // the walls' origins, then the two caps'
}

// Of reads a and b as two extrusions this package intersects (agent-docs/cross-extrusion-design.md §2). It reports
// false for every other pair, and an error only where ctx ends.
func Of(ctx context.Context, a, b *topo.Body) (Payload, bool, error) {
	p, ok := of(ctx, a, b)
	if err := ctx.Err(); err != nil {
		return Payload{}, false, err
	}
	return p, ok, nil
}

func of(ctx context.Context, a, b *topo.Body) (Payload, bool) {
	pa, okA := plain(a)
	pb, okB := plain(b)
	if !okA || !okB {
		return Payload{}, false
	}
	seat, ok := seatOf(pa, pb)
	if !ok {
		return Payload{}, false
	}
	first, okA := readOperand(ctx, a, pa)
	second, okB := readOperand(ctx, b, pb)
	if !okA || !okB {
		return Payload{}, false
	}
	g := gates{seat: seat}
	p, q, ok := g.outlines(first, second)
	if !ok {
		return Payload{}, false
	}
	out := Payload{Frame: pa.Frame, Xform: pa.Xform, V: seat.v, Names: slices.Concat(first.names, second.names)}
	if !g.combine(&out, p, q) {
		return Payload{}, false
	}
	out.Delta = g.delta
	return out, true
}

// plain reads a solid extrusion with exact levels, an exact outline and no hole.
func plain(b *topo.Body) (prismrecord.Payload, bool) {
	pp, ok := b.Payload.(prismrecord.Payload)
	if !ok || !b.Solid || pp.SurfaceResult || pp.InsetBlend || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		pp.ExactCarriers != nil || pp.Carriers != nil || pp.BlendCarriers != nil || pp.Rounded != nil ||
		len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) > maxWalls || !(pp.Z1 > pp.Z0) {
		return pp, false
	}
	for _, level := range []struct {
		denoted *big.Rat
		held    float64
	}{{pp.DenotedZ0(), pp.Z0}, {pp.DenotedZ1(), pp.Z1}} {
		if level.denoted == nil || math.IsInf(level.held, 0) || level.denoted.Cmp(exact(level.held)) != 0 {
			return pp, false
		}
	}
	return pp, true
}

func readOperand(ctx context.Context, b *topo.Body, pp prismrecord.Payload) (operand, bool) {
	o := operand{prism: pp}
	work := freeform.NewFreeformWork()
	raw := make([]survey2d.SideWalk, len(pp.Profile.Outer.Segments))
	for i, seg := range pp.Profile.Outer.Segments {
		w, err := boundarywalk.WalkOf(seg, work)
		if err != nil || !w.IsLine() && !w.IsCircular() {
			return o, false
		}
		raw[i] = survey2d.SideWalk{SegmentWalk: w, Segs: []int{i}}
	}
	var err error
	if o.walks, err = boundarywalk.CoalesceWalksBudget(raw, proofbound.NewWorkBudget(ctx)); err != nil || len(o.walks) == 0 {
		return o, false
	}
	byRole := topobuild.FacesByRole(b)
	roles := make([]string, 0, len(o.walks)+2)
	for _, w := range o.walks {
		roles = append(roles, fmt.Sprintf("side(0,%d)", w.Segs[0]))
	}
	for _, role := range append(roles, provenance.RoleCapStart, provenance.RoleCapEnd) {
		f := byRole[role]
		if f == nil {
			return o, false
		}
		o.names = append(o.names, slices.Clone(f.Origins))
	}
	return o, true
}

func exact(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }

// place is where a coordinate of an operand lies in the first one's frame: sign·x + off.
type place struct {
	sign int64
	off  *big.Rat
}

func (p place) of(x float64) *big.Rat {
	q := exact(x)
	if p.sign < 0 {
		q.Neg(q)
	}
	return q.Add(q, p.off)
}

// seat is how the second extrusion stands in the first one's frame.
type seat struct {
	v     int      // the first one's axis the second is swept along, 0 or 1
	axis  [3]int   // the first one's axis each axis of the second is parallel to
	place [3]place // where each of the second one's coordinates lies
	reach float64
}

// seatOf compares the stored axes exactly. The two frames must hold the same three directions up to sign, under
// placements that turn alike, so that one linear map carries both records.
func seatOf(a, b prismrecord.Payload) (seat, bool) {
	var s seat
	if a.Xform.Basis() != b.Xform.Basis() {
		return s, false
	}
	first, second := axes(a.Frame), axes(b.Frame)
	for j, d := range second {
		i := slices.IndexFunc(first[:], func(o r3.Vec) bool { return o == d || o == d.Scale(-1) })
		if i < 0 {
			return s, false
		}
		s.axis[j], s.place[j].sign = i, 1
		if first[i] != d {
			s.place[j].sign = -1
		}
	}
	if s.axis[2] == 2 || s.axis[0] == s.axis[1] || s.axis[0]+s.axis[1]+s.axis[2] != 3 {
		return s, false
	}
	s.v = s.axis[2]
	gap := [3]*big.Rat{}
	from, to := [3]float64{a.Frame.Origin().X, a.Frame.Origin().Y, a.Frame.Origin().Z},
		[3]float64{b.Frame.Origin().X, b.Frame.Origin().Y, b.Frame.Origin().Z}
	for i := range gap {
		gap[i] = new(big.Rat).Sub(exact(to[i]), exact(from[i]))
	}
	columns := [3][3]*big.Rat{}
	for i, d := range first {
		columns[i] = rats(d)
	}
	if ta, tb := a.Xform.Translation(), b.Xform.Translation(); ta != tb {
		basis := a.Xform.Basis()
		turn := [3][3]*big.Rat{rats(basis.EX), rats(basis.EY), rats(basis.EZ)}
		apply := func(x [3]*big.Rat) [3]*big.Rat {
			out := [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)}
			for c := range 3 {
				for r := range 3 {
					out[r].Add(out[r], new(big.Rat).Mul(turn[c][r], x[c]))
				}
			}
			return out
		}
		gap = apply(gap)
		for i := range columns {
			columns[i] = apply(columns[i])
		}
		qa, qb := rats(ta), rats(tb)
		for i := range gap {
			gap[i].Add(gap[i], new(big.Rat).Sub(qb[i], qa[i]))
		}
	}
	off, ok := solve(columns, gap)
	if !ok {
		return s, false
	}
	for j := range s.place {
		s.place[j].off = off[s.axis[j]]
		x, _ := s.place[j].off.Float64()
		s.reach = max(s.reach, math.Abs(x))
	}
	return s, true
}

func axes(f r3.Frame) [3]r3.Vec { return [3]r3.Vec{f.U(), f.V(), f.N()} }

func rats(v r3.Vec) [3]*big.Rat { return [3]*big.Rat{exact(v.X), exact(v.Y), exact(v.Z)} }

// solve returns x with Σ xᵢ·columns[i] = b, exactly.
func solve(columns [3][3]*big.Rat, b [3]*big.Rat) ([3]*big.Rat, bool) {
	var x [3]*big.Rat
	if b[0].Sign() == 0 && b[1].Sign() == 0 && b[2].Sign() == 0 {
		return [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)}, true
	}
	det := triple(columns[0], columns[1], columns[2])
	if det.Sign() == 0 {
		return x, false
	}
	for i := range x {
		c := columns
		c[i] = b
		x[i] = triple(c[0], c[1], c[2])
		x[i].Quo(x[i], det)
	}
	return x, true
}

func triple(a, b, c [3]*big.Rat) *big.Rat {
	sum := new(big.Rat)
	for i := range 3 {
		j, k := (i+1)%3, (i+2)%3
		minor := new(big.Rat).Mul(b[j], c[k])
		minor.Sub(minor, new(big.Rat).Mul(b[k], c[j]))
		sum.Add(sum, minor.Mul(minor, a[i]))
	}
	return sum
}
