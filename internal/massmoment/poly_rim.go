package massmoment

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// PolyRimRecord is the piece between a straight-sided loop's chamfered rim and its two levels: the polygon Cap at CapZ,
// the polygon Side at SideZ and one flat quadrilateral between each pair of their edges. Both polygons run
// counterclockwise, and corner k of one joins corner k of the other. Delta bounds how far a point of the denoted piece's
// surface lies from the recorded one.
type PolyRimRecord struct {
	Embed       brepgeom.Embed
	Cap, Side   []sectionrecord.Point2
	CapZ, SideZ float64
	Delta       float64
	// Void says that the piece lies outside the body, as at a hole's rim.
	Void bool
}

// discs are the piece's two flat ends as faces that close the body's own faces without the chamfer, as RimRecord.discs.
func (r PolyRimRecord) discs() [2]FaceRecord {
	disc := func(corners []sectionrecord.Point2, z float64, outward bool) FaceRecord {
		var loop sectionrecord.LoopRecord
		for i, from := range corners {
			loop.Segments = append(loop.Segments,
				sectionrecord.LineSeg{Start: from, End: corners[(i+1)%len(corners)], TEnd: 1})
		}
		return FaceRecord{Embed: r.Embed, Z0: z, Z1: z, Outward: outward, Region: &momentinput.Profile{Outer: loop}}
	}
	up := (r.CapZ > r.SideZ) != r.Void
	return [2]FaceRecord{disc(r.Cap, r.CapZ, !up), disc(r.Side, r.SideZ, up)}
}

// moments integrates the piece about the origin of Embed's axes, along the axes Embed maps into.
func (r PolyRimRecord) moments(ctx context.Context) (Moments, error) {
	refuse := func() (Moments, error) {
		return Moments{}, fmt.Errorf("%w: a chamfered rim has no piece", decaderr.ErrUnsupported)
	}
	n := len(r.Cap)
	if n < 3 || len(r.Side) != n || r.SideZ == r.CapZ || !NonNegativeFinite(r.Delta) {
		return refuse()
	}
	// The lower polygon's corners come first, then the upper one's.
	low, high, z0, z1 := r.Side, r.Cap, r.SideZ, r.CapZ
	if z1 < z0 {
		low, high, z0, z1 = high, low, z1, z0
	}
	verts := make([]r3.Vec, 0, 2*n)
	for _, p := range low {
		verts = append(verts, r3.NewVec(p.U, p.V, z0))
	}
	for _, p := range high {
		verts = append(verts, r3.NewVec(p.U, p.V, z1))
	}
	// A fan closes a flat polygon whether or not it is convex: the signed tetrahedra outside it cancel.
	tris := make([][3]int, 0, 4*n-4)
	for i := 1; i+1 < n; i++ {
		tris = append(tris, [3]int{0, i + 1, i}, [3]int{n, n + i, n + i + 1})
	}
	for i := range n {
		j := (i + 1) % n
		tris = append(tris, [3]int{i, j, n + j}, [3]int{i, n + j, n + i})
	}
	budget := proofbound.NewWorkBudget(ctx)
	var origin r3.Vec
	scaled, scale, most, err := scaledVertices(budget, verts, origin)
	if err != nil {
		return Moments{}, err
	}
	// The sums keep each corner's terms until its last triangle and drop the corner there.
	sums := newTetraMoments(len(verts), tris)
	for _, tri := range tris {
		if err := budget.Step(); err != nil {
			return Moments{}, err
		}
		sums.add(scaled, tri)
	}
	volume, first, second := sums.moments(scale)
	if volume.Sign() <= 0 {
		return refuse()
	}
	// A displaced surface moves no point farther than the tubes about its triangles hold.
	_, moved, err := topo.AppendTubes(budget, nil, verts, tris, nil, r.Delta, 0)
	if err != nil {
		return Moments{}, err
	}
	coord := 0.0
	for i := range most {
		upper := proofbound.RatFloatUp(new(big.Rat).SetFrac(&most[i], scale))
		coord = math.Max(coord, upper)
	}
	e, reach := proofarith.FloatRat(moved), proofarith.FloatRat(proofbound.AbsSumUpper(coord, r.Delta))
	if e == nil || reach == nil {
		return refuse()
	}
	local := Moments{Volume: proofbound.IntervalWiden(proofbound.PointInterval(volume), e)}
	firstError := new(big.Rat).Mul(e, reach)
	secondError := new(big.Rat).Mul(firstError, reach)
	for i := range 3 {
		local.First[i] = proofbound.IntervalWiden(proofbound.PointInterval(first[i]), firstError)
		for j := i; j < 3; j++ {
			local.Second[i][j] = proofbound.IntervalWiden(proofbound.PointInterval(second[i][j]), secondError)
			local.Second[j][i] = local.Second[i][j]
		}
	}
	var linear [3][3]*big.Rat
	for i := range linear {
		for j := range linear[i] {
			linear[i][j] = new(big.Rat)
		}
	}
	for k, axis := range r.Embed.Axis {
		linear[axis][k].SetInt64(int64(r.Embed.Sign[k]))
	}
	return Transform(roundOut(local), linear), nil
}

// addTo adds the piece to a body's moments, or takes it off where it is a void.
func (r PolyRimRecord) addTo(ctx context.Context, body Moments) (Moments, error) {
	piece, err := r.moments(ctx)
	if err != nil {
		return Moments{}, err
	}
	if r.Void {
		return Sub(body, piece), nil
	}
	return Add(body, piece), nil
}

// Counterclockwise reverses both polygons where Cap runs clockwise, and keeps corner k of one joined to corner k of the
// other.
func (r PolyRimRecord) Counterclockwise() PolyRimRecord {
	area := 0.0
	for i, p := range r.Cap {
		q := r.Cap[(i+1)%len(r.Cap)]
		area += (p.U-r.Cap[0].U)*(q.V-r.Cap[0].V) - (q.U-r.Cap[0].U)*(p.V-r.Cap[0].V)
	}
	if area < 0 {
		r.Cap, r.Side = slices.Clone(r.Cap), slices.Clone(r.Side)
		slices.Reverse(r.Cap)
		slices.Reverse(r.Side)
	}
	return r
}
