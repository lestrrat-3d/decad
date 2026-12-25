package revolveboretess

import (
	"context"
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// capPlane is a plane close to a mesh's caps, with a cap's own height left open: the coordinate named by axis falls by
// slope along the two others, in project's order. It carries no claim. capsClear measures the held corners against it.
type capPlane struct {
	axis  int
	slope [2]float64
}

// newCapPlane reads the direction of a cap from the normal of its sweep.
func newCapPlane(normal r3.Vec, axis int) capPlane {
	along := [3]float64{normal.X, normal.Y, normal.Z}[axis]
	flat := project(normal, axis)
	return capPlane{axis: axis, slope: [2]float64{flat.U / along, flat.V / along}}
}

// height is the point's height over the plane through the origin, and a bound on its rounding.
func (p capPlane) height(v r3.Vec) (float64, float64) {
	at, along := project(v, p.axis), [3]float64{v.X, v.Y, v.Z}[p.axis]
	u, w := float64(p.slope[0]*at.U), float64(p.slope[1]*at.V)
	return along + u + w, 0x1p-50*(math.Abs(along)+math.Abs(u)+math.Abs(w)) + 0x1p-1000
}

// capClear reports whether one planar face of a closed mesh neither meets itself nor anything else of the mesh, except
// where facets share corners, for the held corners and for every other place of them within delta. False proves nothing.
//
// agent-docs/coplanar-contact-design.md §29.6 holds the argument, and names the four figures: width, reach, wave, rise.
func capClear(ctx context.Context, mesh *topo.Mesh, face *topo.Face, plane capPlane, delta float64) (bool, error) {
	rims, err := capRims(mesh, face)
	if err != nil {
		return false, ctx.Err()
	}
	// station numbers the corners on the rims from one, and next follows the rims.
	station := make([]int32, len(mesh.Vertices))
	var pts []tessellation.SectionPoint
	var next []int32
	loops := make([][]int, len(rims))
	base, wave := 0.0, 0.0
	for i, rim := range rims {
		first := int32(len(pts))
		loops[i] = make([]int, len(rim))
		for k, v := range rim {
			at := project(mesh.Vertices[v], plane.axis)
			height, slack := plane.height(mesh.Vertices[v])
			if len(pts) == 0 {
				base = height
			}
			wave = math.Max(wave, proofarith.NextUp(math.Abs(height-base))+slack)
			loops[i][k] = len(pts)
			pts = append(pts, tessellation.SectionPoint{U: at.U, V: at.V})
			next = append(next, first+int32((k+1)%len(rim))+1)
			station[v] = int32(len(pts))
		}
	}

	turn, width, reach := 0.0, math.Inf(1), 0.0
	for i, tri := range mesh.Triangles {
		if mesh.Source[i] != face {
			continue
		}
		var at [3]tessellation.SectionPoint
		for k, v := range tri {
			if station[v] == 0 {
				return false, nil
			}
			at[k] = pts[station[v]-1]
		}
		sign, least, longest := cornerWidth(at[0], at[1], at[2])
		if sign == 0 || turn != 0 && sign != turn {
			return false, nil
		}
		turn, width, reach = sign, math.Min(width, least), math.Max(reach, longest)
	}
	outlines := 0
	for _, loop := range loops {
		switch loopTurn(pts, loop) * turn {
		case 1:
			outlines++
		case 0:
			return false, nil
		}
		for k := range loop {
			width = math.Min(width, chordOpening(pts[loop[k]], pts[loop[(k+1)%len(loop)]], pts[loop[(k+2)%len(loop)]]))
		}
	}
	if outlines != 1 || !(width > 16*delta) || math.IsInf(width, 0) {
		return false, nil
	}
	width, err = tessellation.SectionSpacing(ctx, pts, loops, width)
	if err != nil {
		return false, err
	}
	if !(width > 16*delta) {
		return false, nil
	}

	// From here on the figures hold for every place of the corners within delta.
	sway := proofbound.ProductUpper(proofbound.AbsSumUpper(1, plane.slope[0], plane.slope[1]), delta)
	width = proofarith.NextDown(width - 4*delta)
	reach = proofbound.AbsSumUpper(reach, 2*delta)
	wave = proofbound.AbsSumUpper(wave, sway)
	square := proofarith.NextDown(width * width)
	rise := proofarith.NextUp(proofbound.ProductUpper(4*wave, reach) / square)
	if !(square > 0) || proofbound.IsNonFinite(rise) {
		return false, nil
	}

	// The outside of the face is where its facets' normals point. Dropping the middle coordinate mirrors the plane.
	out := turn
	if plane.axis == 1 {
		out = -turn
	}
	for i, tri := range mesh.Triangles {
		if mesh.Source[i] == face {
			continue
		}
		var on []int
		for _, v := range tri {
			if station[v] != 0 {
				on = append(on, v)
			}
		}
		if len(on) == 3 {
			return false, nil
		}
		if len(on) == 2 {
			a, b := station[on[0]], station[on[1]]
			if next[a-1] != b && next[b-1] != a {
				return false, nil
			}
		}
		for _, v := range tri {
			if station[v] != 0 {
				continue
			}
			height, slack := plane.height(mesh.Vertices[v])
			fall := proofarith.NextDown(proofarith.NextDown(out*(base-height)) - proofbound.AbsSumUpper(slack, wave, sway))
			if !(fall > 0) {
				return false, nil
			}
			from := project(mesh.Vertices[v], plane.axis)
			for _, rim := range on {
				to := pts[station[rim]-1]
				run := proofbound.AbsSumUpper(chordUpper(from.U-to.U, from.V-to.V), 2*delta)
				if !(proofbound.ProductUpper(rise, run) < fall) {
					return false, nil
				}
			}
		}
	}
	return true, ctx.Err()
}

// chordUpper bounds the length of a chord from above, given its rounded components.
func chordUpper(u, v float64) float64 {
	return float64(math.Hypot(u, v)*(1+0x1p-49)) + 0x1p-1000
}

// cornerWidth returns the turn of the triangle a, b, c, or zero where rounding hides it, a lower bound on its least
// altitude, and an upper bound on its longest side.
func cornerWidth(a, b, c tessellation.SectionPoint) (turn, least, longest float64) {
	left, right := float64((b.U-a.U)*(c.V-a.V)), float64((b.V-a.V)*(c.U-a.U))
	double := left - right
	sure := math.Abs(double) - 0x1p-50*(math.Abs(left)+math.Abs(right)) - 0x1p-1000
	longest = math.Max(chordUpper(b.U-a.U, b.V-a.V), math.Max(chordUpper(c.U-b.U, c.V-b.V), chordUpper(a.U-c.U, a.V-c.V)))
	if !(sure > 0) || math.IsInf(longest, 0) {
		return 0, 0, longest
	}
	return math.Copysign(1, double), float64(sure/longest) * (1 - 0x1p-50), longest
}

// chordOpening is a lower bound on how far two chords a-p and p-b are from folding onto each other: the shorter one's
// length where they turn by a right angle or less, and else the width of the triangle they span.
func chordOpening(a, p, b tessellation.SectionPoint) float64 {
	u, v := float64((a.U-p.U)*(b.U-p.U)), float64((a.V-p.V)*(b.V-p.V))
	if u+v < -0x1p-50*(math.Abs(u)+math.Abs(v)) {
		return math.Min(math.Hypot(a.U-p.U, a.V-p.V), math.Hypot(b.U-p.U, b.V-p.V)) * (1 - 0x1p-49)
	}
	_, least, _ := cornerWidth(a, p, b)
	return least
}

// loopTurn is the sign of the area a loop runs round, or zero where rounding hides it.
func loopTurn(pts []sectionrecord.Point2, loop []int) float64 {
	sum, size, from := 0.0, 0.0, pts[loop[0]]
	for i := 1; i+1 < len(loop); i++ {
		a, b := pts[loop[i]], pts[loop[i+1]]
		left, right := float64((a.U-from.U)*(b.V-from.V)), float64((a.V-from.V)*(b.U-from.U))
		sum, size = sum+(left-right), size+math.Abs(left)+math.Abs(right)
	}
	if !(math.Abs(sum) > float64(len(loop)+8)*0x1p-50*size+0x1p-990) {
		return 0
	}
	return math.Copysign(1, sum)
}
