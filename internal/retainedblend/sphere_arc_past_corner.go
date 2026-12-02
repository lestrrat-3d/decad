package retainedblend

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// pastCornerTangent reads the direction in which G's boundary leaves the far vertex W of A's chain along L′ at a
// past-corner end i from the exact faces, where the held neighbour q′ of W in G's loop cannot show it (§4.6, "The
// cylinder's boundary past W"). It returns the run of G's loop from W to q_k, the first vertex past W decided below
// A, when the exact curve G ∩ F, F the sphere that meets A and G at W, provably stays below A from the exact corner
// W* to q_k's point. It is false wherever a step cannot decide; the caller then refuses as before.
//
//  1. W's held faces are exactly A, G and F, F a retained sphere that is exactly its record, and each run vertex
//     past W uses only G and F.
//  2. W* is the root of L′ ∩ F nearest the held W, L′ the line through the exact corner V along G's axis, with
//     rounding bound eW. The held W lies within β_W, the margin and eW of it, and the other root farther.
//  3. t = n_G × n_F at W*, its length sin φ the sine between G and F, oriented toward q_k, which lies farther along
//     t than its bound, eW and the margin.
//  4. No run vertex lies above A by more than its bound and the margin, or behind W* along t by more than its bound
//     and eW.
//     With k = 1/r_G + 1/R_F and c the run's farthest held vertex from W* plus its largest bound and eW, the window
//     L = (π/3)·c bounds the arc length, L·k ≤ (sin φ − 2eN)/4, σ = sin φ − 2eN − L·k bounds sin φ below over the
//     window, κ = k/σ bounds the curve's curvature, and the height h(s) ≤ s·h′ + κs²/2 from the exact corner, which
//     lies on A, is negative on (0, L] for h′ = n_A·t plus its rounding: L < −2h′/κ.
//  5. No facet of a face other than A, G and F comes within the run's reach of it (runClear).
func (w *work) pastCornerTangent(a sphereArc, i, wv, aFace int, fG faceLoops, li int, margin float64) ([]int, bool) {
	pe := a.perp[i]
	if pe == nil {
		return nil, false
	}
	faces := w.faceOfVertex()
	fs := faces[wv]
	if len(fs) != 3 || !fs[aFace] || !fs[fG.index] {
		return nil, false
	}
	fIdx := -1
	for f := range fs {
		if f != aFace && f != fG.index {
			fIdx = f
		}
	}
	cF, rF, ok := w.exactSphereFace(fIdx)
	if !ok {
		return nil, false
	}

	// The run of G's loop from W, away from A's chain, to the first vertex decided below A.
	loop := fG.loops[li]
	n := len(loop)
	at := indexIn(loop, wv)
	if at < 0 || n < 3 {
		return nil, false
	}
	step := 0
	for _, s := range []int{1, n - 1} {
		x := loop[(at+s)%n]
		if fx := faces[x]; len(fx) == 2 && fx[fG.index] && fx[fIdx] {
			if step != 0 {
				return nil, false
			}
			step = s
		}
	}
	if step == 0 {
		return nil, false
	}
	run := []int{wv}
	qk := -1
	for k := 1; k < n; k++ {
		x := loop[(at+k*step)%n]
		if fx := faces[x]; len(fx) != 2 || !fx[fG.index] || !fx[fIdx] {
			return nil, false
		}
		run = append(run, x)
		if a.height(w.verts[x]) < -(w.beta[x] + margin) {
			qk = x
			break
		}
	}
	if qk < 0 {
		return nil, false
	}

	// W*, the root of L′ ∩ F nearest the held W.
	held := w.verts[wv]
	v0 := a.ends[i].exact
	ax := pe.axis
	u := v0.Sub(cF)
	b := ax.Dot(u)
	// Where L′ misses F the root is NaN and every test below refuses.
	disc := math.Sqrt(b*b - (u.Dot(u) - rF*rF))
	sW := ax.Dot(held.Sub(v0))
	sNear, sFar := -b+disc, -b-disc
	if math.Abs(sFar-sW) < math.Abs(sNear-sW) {
		sNear, sFar = sFar, sNear
	}
	scale := a.scale + cF.Len() + rF + pe.g0.Len() + pe.rG + math.Abs(sNear)
	// disc = R_F·|a·n_F(W*)|: the root moves by the line's and the sphere's rounding over that sine. L′ is a generator
	// of G in A up to the axis' tilt eps: L′ leaves A by eps·|s| at s along it, and reaching A ∩ G from there along G
	// moves a point by that over the sine √(r_G² − z_G²)/r_G at which A cuts G. V's own tilt charge in eV is taken
	// again with the same factor.
	tiltAmp := pe.rG / math.Sqrt((pe.rG-math.Abs(pe.zG))*(pe.rG+math.Abs(pe.zG)))
	tilt := 2 * pe.eps * (math.Abs(sNear) + 2*pe.rG) * tiltAmp
	eW := (pe.eV + tilt + 64*ulp*scale) * (1 + 2*scale/disc)
	wStar := v0.Add(ax.Scale(sNear))
	betaW := w.beta[wv]
	if !(wStar.Sub(held).Len() <= betaW+margin+eW) || !(math.Abs(sFar-sNear) > 2*(betaW+margin+eW)) {
		return nil, false
	}

	// The tangent and its orientation toward q_k.
	nG, ok := a.outwardPerp(i, wStar).Normalize()
	if !ok {
		return nil, false
	}
	nF := wStar.Sub(cF).Scale(1 / rF)
	t := nG.Cross(nF)
	sinPhi := t.Len()
	kappa0 := 1/pe.rG + 1/rF
	// The normals at the true corner differ from those read at W* by eW·k and their rounding. Where sin φ ≤ 2·eN the
	// window test below refuses, and a zero sin φ makes the orientation test refuse on NaN.
	eN := eW*kappa0 + 64*ulp
	t = t.Scale(1 / sinPhi)
	pq := w.verts[qk].Sub(wStar)
	along := t.Dot(pq)
	if !(math.Abs(along) > w.beta[qk]+eW+margin) {
		return nil, false
	}
	if along < 0 {
		t = t.Scale(-1)
	}
	// The window: c bounds the distance from the true corner to the true point of every run vertex, and
	// win = (π/3)·c. Within a ball of radius win about the corner the normals turn by at most win·k, so
	// σ = sin φ − 2·eN − win·k ≥ 3/4 of its value at the corner bounds sin φ below, κ = k/σ bounds the curve's
	// curvature, κc ≤ 1/3, and the arc length to a point of the run is at most (2/κ)·asin(κc/2) ≤ win. A run vertex
	// decided above A, or behind the corner along t, refutes the run.
	reach, far := 0.0, 0.0
	for _, x := range run {
		reach = max(reach, w.beta[x])
		far = max(far, w.verts[x].Sub(wStar).Len())
		if a.height(w.verts[x]) > w.beta[x]+margin || t.Dot(w.verts[x].Sub(wStar)) < -(w.beta[x]+eW) {
			return nil, false
		}
	}
	c := far + reach + eW
	win := math.Pi / 3 * c
	if !(win*kappa0 <= (sinPhi-2*eN)/4) {
		return nil, false
	}
	kappa := kappa0 / (sinPhi - 2*eN - win*kappa0)
	// The tangent at the true corner lies within 2·eN/(sin φ − 2·eN) of t, which the window test has made positive:
	// slope bounds h′(0) from above.
	slope := a.n.Dot(t) + 2*eN/(sinPhi-2*eN)
	// h(s) ≤ s·slope + κs²/2 is negative on (0, win] exactly when win < −2·slope/κ, which also needs slope < 0.
	if !(win < -2*slope/kappa) {
		return nil, false
	}
	if !w.runClear(run, a.slack(), margin, aFace, fG.index, fIdx) {
		return nil, false
	}
	return run, true
}

// exactSphereFace returns the centre and radius of the held body's face numbered fi when it is a retained sphere
// that states no displacement and is exactly its record.
func (w *work) exactSphereFace(fi int) (r3.Vec, float64, bool) {
	var face *topo.Face
	for f, k := range w.faceIx {
		if k == fi {
			face = f
		}
	}
	if face == nil || !face.RetainedTag || face.TagDeparture != 0 {
		return r3.Vec{}, 0, false
	}
	if d, ok := faceDelta(face); !ok || d != 0 {
		return r3.Vec{}, 0, false
	}
	s, ok := face.Surface.(surfacegeom.Sphere)
	if !ok || sphereIsRecord(face, s) != nil {
		return r3.Vec{}, 0, false
	}
	r, err := s.Radius.In(units.Millimeter)
	if err != nil || !(r > 0) || math.IsInf(r, 0) || !proofbound.FiniteVec(s.Center) {
		return r3.Vec{}, 0, false
	}
	return s.Center, r, true
}
