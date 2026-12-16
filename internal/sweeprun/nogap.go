package sweeprun

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sweepmemo"
)

// stagedHull is the coordinate hull of one body's staged vertices at one
// sample and the sample's deviation bound eta: every vertex's ideal position
// at the sample's fraction lies within eta of its staged one.
type stagedHull struct {
	lo, hi [3]proofarith.Dyadic
	eta    proofarith.Dyadic
}

func newStagedHull(verts []proofarith.DyV3, eta float64) (stagedHull, bool) {
	bound, ok := proofarith.DyOf(eta)
	if !ok || len(verts) == 0 {
		return stagedHull{}, false
	}
	h := stagedHull{lo: verts[0], hi: verts[0], eta: bound}
	for _, v := range verts[1:] {
		for axis := range 3 {
			if proofarith.DyCmp(v[axis], h.lo[axis]) < 0 {
				h.lo[axis] = v[axis]
			}
			if proofarith.DyCmp(v[axis], h.hi[axis]) > 0 {
				h.hi[axis] = v[axis]
			}
		}
	}
	return h, true
}

// samplesInsideSpans reports that both exact path spans hold the ideal
// positions PointDeviation measures a sample against, which provenNoGap
// needs. A screw path does not promise it: its span grows by the speed of the
// rounded angular rate while its samples turn at the exact quotient
// (sweeppath.PrepareMotion), so a span can miss a sample's ideal position.
func (r *rotationalPairSweep) samplesInsideSpans() bool {
	return r.planar && r.a.Path.Screw == nil && r.b.Path.Screw == nil
}

// storeStagedHulls records the two staged vertex sets of the sample at the
// exact fraction f, as PointDeviation returned them with their bounds.
func (r *rotationalPairSweep) storeStagedHulls(f *big.Rat, a []proofarith.DyV3, etaA float64,
	b []proofarith.DyV3, etaB float64) {
	if !r.samplesInsideSpans() {
		return
	}
	hullA, okA := newStagedHull(a, etaA)
	hullB, okB := newStagedHull(b, etaB)
	if !okA || !okB {
		return
	}
	if r.hulls == nil {
		r.hulls = map[string][2]stagedHull{}
	}
	r.hulls[sweepmemo.RatKey(f)] = [2]stagedHull{hullA, hullB}
}

// provenNoGap reports that sweepmemo.HullGap over the span [from, to] is nil,
// without the two exact CornerSpan builds it reads. A span's enclosure holds
// every vertex's ideal position at every instant of the span, so the staged
// hulls of a sample at either end bound the enclosure's hull ends from the
// inside. False means only that the samples do not show it: a non-planar
// pair, a screw path, an end with no sample at exactly that fraction, or
// hulls too far apart there.
func (r *rotationalPairSweep) provenNoGap(from, to *big.Rat) bool {
	if !r.samplesInsideSpans() || len(r.hulls) == 0 {
		return false
	}
	disp := proofarith.DyAdd(r.a.HeldDelta, r.b.HeldDelta)
	for _, f := range [2]*big.Rat{from, to} {
		if hulls, ok := r.hulls[sweepmemo.RatKey(f)]; ok && hullsWithin(hulls, disp) {
			return true
		}
	}
	return false
}

// hullsWithin reports that on every axis, in both directions, one sample's
// hulls show the gap between the two bodies' exact path hulls to be at most
// disp: for b past a, b's least ideal coordinate is at most lo_b + eta_b and
// a's greatest at least hi_a − eta_a, and likewise with a and b exchanged.
func hullsWithin(hulls [2]stagedHull, disp proofarith.Dyadic) bool {
	for axis := range 3 {
		for first := range 2 {
			low, high := hulls[first], hulls[1-first]
			gap := proofarith.DySubScalar(proofarith.DyAdd(low.lo[axis], low.eta),
				proofarith.DySubScalar(high.hi[axis], high.eta))
			if proofarith.DyCmp(gap, disp) > 0 {
				return false
			}
		}
	}
	return true
}
