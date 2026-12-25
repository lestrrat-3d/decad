package meshbool

import (
	"context"
	"math"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// depthFanout is how many consecutive entries of one level a depth block of
// the next level covers: level 0 covers facets, and each later level covers
// blocks of the level before it.
const depthFanout = 4

// everywhereBox contains every point, so PointBoxDist reads 0 against it.
var everywhereBox = [2]r3.Vec{
	{X: math.Inf(-1), Y: math.Inf(-1), Z: math.Inf(-1)},
	{X: math.Inf(1), Y: math.Inf(1), Z: math.Inf(1)},
}

// setDepthBlocks summarizes Boxes for depthBeyond's scan. Level 0 holds the
// union box of every run of depthFanout consecutive facet boxes, and each
// later level the union of every run of depthFanout consecutive blocks of the
// level before, up to a single block. A run holding a box that is not
// ordered (a NaN coordinate, or a low corner past the high one on an axis)
// gets everywhereBox. Every block contains the boxes it covers, so its
// PointBoxDist is no larger than theirs (agent-docs/evaluator-design.md §9).
// It then fills depthKappa (fillDepthKappa) for the depth threshold prune.
// prepareDepth calls it after the depth normals are filled, and a caller that
// changes Verts, Tris, Boxes or Norms afterwards must call it again.
func (bm *BoolMesh) setDepthBlocks() { bm.fillDepthBlocks(nil) }

// fillDepthBlocks is setDepthBlocks until stop ends it (depthStops). It reports
// whether it finished.
func (bm *BoolMesh) fillDepthBlocks(stop func() bool) bool {
	bm.depthLevels = nil
	level := bm.Boxes
	for len(level) > 1 {
		var done bool
		if level, done = unionRuns(level, depthFanout, stop); !done {
			return false
		}
		bm.depthLevels = append(bm.depthLevels, level)
	}
	return bm.fillDepthKappa(stop)
}

// depthTables holds the depth fields of one tessellation. The first depth
// search of any BoolMesh that shares it fills it, because most operands are
// never searched.
type depthTables struct {
	// building is held by the one search that fills the tables.
	building chan struct{}
	// filled is nil until the tables are complete.
	filled atomic.Pointer[depthFields]
}

type depthFields struct {
	levels [][][2]r3.Vec
	kappa  [][]float64
	norms  []r3.Vec
	reach  float64
}

func newDepthTables() *depthTables { return &depthTables{building: make(chan struct{}, 1)} }

// prepareDepth fills bm's depth fields, from the tables its tessellation shares
// where one of its meshes filled them before. Every depth search calls it before
// it reads them. Once ctx is done it stops building, or waiting for another
// search that builds, and leaves the fields empty and the tables to a later
// search: a scan without them gives the same answers from the facets alone, and
// reports the cancellation at its own first poll. It writes to bm, so one
// goroutine at a time may search bm.
func (bm *BoolMesh) prepareDepth(ctx context.Context) {
	t := bm.depth
	if t == nil || bm.depthNorms != nil {
		return
	}
	f := t.filled.Load()
	if f == nil {
		if f = t.fill(ctx, bm); f == nil {
			return
		}
	}
	bm.depthLevels, bm.depthKappa, bm.depthNorms, bm.depthReach = f.levels, f.kappa, f.norms, f.reach
}

// fill builds the tables from bm, or waits for the search that does. It returns
// nil once ctx is done.
func (t *depthTables) fill(ctx context.Context, bm *BoolMesh) *depthFields {
	if ctx.Err() != nil {
		return nil
	}
	select {
	case t.building <- struct{}{}:
	case <-ctx.Done():
		return nil
	}
	defer func() { <-t.building }()
	if f := t.filled.Load(); f != nil {
		return f
	}
	stop := func() bool { return ctx.Err() != nil }
	own := &BoolMesh{Verts: bm.Verts, Tris: bm.Tris, Norms: bm.Norms, Boxes: bm.Boxes}
	if !own.fillDepthNormals(stop) || !own.fillDepthBlocks(stop) {
		return nil
	}
	f := &depthFields{levels: own.depthLevels, kappa: own.depthKappa, norms: own.depthNorms, reach: own.depthReach}
	t.filled.Store(f)
	return f
}

// depthStops reports whether item i of a depth table build is one to poll at and
// stop, when not nil, ends the build there.
func depthStops(stop func() bool, i int) bool {
	return stop != nil && i%proofbound.WorkPollInterval == 0 && stop()
}

// unionRuns returns the union box of every run of size consecutive boxes, or
// everywhereBox for a run that holds a box boxOrdered rejects. It reports false
// when stop ended it.
func unionRuns(boxes [][2]r3.Vec, size int, stop func() bool) ([][2]r3.Vec, bool) {
	out := make([][2]r3.Vec, 0, (len(boxes)+size-1)/size)
	for start := 0; start < len(boxes); start += size {
		if depthStops(stop, start) {
			return nil, false
		}
		u := boxes[start]
		for _, box := range boxes[start:min(start+size, len(boxes))] {
			if !boxOrdered(box) {
				u = everywhereBox
				break
			}
			u = [2]r3.Vec{
				{X: math.Min(u[0].X, box[0].X), Y: math.Min(u[0].Y, box[0].Y), Z: math.Min(u[0].Z, box[0].Z)},
				{X: math.Max(u[1].X, box[1].X), Y: math.Max(u[1].Y, box[1].Y), Z: math.Max(u[1].Z, box[1].Z)},
			}
		}
		out = append(out, u)
	}
	return out, true
}

// boxOrdered reports whether box's low corner is at or below its high corner
// on every axis, which is false for a NaN coordinate.
func boxOrdered(box [2]r3.Vec) bool {
	return box[0].X <= box[1].X && box[0].Y <= box[1].Y && box[0].Z <= box[1].Z
}

// depthBlocksFit reports whether depthLevels has the shape setDepthBlocks
// gives a mesh of n facets.
func (bm *BoolMesh) depthBlocksFit(n int) bool {
	for _, level := range bm.depthLevels {
		n = (n + depthFanout - 1) / depthFanout
		if len(level) != n {
			return false
		}
	}
	return n <= 1
}

// depthScan is the running state of depthBeyond's facet scan: the rounded
// query point, the mesh, the bound and the running minimum. The remaining
// fields serve the depth threshold prune (depth_prune.go): whether it runs,
// the threshold t with its slack factors once computed, and whether the scan
// has passed over a box.
type depthScan struct {
	pf    r3.Vec
	other *BoolMesh
	b     float64
	best  float64

	prune  bool
	tdSet  bool
	td     float64
	a1, a2 float64
	passed bool
}

// scan runs CertifiedInteriorDepth's facet scan, in facet order with its box
// prune, and stops on the first facet whose distance lowers the running
// minimum to a value that settles p as no deeper than b. It returns that
// facet, or -1 when the scan ends unsettled with the definition's minimum in
// best. It descends the depth blocks when they fit the mesh, and scans the
// facets directly otherwise. With prune set and depthKappa fitting the
// blocks, it runs prunedBlock instead; a scan that ends with passed set has
// proven p deeper than b and leaves best above the threshold, and a scan the
// prune gives up on starts over without it.
func (s *depthScan) scan() int {
	n := len(s.other.Tris)
	top := len(s.other.depthLevels) - 1
	if top < 0 || !s.other.depthBlocksFit(n) {
		return s.facets(0, n)
	}
	if s.prune && s.other.depthKappaFit() {
		if i := s.prunedBlock(top, 0); i != depthScanRestart {
			return i
		}
		s.best, s.passed = math.Inf(1), false
	}
	return s.block(top, 0)
}

// block scans the facets block j of level covers, in facet order. A block
// whose PointBoxDist is already at or past the running minimum is passed
// over whole: every facet box it covers reads at least that distance, so the
// prune skips each of those facets and the minimum does not move.
func (s *depthScan) block(level, j int) int {
	if PointBoxDist(s.pf, s.other.depthLevels[level][j]) >= s.best {
		return -1
	}
	lo := j * depthFanout
	if level == 0 {
		return s.facets(lo, min(lo+depthFanout, len(s.other.Tris)))
	}
	for k := lo; k < min(lo+depthFanout, len(s.other.depthLevels[level-1])); k++ {
		if i := s.block(level-1, k); i >= 0 {
			return i
		}
	}
	return -1
}

// facets scans facets lo to hi-1 as CertifiedInteriorDepth's loop does.
func (s *depthScan) facets(lo, hi int) int {
	for i := lo; i < hi; i++ {
		if PointBoxDist(s.pf, s.other.Boxes[i]) >= s.best {
			continue
		}
		s.best = math.Min(s.best, depthFacetDistance(s.pf, TriCorners(s.other, i), s.other.depthNormal(i)))
		if s.best*(1-1e-12) <= s.b {
			return i
		}
	}
	return -1
}
