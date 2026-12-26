package stackedbrep

import (
	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/r3"
)

// Level is one held stack level and its axial displacement.
type Level struct {
	Held, Delta float64
}

// FaceRecord is one assembled BRep face before the root payload validates it.
type FaceRecord struct {
	Frame            r3.Frame
	Region           *brepgeom.Profile
	Outward          bool
	Sweep            r3.Vec
	Wall             CurveSegment
	Z0, Z1           float64
	Z0Delta, Z1Delta float64
	Side0, Side1     []brepgeom.Split
	Delta            float64
	// Carrier is the circle a swept circular face was cut from, as every
	// operand that contributed to it recorded it. Its Radius is zero on any
	// other face, and where a segment's radius is only a rounded reading or
	// one circle stands for several.
	Carrier brepgeom.CircleCarrier
	// Line is the whole line a slanted wall was cut from, as an operand recorded
	// it, walked the way Wall is. nil on any other face.
	Line *LineSeg
	// Rim0Cuts and Rim1Cuts are the vertices inside a circular wall's rims
	// (Engine.SplitByLevel).
	Rim0Cuts, Rim1Cuts []Point2
}

// pieceKey names one swept wall piece by carrier, ends and walk direction.
type pieceKey struct {
	c        Carrier
	from, to Point2
	ccw      bool
	forward  bool
	closed   bool
}

// markPieceEnds marks, for SplitByLevel, each end of a curved or oblique wall
// piece as a vertex at a level where the piece starts or stops: the walls beside
// it there are other pieces, and the side line they share is cut at that level.
func (b *Engine) markPieceEnds() error {
	type piece struct {
		key  pieceKey
		unit Unit
	}
	slabs := make([]map[pieceKey]piece, len(b.SlabLoops))
	for k, loops := range b.SlabLoops {
		slabs[k] = map[pieceKey]piece{}
		for _, loop := range loops {
			for _, u := range loop.Units {
				if u.Carrier.Kind == PlaneCarrier {
					continue
				}
				segs, err := b.UnitSegments(u, loop.Closed, -2-k)
				if err != nil {
					return err
				}
				for _, seg := range segs {
					w, err := boundarywalk.WalkOf(seg, nil)
					if err != nil {
						return err
					}
					if w.Closed {
						continue
					}
					from, to := Point2{U: w.StartU + 0, V: w.StartV + 0}, Point2{U: w.EndU + 0, V: w.EndV + 0}
					key := pieceKey{c: u.Carrier, from: from, to: to, ccw: u.CCW, forward: u.Forward}
					slabs[k][key] = piece{key: key, unit: Unit{Carrier: u.Carrier, CCW: u.CCW, Forward: u.Forward, From: from, To: to}}
				}
			}
		}
	}
	// A piece that is not in the slab below starts at this level, and one not in
	// the slab above stops at the next.
	var runs []struct {
		p piece
		k int
	}
	for k, pieces := range slabs {
		for key, p := range pieces {
			if _, below := slabs[max(k-1, 0)][key]; !below || k == 0 {
				b.Event(key.from, k)
				b.Event(key.to, k)
			} else {
				runs = append(runs, struct {
					p piece
					k int
				}{p, k})
			}
			if _, above := slabs[min(k+1, len(slabs)-1)][key]; !above || k+1 == len(slabs) {
				b.Event(key.from, k+1)
				b.Event(key.to, k+1)
			}
		}
	}
	// So does a piece with a vertex inside it at the level between (sweptFaces).
	for _, r := range runs {
		inside, err := b.rimCuts(r.p.unit, false, r.k)
		if err != nil {
			return err
		}
		if len(inside) != 0 {
			b.Event(r.p.key.from, r.k)
			b.Event(r.p.key.to, r.k)
		}
	}
	return nil
}

// sweptFaces joins identical curved or oblique wall pieces in adjacent slabs.
// A body vertex at the intermediate level splits that side line.
func (b *Engine) sweptFaces(levels []Level, ref r3.Frame, delta float64) ([]FaceRecord, error) {
	type run struct {
		seg      CurveSegment
		from, to Point2
		closed   bool
		carrier  Carrier
		ccw      bool
		forward  bool
		k0, k1   int
		splits   [2][]brepgeom.Split
	}
	var runs []*run
	byKey := map[pieceKey]*run{}
	for k, loops := range b.SlabLoops {
		for _, loop := range loops {
			for _, u := range loop.Units {
				if u.Carrier.Kind == PlaneCarrier {
					continue
				}
				level := k
				if b.byLevel {
					level = -2 - k
				}
				segs, err := b.UnitSegments(u, loop.Closed, level)
				if err != nil {
					return nil, err
				}
				for _, seg := range segs {
					w, err := boundarywalk.WalkOf(seg, nil)
					if err != nil {
						return nil, err
					}
					from, to := Point2{U: w.StartU + 0, V: w.StartV + 0}, Point2{U: w.EndU + 0, V: w.EndV + 0}
					key := pieceKey{c: u.Carrier, from: from, to: to, ccw: u.CCW, forward: u.Forward, closed: w.Closed}
					// A vertex inside the piece at this level is on no rim of a
					// face that runs through the level, so the piece ends here.
					inside, err := b.rimCuts(Unit{Carrier: u.Carrier, CCW: u.CCW, From: from, To: to}, w.Closed, k)
					if err != nil {
						return nil, err
					}
					if r, ok := byKey[key]; ok && r.k1 == k-1 && len(inside) == 0 {
						if !w.Closed {
							for side, p := range [2]Point2{from, to} {
								if b.HasEvent(p, k) {
									r.splits[side] = append(r.splits[side], brepgeom.Split{Z: levels[k].Held, ZDelta: levels[k].Delta})
								}
							}
						}
						r.k1 = k
						continue
					}
					r := &run{seg: seg, from: from, to: to, closed: w.Closed, carrier: u.Carrier, ccw: u.CCW, forward: u.Forward, k0: k, k1: k}
					runs = append(runs, r)
					byKey[key] = r
				}
			}
		}
	}
	out := make([]FaceRecord, 0, len(runs))
	for _, r := range runs {
		lo, hi := levels[r.k0], levels[r.k1+1]
		piece := Unit{Carrier: r.carrier, CCW: r.ccw, From: r.from, To: r.to}
		cuts0, err := b.rimCuts(piece, r.closed, r.k0)
		if err != nil {
			return nil, err
		}
		cuts1, err := b.rimCuts(piece, r.closed, r.k1+1)
		if err != nil {
			return nil, err
		}
		out = append(out, FaceRecord{Frame: ref, Wall: r.seg, Z0: lo.Held, Z1: hi.Held,
			Z0Delta: lo.Delta, Z1Delta: hi.Delta, Side0: r.splits[0], Side1: r.splits[1], Delta: delta,
			Carrier: b.recordedCircle(r.carrier), Line: recordedLine(r.carrier, r.forward), Rim0Cuts: cuts0, Rim1Cuts: cuts1})
	}
	return out, nil
}

// recordedCircle is the circle c names, or none where no operand's record
// states it exactly.
func (b *Engine) recordedCircle(c Carrier) brepgeom.CircleCarrier {
	if _, displaced := b.displaced[c]; displaced || c.Kind != ubCircle {
		return brepgeom.CircleCarrier{}
	}
	return brepgeom.CircleCarrier{Center: c.A, Radius: c.R}
}

// recordedLine is the slanted line c names, walked from c.A to c.B where forward
// says so and back otherwise, or nil for another carrier. Its two ends are an
// operand's own.
func recordedLine(c Carrier, forward bool) *LineSeg {
	if c.Kind != ubLine {
		return nil
	}
	out := LineSeg{Start: c.A, End: c.B, TEnd: 1}
	if !forward {
		out.Start, out.End = out.End, out.Start
	}
	return &out
}

// wallFaces joins the surviving rectangle edges on each axis-aligned wall plane.
func (b *Engine) wallFaces(levels []Level, ref r3.Frame, delta float64) ([]FaceRecord, error) {
	pieces := map[brepgeom.StackedWallKey]map[brepgeom.StackedWallSegment]struct{}{}
	var order []brepgeom.StackedWallKey
	add := func(key brepgeom.StackedWallKey, from, to [3]float64) error {
		set, ok := pieces[key]
		if !ok {
			set = map[brepgeom.StackedWallSegment]struct{}{}
			pieces[key] = set
			order = append(order, key)
		}
		if _, dup := set[brepgeom.StackedWallSegment{From: from, To: to}]; dup {
			return brepgeom.ErrStackedWallMiss
		}
		if _, rev := set[brepgeom.StackedWallSegment{From: to, To: from}]; rev {
			delete(set, brepgeom.StackedWallSegment{From: to, To: from})
			return nil
		}
		set[brepgeom.StackedWallSegment{From: from, To: to}] = struct{}{}
		return nil
	}
	for k, loops := range b.SlabLoops {
		z0, z1 := levels[k].Held, levels[k+1].Held
		for _, loop := range loops {
			for _, u := range loop.Units {
				if u.Carrier.Kind != PlaneCarrier {
					continue
				}
				key := brepgeom.StackedWallKey{Axis: u.Carrier.Axis, Level: u.Carrier.Level}
				if u.Carrier.Axis == 0 {
					key.Sign = 1
					if u.To.V < u.From.V {
						key.Sign = -1
					}
				} else {
					key.Sign = -1
					if u.To.U < u.From.U {
						key.Sign = 1
					}
				}
				at := func(p Point2, z float64) [3]float64 { return [3]float64{p.U + 0, p.V + 0, z} }
				bottom := append([]Point2{u.From}, b.CutsOnLine(u, k)...)
				bottom = append(bottom, u.To)
				for i := 0; i+1 < len(bottom); i++ {
					if err := add(key, at(bottom[i], z0), at(bottom[i+1], z0)); err != nil {
						return nil, err
					}
				}
				if err := add(key, at(u.To, z0), at(u.To, z1)); err != nil {
					return nil, err
				}
				top := append([]Point2{u.From}, b.CutsOnLine(u, k+1)...)
				top = append(top, u.To)
				for i := len(top) - 1; i > 0; i-- {
					if err := add(key, at(top[i], z1), at(top[i-1], z1)); err != nil {
						return nil, err
					}
				}
				if err := add(key, at(u.From, z1), at(u.From, z0)); err != nil {
					return nil, err
				}
			}
		}
	}
	var out []FaceRecord
	for _, key := range order {
		frame, embed, err := brepgeom.StackedWallFrame(ref, key)
		if err != nil {
			return nil, err
		}
		loops, err := brepgeom.ChainStackedWall(pieces[key], b.LevelAt, b.Events)
		if err != nil {
			return nil, err
		}
		regions, level, err := brepgeom.StackedWallRegions(embed, loops)
		if err != nil {
			return nil, err
		}
		for _, wallRegion := range regions {
			region := wallRegion
			out = append(out, FaceRecord{Frame: frame, Region: &region, Outward: true,
				Sweep: ref.N(), Z0: level, Z1: level, Delta: delta})
		}
	}
	return out, nil
}

// AssembleFaces records the horizontal caps, curved pieces and planar walls.
// The caller validates planar regions and checks BRep closure.
func (b *Engine) AssembleFaces(levels []Level, ref r3.Frame, delta float64) ([]FaceRecord, error) {
	if b.byLevel {
		if err := b.markPieceEnds(); err != nil {
			return nil, err
		}
	}
	var out []FaceRecord
	for _, f := range b.Faces {
		region, err := b.FaceRecord(f)
		if err != nil {
			return nil, err
		}
		l := levels[f.Level]
		out = append(out, FaceRecord{Frame: ref, Region: &region, Outward: f.Outward,
			Z0: l.Held, Z1: l.Held, Z0Delta: l.Delta, Z1Delta: l.Delta, Delta: delta})
	}
	swept, err := b.sweptFaces(levels, ref, delta)
	if err != nil {
		return nil, err
	}
	out = append(out, swept...)
	walls, err := b.wallFaces(levels, ref, delta)
	if err != nil {
		return nil, err
	}
	return append(out, walls...), nil
}
