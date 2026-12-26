package revolveseat

import (
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// joinFlats writes as one segment two neighbouring segments of p's outer loop that lie in the same cap, at low or high,
// and run on the same way, where the two outer ends are recorded points. A cut leaves such a pair where the tool's flat
// end lies in the cap and part of it is the cap's own: an opening is one segment (openings). p and segs, its reading,
// are answered unchanged where there is no such pair.
func joinFlats(p revolveplan.Payload, chart meridian, segs []mseg, low, high *big.Rat) (revolveplan.Payload, []mseg) {
	in := func(s mseg, level *big.Rat) bool {
		return level != nil && s.line && s.start.z.Cmp(level) == 0 && s.end.z.Cmp(level) == 0
	}
	for i := 0; len(segs) > 2 && i < len(segs); i++ {
		j := (i + 1) % len(segs)
		a, b := segs[i], segs[j]
		if !in(a, low) && !in(a, high) || !b.line || b.start.z.Cmp(a.start.z) != 0 || b.end.z.Cmp(a.start.z) != 0 ||
			a.end.r.Cmp(b.start.r) != 0 || !a.start.natural || !b.end.natural ||
			new(big.Rat).Sub(a.end.r, a.start.r).Sign() != new(big.Rat).Sub(b.end.r, b.start.r).Sign() {
			continue
		}
		whole := sectionrecord.LineSeg{Start: a.start.point, End: b.end.point, TStart: 0, TEnd: 1}
		read, ok := chart.readSeg(whole)
		if !ok {
			continue
		}
		p.Profile.Outer.Segments = slices.Clone(p.Profile.Outer.Segments)
		p.Profile.Outer.Segments[i] = whole
		p.Profile.Outer.Segments = slices.Delete(p.Profile.Outer.Segments, j, j+1)
		segs = slices.Clone(segs)
		segs[i] = read
		segs = slices.Delete(segs, j, j+1)
		if len(p.SourceSideOrigins) == 1 {
			names := slices.Clone(p.SourceSideOrigins[0])
			names[i] = append(slices.Clone(names[i]), names[j]...)
			p.SourceSideOrigins = [][][]provenance.Ref{slices.Delete(names, j, j+1)}
		}
		i = -1
	}
	return p, segs
}
