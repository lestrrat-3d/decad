package boredshaft

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// host is a solid with one round wall that takes the bores (agent-docs/bored-shaft-design.md, "Bores through a wall of another
// solid"). The Shaft of its record is the cylinder of that wall between its rims.
type host struct {
	record topo.Payload
	faces  []hostFace
	wall   int // the wall among the faces
	round  revolveplan.RoundWall
}

// hostFace is what a rebuilt face takes from the face of the host it stands for.
type hostFace struct {
	surface           surfacegeom.Surface
	origins, upstream []provenance.Ref
}

// hostOf reads the record of cutting next from a turned solid, through the one of its walls that next crosses.
func hostOf(target *topo.Body, turned revolveplan.Payload, next Tool) (Payload, bool) {
	walls, ok := turned.RoundWalls()
	if !ok || len(target.Lumps) != 1 || len(target.Lumps[0].Shells) != 1 {
		return Payload{}, false
	}
	faces := topobuild.Faces(target)
	for _, w := range walls {
		p := Payload{Shaft: w.Prism, host: &host{record: turned, wall: -1, round: w}}.with(next)
		if !plain(p.Shaft) {
			continue
		}
		_, _, cuts, err := p.cuts()
		if err != nil {
			continue
		}
		p.proven = cuts
		for i, f := range faces {
			p.host.faces = append(p.host.faces, hostFace{surface: f.Surface, origins: f.Origins, upstream: f.Upstream})
			if p.isWall(f) {
				if p.host.wall >= 0 {
					return Payload{}, false
				}
				p.host.wall = i
			}
		}
		return p, p.host.wall >= 0
	}
	return Payload{}, false
}

// isWall reports whether f is the face of the wall that the bores cross. Each of its rims has the wall's height on it, and
// every other round face about the axis covers other heights.
func (p Payload) isWall(f *topo.Face) bool {
	c, round := f.Surface.(surfacegeom.Cylinder)
	if !round || f.Reversed || c.Radius.Base() != radiusOf(p.Shaft) {
		return false
	}
	s, ok := seatOf(p.Shaft)
	if !ok {
		return false
	}
	middle := s.height.Hi / 2
	low, high := false, false
	for _, l := range f.Loops {
		for _, e := range l.CoEdges {
			z := e.Edge.Start.Position.Sub(s.frame.Origin).Dot(s.frame.Z)
			low, high = low || z < middle, high || z > middle
			if z < -middle/2 || z > 5*middle/2 {
				return false
			}
		}
	}
	return low && high
}

// clear reports whether the whole finite tool stays apart along the axis from every face of the host but the wall. Each span is
// widened by what the host's own map can stretch and shear it, as hold widens the tool's place.
func (h *host) clear(s seat, tool prismrecord.Payload) bool {
	bore, length, ok := s.hold(tool)
	if !ok {
		return false
	}
	foot := bore.Point[2].Add(iv{Lo: -bore.Radius.Hi, Hi: bore.Radius.Hi})
	reach := foot.Hull(foot.Add(length.Mul(bore.Dir[2])))
	for _, o := range h.round.Others {
		at := iv{Lo: o[0], Hi: o[1]}.Sub(iv{Lo: s.prism.Z0, Hi: s.prism.Z0})
		pad := 8 * (s.defect + frameSlack) * (max(-at.Lo, at.Hi) + h.round.Reach)
		if at = give(at, pad); !(reach.Hi < at.Lo) && !(reach.Lo > at.Hi) {
			return false
		}
	}
	return true
}

// rebuild builds the host from its record under the producer of the cut, gives its faces what the host's had, and returns the
// wall. A body with other faces than the host's is refused.
func (p Payload) rebuild(ctx context.Context, env topo.Env) (*topo.Body, *topo.Face, error) {
	if p.host == nil {
		return operand(ctx, env, p.Shaft, p.Origins)
	}
	body, err := p.host.record.Placed(ctx, env, p.host.record.Transform())
	if err != nil {
		return nil, nil, err
	}
	faces := topobuild.Faces(body)
	if len(body.Lumps) != 1 || len(body.Lumps[0].Shells) != 1 || len(faces) != len(p.host.faces) {
		return nil, nil, errMiss
	}
	for i, f := range faces {
		was := p.host.faces[i]
		if f.Surface != was.surface {
			return nil, nil, errMiss
		}
		f.Origins, f.Upstream = was.origins, was.upstream
	}
	return body, faces[p.host.wall], nil
}
