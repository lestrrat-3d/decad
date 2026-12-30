package revolveboretess

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// linedRims are the two rims that the host's post leaves in the host's mesh and the rim of each run's disc.
func linedRims(of pipejoin.Lining, meshes [3]*topo.Mesh) (host [][]int, runs [2][]int, err error) {
	host, err = patchRims(meshes[0], func(f *topo.Face) bool { return of.Post[f] })
	if err == nil && len(host) != 2 {
		err = fmt.Errorf("%w: a lined pipe's post does not leave two rims", decaderr.ErrUnsupported)
	}
	for i, disc := range of.Discs {
		if err == nil {
			runs[i], err = capRim(meshes[i+1], disc)
		}
	}
	return host, runs, err
}

// LinedCounts is the count of chords on the foot's circles in each mesh: the host's greater rim and each run's disc.
func LinedCounts(of pipejoin.Lining, meshes [3]*topo.Mesh) ([3]int, error) {
	host, runs, err := linedRims(of, meshes)
	if err != nil {
		return [3]int{}, err
	}
	return [3]int{max(len(host[0]), len(host[1])), len(runs[0]), len(runs[1])}, nil
}

// Lined meshes a lined pipe (agent-docs/coplanar-contact-design.md §29.7) from the meshes of its host and its two runs.
// Each run's corners on the foot move onto the host's, and the cavity's mesh is turned over.
func Lined(ctx context.Context, body *topo.Body, of pipejoin.Lining, meshes [3]*topo.Mesh) (*topo.Mesh, error) {
	host, runs, err := linedRims(of, meshes)
	if err != nil {
		return nil, err
	}
	faces := topobuild.Faces(body)
	mesh, parts, next := &topo.Mesh{}, make([]movedPart, 0, 3), 0
	var shift [3]int
	dropped := [3]func(*topo.Face) bool{
		func(f *topo.Face) bool { return of.Post[f] },
		func(f *topo.Face) bool { return f == of.Discs[0] },
		func(f *topo.Face) bool { return f == of.Discs[1] },
	}
	for i, part := range [3]*topo.Body{of.Host, of.Runs[0], of.Runs[1]} {
		from := meshes[i]
		if !from.SymDiffOK {
			return nil, fmt.Errorf("%w: a source mesh lacks its volume proof", decaderr.ErrUnsupported)
		}
		image := make(map[*topo.Face]*topo.Face)
		for _, face := range topobuild.Faces(part) {
			if dropped[i](face) {
				continue
			}
			if next == len(faces) {
				return nil, fmt.Errorf("%w: the faces of a sewn body do not match its parts", decaderr.ErrUnsupported)
			}
			image[face], next = faces[next], next+1
		}
		// seat is the host's corner for each of a run's corners on the foot.
		seat, move := make(map[int]int), 0.0
		if i > 0 {
			for _, v := range runs[i-1] {
				at, gap := -1, math.Inf(1)
				for _, rim := range host {
					for _, u := range rim {
						if d := meshes[0].Vertices[u].Sub(from.Vertices[v]).Len(); d < gap {
							at, gap = u, d
						}
					}
				}
				seat[v], move = at, math.Max(move, gap)
			}
			// The corners differ by the rounding of two readings of one point.
			if !(move <= from.Bound/8) {
				return nil, fmt.Errorf("%w: a lined pipe's foot rims do not meet", decaderr.ErrUnsupported)
			}
		}
		shift[i] = len(mesh.Vertices)
		mesh.Vertices = append(mesh.Vertices, from.Vertices...)
		for t, tri := range from.Triangles {
			face := from.Source[t]
			if dropped[i](face) {
				continue
			}
			for k, v := range tri {
				if u, on := seat[v]; on {
					tri[k] = shift[0] + u
				} else {
					tri[k] = shift[i] + v
				}
			}
			if i == 2 {
				tri[1], tri[2] = tri[2], tri[1]
			}
			topobuild.AddTriangle(mesh, tri, image[face])
			topobuild.SetFaceBound(mesh, image[face], proofbound.AbsSumUpper(from.FaceBound[face], move))
		}
		parts = append(parts, movedPart{from, move, len(mesh.Triangles)})
	}
	if next != len(faces) {
		return nil, fmt.Errorf("%w: the faces of a sewn body do not match its parts", decaderr.ErrUnsupported)
	}
	return finish(ctx, mesh, parts, nil, true)
}
