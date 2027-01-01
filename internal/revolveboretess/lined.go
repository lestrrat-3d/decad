package revolveboretess

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// linedRims are the two rims that a bar's post leaves in the host's mesh and the rim of each of its runs' discs.
func linedRims(bar pipejoin.LinedBar, host *topo.Mesh, meshes [2]*topo.Mesh) (foot [][]int, runs [2][]int, err error) {
	foot, err = patchRims(host, func(f *topo.Face) bool { return bar.Post[f] })
	if err == nil && len(foot) != 2 {
		err = fmt.Errorf("%w: a lined pipe's post does not leave two rims", decaderr.ErrUnsupported)
	}
	for i, disc := range bar.Discs {
		if err == nil {
			runs[i], err = capRim(meshes[i], disc)
		}
	}
	return foot, runs, err
}

// LinedCounts is the count of chords on the circles of a bar's foot in each mesh: the host's greater rim and each run's disc.
func LinedCounts(bar pipejoin.LinedBar, host *topo.Mesh, meshes [2]*topo.Mesh) ([3]int, error) {
	foot, runs, err := linedRims(bar, host, meshes)
	if err != nil {
		return [3]int{}, err
	}
	return [3]int{max(len(foot[0]), len(foot[1])), len(runs[0]), len(runs[1])}, nil
}

// Lined meshes a lined pipe (agent-docs/coplanar-contact-design.md §29.7) from the meshes of its host and the two runs of
// each bar. Each run's corners on the foot move onto the host's, and the cavities' meshes are turned over.
func Lined(ctx context.Context, body *topo.Body, of pipejoin.Lining, host *topo.Mesh, runs [][2]*topo.Mesh) (*topo.Mesh, error) {
	faces := topobuild.Faces(body)
	mesh, parts, next := &topo.Mesh{}, make([]movedPart, 0, 1+2*len(runs)), 0
	// add puts in a part's mesh without the faces that dropped names. rim are the part's corners on the foot, which take
	// the nearest of the host's corners on foot.
	add := func(part *topo.Body, from *topo.Mesh, dropped func(*topo.Face) bool, foot [][]int, rim []int, turned bool) error {
		if !from.SymDiffOK {
			return fmt.Errorf("%w: a source mesh lacks its volume proof", decaderr.ErrUnsupported)
		}
		image := make(map[*topo.Face]*topo.Face)
		for _, face := range topobuild.Faces(part) {
			if dropped(face) {
				continue
			}
			if next == len(faces) {
				return fmt.Errorf("%w: the faces of a sewn body do not match its parts", decaderr.ErrUnsupported)
			}
			image[face], next = faces[next], next+1
		}
		// seat is the host's corner for each of a run's corners on the foot.
		seat, move := make(map[int]int), 0.0
		for _, v := range rim {
			at, gap := -1, math.Inf(1)
			for _, u := range slices.Concat(foot...) {
				if d := host.Vertices[u].Sub(from.Vertices[v]).Len(); d < gap {
					at, gap = u, d
				}
			}
			seat[v], move = at, math.Max(move, gap)
		}
		// The corners differ by the rounding of two readings of one point.
		if len(rim) != 0 && !(move <= from.Bound/8) {
			return fmt.Errorf("%w: a lined pipe's foot rims do not meet", decaderr.ErrUnsupported)
		}
		shift := len(mesh.Vertices)
		mesh.Vertices = append(mesh.Vertices, from.Vertices...)
		for t, tri := range from.Triangles {
			face := from.Source[t]
			if dropped(face) {
				continue
			}
			for k, v := range tri {
				if u, on := seat[v]; on {
					tri[k] = u // the host comes first
				} else {
					tri[k] = shift + v
				}
			}
			if turned {
				tri[1], tri[2] = tri[2], tri[1]
			}
			topobuild.AddTriangle(mesh, tri, image[face])
			topobuild.SetFaceBound(mesh, image[face], proofbound.AbsSumUpper(from.FaceBound[face], move))
		}
		parts = append(parts, movedPart{mesh: from, move: move, end: len(mesh.Triangles)})
		return nil
	}
	if err := add(of.Host, host, of.OnPost, nil, nil, false); err != nil {
		return nil, err
	}
	for k, bar := range of.Bars {
		foot, rims, err := linedRims(bar, host, runs[k])
		if err != nil {
			return nil, err
		}
		for i, run := range bar.Runs {
			disc := bar.Discs[i]
			if err := add(run, runs[k][i], func(f *topo.Face) bool { return f == disc }, foot, rims[i], i == 1); err != nil {
				return nil, err
			}
		}
	}
	if next != len(faces) {
		return nil, fmt.Errorf("%w: the faces of a sewn body do not match its parts", decaderr.ErrUnsupported)
	}
	return finish(ctx, mesh, parts, nil, true)
}
