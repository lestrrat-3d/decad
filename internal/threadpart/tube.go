package threadpart

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Tube is the prism or the stack that denotes the same solid as part, a turned tube, plain or stepped outside
// (revolveplan.Payload.TubeSteps), with wall, the tube's bore or the outer wall of a plain tube, as the wall to thread. The
// faces have the tube's names. It returns nil where part is no such tube or wall is another of its faces.
func Tube(ctx context.Context, work *proofbound.WorkBudget, env topo.Env, part *topo.Body, wall *topo.Face) (*Bore, error) {
	rp, ok := part.Payload.(revolveplan.Payload)
	if !ok {
		return nil, nil //nolint:nilnil // no tube
	}
	if err := work.SpendWork(uint64(1 + len(rp.Profile.Outer.Segments))); err != nil {
		return nil, err
	}
	steps, at, ok := rp.TubeSteps()
	if !ok {
		return nil, nil //nolint:nilnil // no tube
	}
	if err := take(work, 64*len(steps)); err != nil { // the faces of each body, with their names
		return nil, err
	}
	var stand *topo.Body
	var of map[string]int // the meridian segment behind each face of stand
	var err error
	if len(steps) == 1 {
		of = map[string]int{"side(0,0)": at.Outer[0], "side(1,0)": at.Bore, provenance.RoleCapStart: at.Flat[0], provenance.RoleCapEnd: at.Flat[1]}
		stand, err = prismrecord.Build(ctx, env, steps[0], freeform.NewFreeformWork())
	} else {
		stand, of, err = tubeStack(ctx, env, steps, at.Outer, at.Flat, at.Bore)
	}
	if err != nil {
		return nil, err
	}
	turned, faces := topobuild.FacesByRole(part), topobuild.Faces(stand)
	b := &Bore{Part: stand, Names: make([][]provenance.Ref, len(faces)), Length: steps[len(steps)-1].Z1 - steps[0].Z0}
	for i, f := range faces {
		seg, known := of[f.Origins[0].Role]
		from := turned[fmt.Sprintf("side(0,%d)", seg)]
		if !known || from == nil || len(from.Origins) == 0 {
			return nil, nil //nolint:nilnil // the faces do not pair
		}
		if b.Names[i] = from.Origins; from == wall && (seg == at.Bore || len(steps) == 1 && seg == at.Outer[0]) {
			b.Wall = f
		}
	}
	if b.Wall == nil {
		return nil, nil //nolint:nilnil // an end face or a step
	}
	return b, nil
}
