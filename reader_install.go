package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/facedeparture"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldproof"
	"github.com/lestrrat-3d/decad/internal/meshparse"
	"github.com/lestrrat-3d/decad/internal/payloadclass"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// init installs the reader export's STEP writer calls to prove how far a
// face lies from the surface it writes for it
// (agent-docs/step-export-design.md). It lives in the root because it reads
// the unexported node a Face handle holds.
func init() {
	facedeparture.Reader = func(face any) bool {
		f, ok := face.(*Face)
		if !ok || f == nil {
			return true
		}
		return facedeparture.TagDeparts(&f.n)
	}
	facedeparture.GapReader = func(face any, written surfacegeom.Surface) (float64, bool) {
		f, ok := face.(*Face)
		if !ok || f == nil {
			return 0, false
		}
		return facedeparture.GapOf(&f.n, written)
	}
}

// init installs the reader parts' joint inference calls to read a charged
// wall as an unread face (agent-docs/modify-design.md Part E §6.1).
func init() {
	facedeparture.ChordedReader = func(face any) bool {
		f, ok := face.(*Face)
		return !ok || f == nil || f.n.ChordAllow != 0
	}
	facedeparture.ChargedReader = func(face any) bool {
		f, ok := face.(*Face)
		if !ok || f == nil {
			return true
		}
		return facedeparture.ChargedTag(&f.n)
	}
}

// init installs the gates parts and dynamics ask before they state a proof about a body
// (agent-docs/verification-design.md "Unrun held checks"). Root access is to
// read the node a Body or Mesh handle holds.
func init() {
	heldproof.Reader = func(ctx context.Context, body any) (bool, error) {
		b, ok := body.(*Body)
		if !ok || b == nil {
			return false, nil
		}
		return topo.HeldChecksPassed(ctx, provenNode(ctx, b))
	}
	heldproof.Gate = func(ctx context.Context, bodies ...any) error {
		nodes := make([]*topo.Body, len(bodies))
		for i, body := range bodies {
			b, ok := body.(*Body)
			if !ok || b == nil {
				return fmt.Errorf("%w: the held-check gate needs bodies", ErrUnsupported)
			}
			nodes[i] = provenNode(ctx, b)
		}
		return topo.RequireHeldChecksPassed(ctx, nodes...)
	}
	// A directly built faceted body is exported from its own mesh even when
	// a reader that needs a passed check would choose its cut. Only root
	// knows which shape the handle holds beside the cut.
	heldproof.OwnFacetedRefusal = func(body any) (bool, error) {
		b, ok := body.(*Body)
		if !ok || b == nil || b.cut == nil || b.cut.exact || b.cut.strict {
			return false, nil
		}
		n := ownNode(b)
		if _, ok := n.ReadPayload().(facetedPayload); !ok {
			return false, nil
		}
		for _, check := range n.UnrunChecks() {
			if refusal := check.Refusal(); refusal != nil {
				return true, refusal
			}
		}
		return true, nil
	}
	heldproof.Surface = func(ctx context.Context, of any) error {
		switch of := of.(type) {
		case *Body:
			if of != nil {
				return topo.ReadSurface(ctx, ownNode(of).SurfaceChecks())
			}
		case *Mesh:
			if of != nil {
				return topo.ReadSurface(ctx, of.n.Surface)
			}
		}
		return ctx.Err()
	}
}

// init installs the reader decadtest.PayloadClass calls. Tests need it because
// a Boolean result that keeps its operands' surfaces and curves
// (agent-docs/faceted-source-retention-design.md) no longer reveals the mesh path
// through any public reading.
func init() {
	payloadclass.Reader = func(body any) string {
		b, ok := body.(*Body)
		if !ok || b == nil {
			return ""
		}
		return payloadclass.TypeName(ownNode(b).ReadPayload())
	}
}

// init identifies held-facet payloads for the wire encoder. Root access is
// to read the payload through the geometry adapter.
func init() {
	payloadclass.FacetedReader = func(body any) bool {
		b, ok := body.(*Body)
		if !ok || b == nil {
			return false
		}
		_, ok = ownNode(b).ReadPayload().(facetedrecord.Payload)
		return ok
	}
}

// init installs the option reader the wire receiver uses, so a received body
// honors the same limit options as ReadSTEP.
func init() {
	meshparse.OptionLimits = func(opts any) (meshparse.Limits, error) {
		o, _ := opts.([]MeshImportOption)
		return meshLimits(o)
	}
}

// init identifies the exact records whose STEP form is the facets of the mesh Boolean they keep, so the wire encoder
// builds that form once.
func init() {
	payloadclass.MeshedReader = func(body any) bool {
		b, ok := body.(*Body)
		return ok && b != nil && b.floored()
	}
}
