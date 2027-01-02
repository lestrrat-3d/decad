package export

import (
	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/conesection"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/step"
)

// hyperbolaOf is the hyperbola where the two faces of edge meet, for an edge that holds no curve of its own between a plane
// along a cone's axis and that cone (agent-docs/step-export-design.md "Hyperbola edges"). How far the true edge lies from it is
// keepsStated's to bound.
func hyperbolaOf(edge *decad.Edge) (conesection.Hyperbola, bool) {
	if _, free := edge.Curve().(decad.NURBSCurve); !free {
		return conesection.Hyperbola{}, false
	}
	faces := edge.Faces()
	if len(faces) != 2 {
		return conesection.Hyperbola{}, false
	}
	var held [2]surfacegeom.Surface
	for i, face := range faces {
		switch s := face.Surface().(type) {
		case decad.Plane:
			held[i] = surfacegeom.Plane(s)
		case decad.Cone:
			held[i] = surfacegeom.Cone(s)
		default:
			return conesection.Hyperbola{}, false
		}
	}
	h, _, ok := conesection.Meeting(held[0], held[1])
	return h, ok
}

// hyperbolaBulge is the area between coedge's hyperbola and its chord, counted as loopSignedArea counts an arc's segment about n.
func hyperbolaBulge(ce decad.CoEdge, n r3.Vec) (float64, bool) {
	h, ok := hyperbolaOf(ce.Edge())
	if !ok {
		return 0, false
	}
	return h.Bulge(ce.Start().Position().Value, ce.End().Position().Value, n), true
}

// addHyperbola writes h so that its parameter grows along Across. The branch that STEP's HYPERBOLA states lies on the side of its
// reference direction.
func (b *analyticSTEPBuilder) addHyperbola(h conesection.Hyperbola) step.Reference {
	placement := b.addPlacement(h.Center, h.Along.Cross(h.Across), h.Along)
	return b.Add(step.NewEntity("HYPERBOLA", step.String(""), placement, step.Real(h.Semi), step.Real(h.Imag)))
}

// supportsStatedConeRing reports whether a cone face is a wall all the way round between one circle and one loop that hyperbolas
// bound, with arcs between them where the cone's other circle shows.
func supportsStatedConeRing(loops []*decad.Loop) bool {
	if len(loops) != 2 {
		return false
	}
	circles := 0
	for _, loop := range loops {
		if supportsAnalyticCircleLoop(loop) {
			radius, ok := loopCircleRadius(loop)
			if !ok || !(radius > statedUncertainty) {
				return false
			}
			circles++
			continue
		}
		for _, ce := range loop.CoEdges() {
			if _, arc := ce.Edge().Curve().(decad.Arc3); arc {
				continue
			}
			if _, ok := hyperbolaOf(ce.Edge()); !ok {
				return false
			}
		}
	}
	return circles == 1
}
