package revolveclearance

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// BuildInsetClearanceCarriers builds the faces of a straight prism with turned holes and bosses on its caps: the prism's
// faces, each part's faces but the discs that lie on the caps, and each such disc as a hole of its cap. It answers false
// for a body with a turned host, a part that leans or opens a side wall, a disc that is not one circle, or a part without a
// model of its own. Moved says that a hole's model proves no overlap.
func BuildInsetClearanceCarriers(budget *proofbound.WorkBudget, p revolveinset.Payload) (clearance.BodyCarriers, bool, error) {
	var no clearance.BodyCarriers
	if p.Host != nil || p.Prism.SectionDelta != 0 || p.Prism.SurfaceResult {
		return no, false, nil
	}
	built, ok, err := clearance.BuildPrismBodyCarriers(budget, p.Prism, nil)
	if !ok || err != nil {
		return no, false, err
	}
	for i, part := range p.Parts() {
		hole := i < len(p.Voids)
		if part.Leans || part.Host != nil || part.Turned.Xform != p.Prism.Xform || !part.Turned.Full {
			return no, false, nil
		}
		turned, ok, err := buildCarriers(budget, part.Turned)
		if !ok || err != nil {
			return no, false, err
		}
		faces, discs := turned.Faces[:0:0], 0
		for _, face := range turned.Faces {
			// A boss stands on its disc, and a hole's disc lies in the opening it cuts.
			toward := -1.0
			if hole {
				toward = 1
			}
			capFace := capUnder(built.Faces, face, toward, turned.Delta+built.Delta)
			if capFace == nil {
				if hole && face.Kind == clearance.CkPlane {
					face.N = face.N.Scale(-1)
				}
				faces = append(faces, face)
				continue
			}
			rim, ok := discHole(capFace, face)
			if !ok {
				return no, false, nil
			}
			capFace.Region.Elems = append(capFace.Region.Elems, rim)
			if hole {
				// The tool's ends may lie off the true ones along its walls, so a crossing proves no overlap.
				built.Moved = built.Moved || part.Turned.SectionDelta != 0
			}
			discs++
		}
		if discs != openings(part.Discs) {
			return no, false, nil
		}
		// Every point of a boss is kept: each is a point of the body, so none can read a gap short. A hole's tool holds
		// points of the opening, and the body's own vertices are read from its topology.
		if !hole {
			built.Vertices = append(built.Vertices, turned.Vertices...)
		}
		built.Faces = append(built.Faces, faces...)
		built.Delta = math.Max(built.Delta, turned.Delta)
	}
	return built, true, nil
}

// capUnder returns the plane face of faces that the plane face disc lies on, facing the other way, within the two
// models' displacement. Nil means that there is none.
func capUnder(faces []*clearance.CFace, disc *clearance.CFace, toward, within float64) *clearance.CFace {
	if disc.Kind != clearance.CkPlane {
		return nil
	}
	within += clearance.EnvelopeCharge(nil, disc.Region.Scale)
	for _, face := range faces {
		if face.Kind == clearance.CkPlane && face.N == disc.N.Scale(toward) &&
			math.Abs(disc.O.Sub(face.O).Dot(face.N)) <= within {
			return face
		}
	}
	return nil
}

// discHole is the full circle that bounds disc, read in capFace's plane coordinates and walked as a hole.
func discHole(capFace, disc *clearance.CFace) (survey2d.SurveyElem, bool) {
	if len(disc.Region.Elems) != 1 {
		return survey2d.SurveyElem{}, false
	}
	e := disc.Region.Elems[0]
	if e.Kind != survey2d.SurveyArc || !e.Closed {
		return survey2d.SurveyElem{}, false
	}
	x, y := capFace.PlaneCoords(disc.O.Add(disc.U.Scale(e.Qx)).Add(disc.V.Scale(e.Qy)))
	return survey2d.ArcElem(x, y, e.Rr, 2*math.Pi, 0, true)
}

// openings counts the caps that a part with these discs opens.
func openings(discs [2]int) int {
	n := 0
	for _, seg := range discs {
		if seg >= 0 {
			n++
		}
	}
	return n
}
