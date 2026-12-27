package revolveclearance

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// BuildInsetClearanceCarriers builds the faces of a straight prism with turned bosses on its caps: the prism's faces,
// each boss's faces but the disc it stands on, and that disc as a hole of its cap. It answers false for a body with a
// hole, a turned host, a boss that leans or opens a side wall, or a part without a model of its own.
func BuildInsetClearanceCarriers(budget *proofbound.WorkBudget, p revolveinset.Payload) (clearance.BodyCarriers, bool, error) {
	var no clearance.BodyCarriers
	if p.Host != nil || len(p.Voids) != 0 || p.Prism.SectionDelta != 0 || p.Prism.SurfaceResult {
		return no, false, nil
	}
	built, ok, err := clearance.BuildPrismBodyCarriers(budget, p.Prism, nil)
	if !ok || err != nil {
		return no, false, err
	}
	for _, part := range p.Bosses {
		if part.Leans || part.Host != nil || part.Turned.Xform != p.Prism.Xform || !part.Turned.Full {
			return no, false, nil
		}
		turned, ok, err := buildCarriers(budget, part.Turned)
		if !ok || err != nil {
			return no, false, err
		}
		faces, discs := turned.Faces[:0:0], 0
		var disc *clearance.CFace
		for _, face := range turned.Faces {
			capFace := capUnder(built.Faces, face, turned.Delta+built.Delta)
			if capFace == nil {
				faces = append(faces, face)
				continue
			}
			hole, ok := discHole(capFace, face)
			if !ok {
				return no, false, nil
			}
			capFace.Region.Elems = append(capFace.Region.Elems, hole)
			disc = face
			discs++
		}
		if discs != 1 {
			return no, false, nil
		}
		// A point of the disc the boss stands on is inside the body.
		within := turned.Delta + built.Delta + clearance.EnvelopeCharge(nil, disc.Region.Scale)
		for _, v := range turned.Vertices {
			if math.Abs(v.Sub(disc.O).Dot(disc.N)) > within {
				built.Vertices = append(built.Vertices, v)
			}
		}
		built.Faces = append(built.Faces, faces...)
		built.Delta = math.Max(built.Delta, turned.Delta)
	}
	return built, true, nil
}

// capUnder returns the plane face of faces that the plane face disc lies on, facing the other way, within the two
// models' displacement. Nil means that there is none.
func capUnder(faces []*clearance.CFace, disc *clearance.CFace, within float64) *clearance.CFace {
	if disc.Kind != clearance.CkPlane {
		return nil
	}
	within += clearance.EnvelopeCharge(nil, disc.Region.Scale)
	for _, face := range faces {
		if face.Kind == clearance.CkPlane && face.N == disc.N.Scale(-1) &&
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
