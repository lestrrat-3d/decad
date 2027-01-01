package radiussurvey

import (
	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/verifypublish"
)

// BrepFilletRadius is one concave fillet band's proven tube radius.
type BrepFilletRadius struct {
	Radius float64
	Bound  float64
}

// Brep reads concave circular swept faces and filling fillet bands. A section
// displacement makes a recorded wall radius undecidable. defect is the largest placement defect of the maps that place
// the walls and bands, and every radius is charged what such a map can stretch it.
func Brep(walls []sectionrecord.CurveSegment, fillets []BrepFilletRadius,
	sectionDelta, defect float64) verifypublish.ScalarSurvey {
	if sectionDelta != 0 {
		return verifypublish.ScalarSurvey{}
	}
	agg := survey2d.MinAggregate()
	for _, fillet := range fillets {
		agg.Take(fillet.Radius, fillet.Bound)
	}
	work := freeform.NewFreeformWork()
	for _, wall := range walls {
		w, err := boundarywalk.WalkOf(wall, work)
		if err != nil {
			return verifypublish.ScalarSurvey{}
		}
		if w.IsCircular() && w.Th1 < w.Th0 {
			agg.Take(w.Radius, w.RadiusBound)
		}
	}
	return charged(Resolve(agg), defect)
}
