package threadplan

import "math"

// StationsPerTurn chooses a reduced helix sampling density when the groove's
// radial steps and chord departure fit the held-shell limits. It returns
// maxStations when neither reduced density fits.
func StationsPerTurn(plan Plan, pitch float64, maxStations int64) int64 {
	const reducedStations = 96
	const priorReducedStations = 128
	const maxEstimatedDeparture = 0.003

	rhoMax := 0.0
	for _, point := range plan.Profile {
		rhoMax = max(rhoMax, point[0])
	}
	allowedDeparture := min(maxEstimatedDeparture, 0.0006*rhoMax)
	for _, stations := range [2]int64{reducedStations, priorReducedStations} {
		if d, ok := plan.departure(pitch, stations); ok && stations < maxStations && d <= allowedDeparture {
			return stations
		}
	}
	return maxStations
}

// departure estimates how far the held groove at the given stations per turn sits from the true one
// (agent-docs/helix-design.md §5.4). ok is false for a profile that reaches the axis or whose radial steps pass its
// inner radius, where the estimate does not hold.
func (p Plan) departure(pitch float64, stations int64) (float64, bool) {
	rhoMin, rhoMax := math.Inf(1), math.Inf(-1)
	maxRadialStep := 0.0
	for i, point := range p.Profile {
		rhoMin = min(rhoMin, point[0])
		rhoMax = max(rhoMax, point[0])
		if i > 0 {
			maxRadialStep = max(maxRadialStep, math.Abs(point[0]-p.Profile[i-1][0]))
		}
	}
	maxRadialStep = max(maxRadialStep, math.Abs(p.Profile[0][0]-p.Profile[len(p.Profile)-1][0]))
	if !(rhoMin > 0) || maxRadialStep > rhoMin {
		return 0, false
	}
	k := pitch / (2 * math.Pi)
	h := math.Pi / float64(stations)
	return rhoMax*h*h/2 + maxRadialStep*h/2*(h+k/rhoMin) +
		maxRadialStep*maxRadialStep*h*h/(8*rhoMin), true
}

// Departure estimates how far the coil's held groove sits from the true one, at the given stations per turn. Where the
// estimate does not hold it is a hundredth of the pitch.
func (p Plan) Departure(pitch float64, stations int64) float64 {
	if d, ok := p.departure(pitch, stations); ok {
		return d
	}
	return 0.01 * pitch
}
