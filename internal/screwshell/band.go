package screwshell

import "math"

// Band bounds what straight sides between the angles at, in turns, cut off a plain wall of the radius r and the height
// tall, whose corners stand off their places by at most moved. Sag is the most a side lies inside the circle, Vol the
// volume between, Wall how far the held area of the wall is from the true one, and Cap the same for an end face at a rim.
type Band struct{ Sag, Vol, Wall, Cap float64 }

// BandOf works out a Band. For a side of the angle x the circle's sagitta is at most r·x²/8, its segment at most r²·x³/12
// and its arc at most r·x³/24 longer than the chord.
func BandOf(r, tall, moved float64, at []float64) Band {
	var b Band
	const above = 1 + 0x1p-40 // the floats of every term below, which are positive, and of their sums
	for k := range at {
		x := 2 * math.Pi * stepAt(at, k)
		b.Sag = max(b.Sag, r*x*x/8*above)
		b.Vol += r * r * x * x * x / 12 * tall
		b.Wall += tall*r*x*x*x/24 + 4*moved*(tall+r*x)
		b.Cap += r*r*x*x*x/12 + moved*r*x
	}
	b.Vol, b.Wall, b.Cap = b.Vol*above, b.Wall*above, b.Cap*above
	return b
}
