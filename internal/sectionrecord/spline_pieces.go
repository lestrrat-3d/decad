package sectionrecord

// SplinePieces counts the cubic pieces the splines of loops convert to: one
// between each pair of fit points, one for each control point of a closed
// spline, and one for each control point past the third of an open one. It is
// the quantity a profile extrude's free-form work allowance scales with
// (agent-docs/spline-design.md §5.2). Every other segment kind counts none, so
// its work keeps the default ceiling.
func SplinePieces(loops ...LoopRecord) uint64 {
	n := 0
	for _, loop := range loops {
		for _, seg := range loop.Segments {
			switch s := seg.(type) {
			case FitSplineSeg:
				n += max(len(s.Fit)-1, 1)
			case ClosedSplineSeg:
				n += max(len(s.Control), 1)
			case SplineSeg:
				n += max(len(s.Control)-3, 1)
			}
		}
	}
	return uint64(n)
}
