package coilshell

import (
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/r3"
)

const capBoundaryEdgeLimit = 16384

// capBoundaryMatches subtracts the profile's directed loop edges from the
// indexed triangle boundary. Opposite directions cancel.
func capBoundaryMatches(vertexCount int, loops [][]int, capTris [][3]int) bool {
	if len(loops) == 0 || len(loops) > capBoundaryEdgeLimit/3 ||
		len(capTris) == 0 || len(capTris) > capBoundaryEdgeLimit/3 {
		return false
	}
	total := 3 * len(capTris)
	for _, loop := range loops {
		if len(loop) < 3 || len(loop) > capBoundaryEdgeLimit-total {
			return false
		}
		total += len(loop)
	}
	boundary := make(map[[2]int]int)
	add := func(a, b, sign int) bool {
		if a < 0 || a >= vertexCount || b < 0 || b >= vertexCount || a == b {
			return false
		}
		if a > b {
			a, b, sign = b, a, -sign
		}
		key := [2]int{a, b}
		balance := boundary[key] + sign
		if balance == 0 {
			delete(boundary, key)
		} else {
			boundary[key] = balance
		}
		return true
	}
	for _, loop := range loops {
		for i, a := range loop {
			if !add(a, loop[(i+1)%len(loop)], -1) {
				return false
			}
		}
	}
	for _, tri := range capTris {
		for i, a := range tri {
			if !add(a, tri[(i+1)%3], 1) {
				return false
			}
		}
	}
	return len(boundary) == 0
}

func coilOrientation(vertices []r3.Vec, triangles [][3]int, stride int, loops [][]int, capTris [][3]int) int {
	anchor := vertices[0]
	if capBoundaryMatches(stride, loops, capTris) {
		anchor = r3.Vec{}
	}
	return tessellation.OrientationSign(vertices, triangles, anchor)
}
