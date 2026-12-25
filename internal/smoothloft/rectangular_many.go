package smoothloft

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

const maxRectangularSections = 32

type rectangularSpan struct {
	width, depth rectangularCubic
	bands        int
}

// meshGap bounds the distance between the span's walls and their flat strips.
func (s rectangularSpan) meshGap(bands int) *big.Rat {
	return div(add(s.width.curvatureUpper, s.depth.curvatureUpper), rint(int64(8*bands*bands)))
}

// gaps bounds what separates the span from its flat strips.
func (s rectangularSpan) gaps(step *big.Rat, bands int) wallBounds {
	w, h, nn := s.width, s.depth, rint(int64(bands))
	meanW := div(w.curvatureUpper, mul(rint(12), mul(nn, nn)))
	meanH := div(h.curvatureUpper, mul(rint(12), mul(nn, nn)))
	slopeW := div(w.curvatureUpper, mul(rint(2), nn))
	slopeH := div(h.curvatureUpper, mul(rint(2), nn))
	area := mul(rint(4), add(add(
		mul(add(step, h.slopeMaximum), meanW), mul(w.maximum, slopeH)), add(
		mul(add(step, w.slopeMaximum), meanH), mul(h.maximum, slopeW))))
	if flat, ok := rectangleWallGap(rectangleWall{w.maximum, w.slopeMaximum, w.curvatureUpper},
		rectangleWall{h.maximum, h.slopeMaximum, h.curvatureUpper}, step, step, bands); ok && flat.Cmp(area) < 0 {
		area = flat
	}
	return wallBounds{mesh: s.meshGap(bands), area: area,
		volume: mul(mul(rint(4), step), add(mul(h.maximum, meanW), mul(w.maximum, meanH)))}
}

// BuildManyRectangles constructs a bounded C1 loft from authenticated rectangle records.
// It requires five to maxRectangularSections source sections.
func BuildManyRectangles(ctx context.Context, profiles []momentinput.Profile,
	planes []sectionrecord.PlaneRecord) (Build, error) {
	if len(profiles) < 5 || len(profiles) > maxRectangularSections || len(planes) != len(profiles) {
		return Build{}, fmt.Errorf("%w: rectangular loft needs 5 to %d matching sections",
			decaderr.ErrUnsupported, maxRectangularSections)
	}
	if err := ctx.Err(); err != nil {
		return Build{}, err
	}
	sections := make([]rectangularSection, len(profiles))
	for i, profile := range profiles {
		section, ok := rectangularRecord(profile)
		if !ok {
			return Build{}, fmt.Errorf("%w: multi-section loft needs centered whole-line rectangles",
				decaderr.ErrUnsupported)
		}
		sections[i] = section
		if !proofbound.FiniteVec(planes[i].Origin) ||
			planes[i].U != (r3.Vec{X: 1}) || planes[i].V != (r3.Vec{Y: 1}) ||
			planes[i].Origin.X != planes[0].Origin.X || planes[i].Origin.Y != planes[0].Origin.Y {
			return Build{}, fmt.Errorf("%w: rectangular loft planes must share world-XY axes and origin",
				decaderr.ErrUnsupported)
		}
	}
	levels, ok := readLevels(planes)
	if !ok {
		return Build{}, fmt.Errorf("%w: rectangular loft planes need ascending, equally spaced Z levels",
			decaderr.ErrUnsupported)
	}
	widths, depths := make([]*big.Rat, len(sections)), make([]*big.Rat, len(sections))
	for i, section := range sections {
		widths[i], depths[i] = section.width, section.height
	}
	widthSlopes := rectangularTangents(widths)
	depthSlopes := rectangularTangents(depths)
	spans := make([]rectangularSpan, len(sections)-1)
	var size loftSize
	maximumWidth, maximumDepth := rint(0), rint(0)
	for i := range spans {
		if err := ctx.Err(); err != nil {
			return Build{}, err
		}
		w, err := rectangularHermiteSpan(widths[i], widths[i+1], widthSlopes[i], widthSlopes[i+1])
		if err != nil {
			return Build{}, err
		}
		h, err := rectangularHermiteSpan(depths[i], depths[i+1], depthSlopes[i], depthSlopes[i+1])
		if err != nil {
			return Build{}, err
		}
		spans[i].width, spans[i].depth = w, h
		for bands := 16; bands <= maxBands; bands *= 2 {
			if spans[i].meshGap(bands).Cmp(big.NewRat(1, 20)) <= 0 {
				spans[i].bands = bands
				break
			}
		}
		if spans[i].bands == 0 {
			return Build{}, fmt.Errorf("%w: rectangular loft span %d exceeds the 0.05 mm mesh bound",
				decaderr.ErrUnsupported, i)
		}
		maximumWidth, maximumDepth = maxRat(maximumWidth, w.maximum), maxRat(maximumDepth, h.maximum)
		part := rectangleSize(w, h, levels.step(i))
		size.volume, size.area = size.volume+part.volume, size.area+part.area
	}
	// The spans' estimates count both end sections of every span.
	inner := new(big.Rat)
	for i := 1; i < len(spans); i++ {
		inner.Add(inner, mul(rint(8), mul(widths[i], depths[i])))
	}
	innerArea, _ := inner.Float64()
	size.area -= innerArea
	wide, _ := maximumWidth.Float64()
	deep, _ := maximumDepth.Float64()
	tall, _ := levels.height().Float64()
	size.across = math.Hypot(2*math.Hypot(wide, deep), tall)
	gapsAt := func(least int) (wallBounds, error) {
		sum := wallBounds{mesh: rint(0), volume: rint(0), area: rint(0)}
		for i, span := range spans {
			if err := ctx.Err(); err != nil {
				return wallBounds{}, err
			}
			b := span.gaps(levels.step(i), max(span.bands, least))
			sum = wallBounds{mesh: maxRat(sum.mesh, b.mesh), volume: add(sum.volume, b.volume), area: add(sum.area, b.area)}
		}
		return sum, nil
	}
	least, bounds, _, err := chooseBands(16, size, gapsAt)
	if err != nil {
		return Build{}, err
	}
	totalBands := 0
	for i := range spans {
		spans[i].bands = max(spans[i].bands, least)
		totalBands += spans[i].bands
	}
	var rounding stationRounding
	vertices, triangles, sources, err := rectangularSpanMesh(ctx, sections[0].points, planes[0].Origin,
		levels, spans, totalBands, &rounding)
	if err != nil {
		return Build{}, err
	}
	reach := diameterBound(add(mul(maximumWidth, maximumWidth), mul(maximumDepth, maximumDepth)), levels.height())
	meshBound, volumeGap, areaGap, diameter := rounding.charge(len(triangles), bounds.mesh, bounds.volume, bounds.area, reach)
	result := Build{Vertices: vertices, Triangles: triangles, Sources: sources, EdgeCount: 4,
		MeshBound: proofbound.RatFloatUp(meshBound), VolSymDiff: proofbound.RatFloatUp(volumeGap),
		AreaSlack: proofbound.RatFloatUp(areaGap), Diameter: proofbound.RatFloatUp(diameter),
		BordersInSlack:     true,
		RectangularSection: manyRectangularSection(planes[0].Origin, levels, spans)}
	if rounding.gap != nil {
		// Rounded wall quads are no longer flat, so the shell's embedding is no part of the construction.
		result.Held = heldAudit(vertices, triangles)
	}
	for _, value := range [...]float64{result.MeshBound, result.VolSymDiff, result.AreaSlack, result.Diameter} {
		if math.IsNaN(value) || math.IsInf(value, 0) {
			return Build{}, fmt.Errorf("%w: rectangular section proof exceeds float64", decaderr.ErrUnsupported)
		}
	}
	return result, nil
}

func rectangularTangents(values []*big.Rat) []*big.Rat {
	tangents := make([]*big.Rat, len(values))
	tangents[0] = sub(values[1], values[0])
	for i := 1; i < len(values)-1; i++ {
		tangents[i] = div(sub(values[i+1], values[i-1]), rint(2))
	}
	tangents[len(values)-1] = sub(values[len(values)-1], values[len(values)-2])
	return tangents
}

func rectangularHermiteSpan(start, end, startSlope, endSlope *big.Rat) (rectangularCubic, error) {
	controls := [4]*big.Rat{start, add(start, div(startSlope, rint(3))),
		sub(end, div(endSlope, rint(3))), end}
	if controls[0].Sign() <= 0 || controls[3].Sign() <= 0 ||
		controls[1].Sign() < 0 || controls[2].Sign() < 0 {
		return rectangularCubic{}, fmt.Errorf("%w: rectangular loft has no positive cubic proof",
			decaderr.ErrUnsupported)
	}
	return rectangularCubic{controls: controls, maximum: fourCubicMaximum(controls),
		slopeMaximum: fourCubicSlopeMaximum(controls), curvatureUpper: fourCubicCurvature(controls)}, nil
}

func rectangularSpanMesh(ctx context.Context, points []sectionrecord.Point2, origin r3.Vec,
	levels sectionLevels, spans []rectangularSpan, totalBands int, rounding *stationRounding) ([]r3.Vec, [][3]int, []int, error) {
	vertices := make([]r3.Vec, (totalBands+1)*len(points))
	ring := 0
	for i, span := range spans {
		for j := 0; j <= span.bands; j++ {
			if i != 0 && j == 0 {
				continue
			}
			if err := ctx.Err(); err != nil {
				return nil, nil, nil, err
			}
			t := div(rint(int64(j)), rint(int64(span.bands)))
			w, h := span.width.at(t), span.depth.at(t)
			z, err := rounding.hold(add(levels.at[i], mul(levels.step(i), t)))
			if err != nil {
				return nil, nil, nil, err
			}
			for k, point := range points {
				x, y := w, h
				if point.U < 0 {
					x = new(big.Rat).Neg(x)
				}
				if point.V < 0 {
					y = new(big.Rat).Neg(y)
				}
				xf, err := rounding.hold(add(rf(origin.X), x))
				if err != nil {
					return nil, nil, nil, err
				}
				yf, err := rounding.hold(add(rf(origin.Y), y))
				if err != nil {
					return nil, nil, nil, err
				}
				vertices[ring*len(points)+k] = r3.Vec{X: xf, Y: yf, Z: z}
			}
			ring++
		}
	}
	triangles := make([][3]int, 0, 2*totalBands*len(points)+2*(len(points)-2))
	sources := make([]int, 0, cap(triangles))
	for band := range totalBands {
		for j := range points {
			next := (j + 1) % len(points)
			a0, b0 := band*len(points)+j, band*len(points)+next
			a1, b1 := (band+1)*len(points)+j, (band+1)*len(points)+next
			triangles = append(triangles, [3]int{a0, b0, b1}, [3]int{a0, b1, a1})
			sources = append(sources, j, j)
		}
	}
	capTris, err := triangulation.Triangulate(ctx, points, [][]int{{0, 1, 2, 3}})
	if err != nil {
		return nil, nil, nil, triangulation.WrapLoftError(err)
	}
	for _, tri := range capTris {
		triangles = append(triangles, [3]int{tri[0], tri[2], tri[1]})
		sources = append(sources, len(points))
		end := totalBands * len(points)
		triangles = append(triangles, [3]int{end + tri[0], end + tri[1], end + tri[2]})
		sources = append(sources, len(points)+1)
	}
	return vertices, triangles, sources, nil
}
