package massdispatch

import (
	"reflect"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/conedprism"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/flatshaft"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// recordFields names every field of the records that this package integrates: those it reads, those it refuses where they
// are set, and those that do not change the solid. A record with any other field set goes to the mesh (fieldGuard). Whoever
// adds a field to one of these types reads it here first and then names it.
var recordFields = map[reflect.Type]string{
	reflect.TypeFor[boredshaft.Payload]():   "Shaft Tools Origins joined proven host tube inner",
	reflect.TypeFor[boredshaft.Holes]():     "Target Crossings faces",
	reflect.TypeFor[boredshaft.Slant]():     "Target Tool faces",
	reflect.TypeFor[boredshaft.Drilled]():   "Payload",
	reflect.TypeFor[flatshaft.Payload]():    "Shaft Tools shaft proven",
	reflect.TypeFor[flatshaft.Tool]():       "Prism planes",
	reflect.TypeFor[conedprism.Payload]():   "Prism Tools Joins prism proven exact",
	reflect.TypeFor[conedprism.Tool]():      "Turned faces cone",
	reflect.TypeFor[conedprism.Join]():      "Turned Bar Straight faces",
	reflect.TypeFor[cavityrecord.Payload](): "Outer Void Xform Clearance now",
	reflect.TypeFor[revolvebore.Payload]():  "Candidate Boss MeshChord placement",
	reflect.TypeFor[revolvebore.Boss]():     "Tool Original High Reversed Origins",
	reflect.TypeFor[revolvebore.Candidate](): "Revolve Tool OriginalTool ToolReversed Meridian Caps TargetOrigins ToolOrigins Through Pocket " +
		// Overrun picks the shape that later operations read. It does not change the solid.
		"Overrun",
	reflect.TypeFor[revolveinset.Payload](): "Inset Names made",
	reflect.TypeFor[revolveseat.Inset]():    "Prism Host Voids Bosses",
	reflect.TypeFor[revolveseat.Host]():     "Turned Faces",
	reflect.TypeFor[revolveseat.Part]():     "Turned Tool Discs Host Covers foot centre reach whole Leans Blurred box",
	reflect.TypeFor[revolveinset.Floored](): "Host Tool Bore FloorSegment EndSegment Shave Faces Walls",
	reflect.TypeFor[revolveinset.Bored]():   "Bored Walls",
	reflect.TypeFor[revolveseat.Bored]():    "Turned Tool Plate Posts Loops Ends",
	reflect.TypeFor[stackedrecord.Payload](): "Slabs Interfaces Frame Xform SectionDelta Rounded RepeatInsetLocal ClosedShell Upstream " +
		// reads keeps what a build integrated from the slabs' regions, and MeshChord only caps a mesh's chord. Neither
		// changes the solid.
		"reads MeshChord",
	reflect.TypeFor[stackedrecord.Slab](): "Regions Z0 Z1 Z0Delta Z1Delta Z0Denoted Z1Denoted",
	reflect.TypeFor[breprecord.Payload](): "InsetRim Faces Xform Stack MeshChord PointQueryCut PointQueryBlend SlabCut OpenedSides GridEdgeBlend CarrierCharge SectionPair RoundedShell LoopBands Junctions BossShell SidePocket " +
		"PocketShell LoopPatches BoxBevel Upstream Reads Walks RoundedTubeSlot " +
		// ellipses keeps the edge lengths a build worked out, and lengths is nil on every body. Neither changes the solid.
		"ellipses lengths",
	reflect.TypeFor[breprecord.Face](): "InsetWall Frame Region Outward Sweep Wall Z0 Z1 Z0Delta Z1Delta Denoted Side0 Side1 Delta Role Blend " +
		"WallCarrier WallLine CarrierKnown CarrierDelta Rounded Rim0Cuts Rim1Cuts Joined",
	reflect.TypeFor[breprecord.LoopBand](): "Face Loop Orig Setback Sigma Kind Selected CapWalk CapArc Terminals Restore Walks Corners ShortWall " +
		"SphereFaces Motion ConeCorners",
	reflect.TypeFor[capblend.Payload](): "Profile Frame Z0 Z1 Z0Delta Z1Delta Z1Denoted Xform Rounded Start End StartLoops EndLoops " +
		"Patches BandDelta Draft insetBlend Fillet DraftKept ShortWall LoftSource Upstream ConeCorners",
	reflect.TypeFor[draftrecord.Payload](): "Profile Frame Z0 Z1 Z0Delta Z1Delta NearStart Taper TaperDelta Xform Kept Rounded " +
		"D DDelta Far FarDelta Patches BandDelta inset MeshChord",
	reflect.TypeFor[capblend.Setback](): "Dc DcDelta Ds DsDelta",
	reflect.TypeFor[prismrecord.Payload](): "Profile Frame Z0 Z1 Z0Delta Z1Delta Z0Denoted Z1Denoted Xform BlendSegs BlendKind SectionDelta " +
		"ExactCarriers Carriers BlendCarriers Rounded Walks SurfaceResult Upstream tube tubeOwner InsetBlend " +
		// StateExactWalls is set only on the copy one build reads from, and is false on every stored payload.
		"StateExactWalls",
	reflect.TypeFor[revolveplan.Payload](): "Profile Frame OriginRest Ax Phi0 Phi1 Full Den Xform SurfaceResult SectionDelta SectionWhole BlendDelta BlendHeld ExactWalls ConnectorWalls ArcShift ShiftedLines SliverLines RadialShift " +
		"SectionCutsOnly Carriers RadialProof AxisVec BlendSegs BlendKind SourceSideOrigins SourceCapOrigins HalfCut MeshChord Upstream " +
		"DraftCircleCaps DraftCircleShellRoles Walks ArcCapSides " +
		// reads is set only on the copy one build reads from, and is nil on every stored payload.
		"reads",
	// Snapped says how the sweep was stated. It does not change the solid.
	reflect.TypeFor[revolveangle.Sweep](): "Phi0 Phi1 Snapped",
	reflect.TypeFor[revolveaxis.Frame](): "AU AV AUBound AVBound DU DV DUBound DVBound SnapTol RadialAdmitAllow RadialProof RadialLower FreeformLower " +
		"AxialExtentUpper Snap",
	reflect.TypeFor[revolveaxis.SnapAllow](): "Area First Mixed Second",
}

var recordGuard = newFieldGuard(recordFields)

// fieldGuard finds the fields of a record that nobody named. It holds, per type, the unnamed fields and the named ones that
// may hold another listed type. A type below which no field is unnamed has no entry, so its records cost nothing to check.
type fieldGuard map[reflect.Type]guardedFields

type guardedFields struct{ unnamed, inner []int }

func newFieldGuard(named map[reflect.Type]string) fieldGuard {
	g := make(fieldGuard)
	for t, names := range named {
		var fields guardedFields
		for i := range t.NumField() {
			f := t.Field(i)
			if !slices.Contains(strings.Fields(names), f.Name) {
				fields.unnamed = append(fields.unnamed, i)
			} else if _, listed := named[elementOf(f.Type)]; listed {
				fields.inner = append(fields.inner, i)
			}
		}
		g[t] = fields
	}
	// Drop every type that leads to no unnamed field.
	for changed := true; changed; {
		changed = false
		for t, fields := range g {
			leads := len(fields.unnamed) != 0
			for _, i := range fields.inner {
				_, kept := g[elementOf(t.Field(i).Type)]
				leads = leads || kept && elementOf(t.Field(i).Type) != t
			}
			if !leads {
				delete(g, t)
				changed = true
			}
		}
	}
	return g
}

// elementOf is the type that t holds behind pointers, slices and arrays.
func elementOf(t reflect.Type) reflect.Type {
	for t.Kind() == reflect.Pointer || t.Kind() == reflect.Slice || t.Kind() == reflect.Array {
		t = t.Elem()
	}
	return t
}

// admits says that no unnamed field of payload, or of a listed record in it, is set.
func (g fieldGuard) admits(payload topo.Payload) bool {
	return len(g) == 0 || g.clear(reflect.ValueOf(payload))
}

func (g fieldGuard) clear(v reflect.Value) bool {
	switch v.Kind() {
	case reflect.Pointer:
		return v.IsNil() || g.clear(v.Elem())
	case reflect.Slice, reflect.Array:
		if _, ok := g[elementOf(v.Type())]; !ok {
			return true
		}
		for i := range v.Len() {
			if !g.clear(v.Index(i)) {
				return false
			}
		}
		return true
	case reflect.Struct:
		fields := g[v.Type()]
		for _, i := range fields.unnamed {
			if !v.Field(i).IsZero() {
				return false
			}
		}
		for _, i := range fields.inner {
			if !g.clear(v.Field(i)) {
				return false
			}
		}
		return true
	default:
		return true
	}
}
