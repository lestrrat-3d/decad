package coilshell

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// StationsPerTurn is agent-docs/helix-design.md §5.2's station density: 256
// stations per turn, a power of two, keeps the chord departure
// ρ·(π/256)²/2 ≈ 7.5e-5·ρ two decades below the default Verify tolerance.
const StationsPerTurn = 256

// ArcChordsPerTurn is the number of chords a full turn of a circular profile
// segment is cut into (agent-docs/helix-design.md §5.4, §11 PR 3): an arc of sweep
// Δ takes ⌈ArcChordsPerTurn·Δ/2π⌉. Every chord cell enters the crossing audit
// beside the helix stations, so the count is held where a round-wire spring of
// a few turns stays inside the audit's pair budget.
const ArcChordsPerTurn = 16

// MaxStations is Table CS row CS8's station ceiling: 128 turns at
// StationsPerTurn.
const MaxStations = 1 << 15

// Payload is the evaluator's record of a coil (agent-docs/helix-design.md): the
// authenticated profile and its plane frame, the axis resolved into the plane
// with the side that puts the profile on its positive side, the pitch, the
// turn count, the hand and the accumulated placement — what a placement
// re-runs §5 from — plus the build that record produced. Build evaluates it
// over topology nodes and it implements topo.Payload
// (agent-docs/evaluator-design.md §8).
//
// Verts is the held vertex table, station-major (§5.3); VertexBound is each
// vertex's β of §5.4 and Delta the largest of them; MaxRound is the largest
// station rounding; Tris is the globally oriented held triangle set, walls
// first, then capStart and capEnd.
type Payload struct {
	Profile         momentinput.Profile
	Frame           r3.Frame
	Line            revolveaxis.Line2
	Side            int
	Pitch           float64
	Turns           float64
	LeftHand        bool
	StationsPerTurn int64
	// WholeLines keeps every profile line as one chord: a derived coil such
	// as Thread bounds its departure through StationsPerTurn instead.
	WholeLines bool
	// Fine lists the station steps a derived coil splits further, near the rims its faces cross at a small angle
	// (agent-docs/thread-design.md T9). Every rebuild and placement repeats them. It is set only with WholeLines.
	Fine  []coil.StationRun
	Xform r3.Transform

	Verts       []r3.Vec
	VertexBound []float64
	Tris        [][3]int
	Delta       float64
	MaxRound    float64

	// Held is the crossing audit of the held shell, which the build leaves unrun.
	Held *topo.HeldCheck

	// Walls keeps each straight profile line's ends as the build read them, so that WallScrews walks no station
	// chain. The build sets it from Profile.
	Walls []WallLine

	// arcAreas keeps wallAreas' arc brackets for Placed, the only rebuild that
	// keeps the profile, axis, pitch and turns they were read from.
	arcAreas []coil.Iv
}

// WallLine is one straight profile line in walk order: the segment it is, its two ends, and the plane round of each.
type WallLine struct {
	Segment            int
	From, To           sectionrecord.Point2
	FromRound, ToRound float64
}

// Transform is the accumulated rigid placement.
func (cp Payload) Transform() r3.Transform { return cp.Xform }

// ProvesSimple implements topo.SimpleProver. CP5 proves the true coil simple
// from CS5 and CS6 (agent-docs/helix-design.md Table CD row CD1). It states
// nothing about the held shell, which HeldMeshCheck audits. A coil is always a
// solid, so the sheet audit never reaches this method; it states the answer for
// any caller that asks.
func (cp Payload) ProvesSimple(context.Context) bool { return true }

// HeldMeshCheck implements topo.HeldChecker: the crossing audit that proves the
// held shell embedded (Table CS row CS9). The build decides nothing from it.
func (cp Payload) HeldMeshCheck() *topo.HeldCheck { return cp.Held }

// Record supplies the resolved axis and recorded sweep to the shell builder.
func (cp Payload) Record() (Record, error) {
	return Read(cp.input())
}

// Loops reads the recorded profile's station chain, which Record and BuildBody
// read too. A caller that checks its size first hands it on to BuildBodyLoops.
func (cp Payload) Loops() (coil.Profile, error) {
	return cp.input().loops()
}

func (cp Payload) input() Input {
	stationsPerTurn := cp.StationsPerTurn
	if stationsPerTurn == 0 {
		stationsPerTurn = StationsPerTurn
	}
	return Input{
		Profile: cp.Profile, Frame: cp.Frame, Transform: cp.Xform,
		Axis: AxisInput{
			AU: cp.Line.AU, AV: cp.Line.AV, AUBound: cp.Line.AUBound, AVBound: cp.Line.AVBound,
			DU: cp.Line.DU, DV: cp.Line.DV, DUBound: cp.Line.DUBound, DVBound: cp.Line.DVBound,
			Side: cp.Side,
		},
		Pitch: cp.Pitch, Turns: cp.Turns, LeftHand: cp.LeftHand,
		StationsPerTurn: stationsPerTurn, MaxStations: MaxStations,
		ArcChordsPerTurn: ArcChordsPerTurn, WholeLines: cp.WholeLines, Fine: cp.Fine,
	}
}

// Placed re-runs §5 from the record under the composed motion (§5.6, Table CD
// row CD7): the stations, the held table, β, δ, the orientation and the audit
// are rebuilt, so δ never accumulates across placements. Volume and Area
// read the record's closed forms under the composed map (§5.3), so they move
// only by that map's determinant and defect.
func (cp Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	return BuildBody(ctx, env, Payload{
		Profile:         cp.Profile,
		Frame:           cp.Frame,
		Line:            cp.Line,
		Side:            cp.Side,
		Pitch:           cp.Pitch,
		Turns:           cp.Turns,
		LeftHand:        cp.LeftHand,
		StationsPerTurn: cp.StationsPerTurn,
		WholeLines:      cp.WholeLines,
		Fine:            cp.Fine,
		Xform:           composed,
		arcAreas:        cp.arcAreas,
	})
}

// SurveyClass names the payload class a staged survey diagnostic reports
// (internal/verifypublish): the root type name this payload had before it moved.
func (Payload) SurveyClass() string { return "coilPayload" }
