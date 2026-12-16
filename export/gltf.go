package export

import (
	"bytes"
	"context"
	"encoding/base64"
	"encoding/binary"
	"encoding/json"
	"fmt"
	"io"
	"math"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

const (
	gltfFloat         = 5126  // FLOAT component type
	gltfUnsignedInt   = 5125  // UNSIGNED_INT component type
	gltfArrayBuffer   = 34962 // ARRAY_BUFFER buffer view target
	gltfElementBuffer = 34963 // ELEMENT_ARRAY_BUFFER buffer view target
	gltfTriangles     = 4     // TRIANGLES primitive mode
	gltfMetersPerMM   = 1e-3

	gltfDataURI = "data:application/octet-stream;base64,"
	// gltfTail closes the buffer's URI, the buffer, the buffer list and the document.
	gltfTail = `"}]}`
	// gltfEnd is how a document with an empty data URI ends.
	gltfEnd = `"uri":"` + gltfDataURI + gltfTail
)

// GLTF writes body as a deterministic glTF 2.0 file at the requested chord
// tolerance: one JSON document whose single buffer is embedded as a base64
// data URI (agent-docs/format-io-design.md). The file holds one scene, one
// node, one mesh and one triangle primitive, with positions and 32-bit indices
// and no normals, materials or textures. Positions are in metres, as glTF
// requires, so every millimetre coordinate is multiplied by 0.001 and stored as
// a 32-bit float, and no axis is exchanged: decad's +Z stays +Z.
//
// The mesh defaults to decad.VerifyNone; pass decad.WithVerification to demand
// stronger proofs. A sheet writes an open mesh. ctx, w and body MUST NOT be
// nil, and tol is a positive length.
//
// The file reaches w as [STL] sends it: in blocks, with the same errors. A
// cancellation the export sees before writing leaves w untouched; one it does
// not see returns ctx.Err() with the file whole.
func GLTF(ctx context.Context, w io.Writer, body *decad.Body, tol units.Value, opts ...decad.TessellateOption) error {
	if ctx == nil {
		return fmt.Errorf("export: glTF: %w: nil context", decad.ErrDegenerate)
	}
	if w == nil {
		return fmt.Errorf("export: glTF: %w: nil writer", decad.ErrDegenerate)
	}
	mesh, err := tessellateForExport(ctx, body, tol, opts)
	if err != nil {
		return err
	}
	return writeGLTF(ctx, w, mesh)
}

// writeGLTF writes the mesh as a deterministic glTF 2.0 file. The buffer is
// never held: the document is marshalled around an empty data URI, and the
// positions and indices are encoded into the file between its two parts.
func writeGLTF(ctx context.Context, w io.Writer, mesh meshSource) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	vertices, triangles := mesh.Vertices(), mesh.Triangles()
	doc, err := buildGLTF(ctx, vertices, len(triangles))
	if err != nil {
		return err
	}
	data, err := json.Marshal(doc)
	if err != nil {
		return fmt.Errorf("export: glTF encoding failed: %w", err)
	}
	if !bytes.HasSuffix(data, []byte(gltfEnd)) {
		return fmt.Errorf("export: glTF encoding failed: the document does not end in its buffer URI")
	}

	out := newBlockWriter(w)
	_, _ = out.Write(data[:len(data)-len(gltfTail)])
	writeGLTFBuffer(out, vertices, triangles)
	_, _ = out.Write([]byte(gltfTail + "\n"))
	if err := out.Flush(); err != nil {
		return fmt.Errorf("export: glTF write failed: %w", err)
	}
	return ctx.Err()
}

// writeGLTFBuffer writes the base64 text of the buffer: the positions, then the
// indices, little-endian. w keeps its first error, so none is handled here.
func writeGLTFBuffer(w io.Writer, vertices []r3.Vec, triangles [][3]int) {
	enc := base64.NewEncoder(base64.StdEncoding, w)
	chunk := make([]byte, 0, 3<<10)
	add := func(v uint32) {
		chunk = binary.LittleEndian.AppendUint32(chunk, v)
		if len(chunk) == cap(chunk) {
			_, _ = enc.Write(chunk)
			chunk = chunk[:0]
		}
	}
	for _, v := range vertices {
		for _, f := range gltfPosition(v) {
			add(math.Float32bits(f))
		}
	}
	for _, tri := range triangles {
		for _, index := range tri {
			add(uint32(index))
		}
	}
	_, _ = enc.Write(chunk)
	_ = enc.Close()
}

// gltfPosition is v as the buffer stores it: in metres, with negative zero as
// zero.
func gltfPosition(v r3.Vec) [3]float32 {
	var out [3]float32
	for k, c := range [3]float64{v.X, v.Y, v.Z} {
		if f := float32(c * gltfMetersPerMM); f != 0 {
			out[k] = f
		}
	}
	return out
}

type gltfDocument struct {
	Asset       gltfAsset        `json:"asset"`
	Scene       int              `json:"scene"`
	Scenes      []gltfScene      `json:"scenes"`
	Nodes       []gltfNode       `json:"nodes"`
	Meshes      []gltfMesh       `json:"meshes"`
	Accessors   []gltfAccessor   `json:"accessors"`
	BufferViews []gltfBufferView `json:"bufferViews"`
	Buffers     []gltfBuffer     `json:"buffers"`
}

type gltfAsset struct {
	Version   string `json:"version"`
	Generator string `json:"generator"`
}

type gltfScene struct {
	Nodes []int `json:"nodes"`
}

type gltfNode struct {
	Mesh int `json:"mesh"`
}

type gltfMesh struct {
	Primitives []gltfPrimitive `json:"primitives"`
}

type gltfPrimitive struct {
	Attributes map[string]int `json:"attributes"`
	Indices    int            `json:"indices"`
	Mode       int            `json:"mode"`
}

type gltfAccessor struct {
	BufferView    int       `json:"bufferView"`
	ComponentType int       `json:"componentType"`
	Count         int       `json:"count"`
	Type          string    `json:"type"`
	Min           []float64 `json:"min,omitempty"`
	Max           []float64 `json:"max,omitempty"`
}

type gltfBufferView struct {
	Buffer     int `json:"buffer"`
	ByteOffset int `json:"byteOffset"`
	ByteLength int `json:"byteLength"`
	Target     int `json:"target"`
}

type gltfBuffer struct {
	ByteLength int    `json:"byteLength"`
	URI        string `json:"uri"`
}

// buildGLTF returns the document of a mesh of these vertices and this many
// triangles, with an empty data URI for its buffer.
func buildGLTF(ctx context.Context, vertices []r3.Vec, triangles int) (gltfDocument, error) {
	if len(vertices) == 0 || triangles == 0 {
		return gltfDocument{}, fmt.Errorf("export: glTF: %w: the mesh is empty", decad.ErrDegenerate)
	}
	positionBytes := 12 * len(vertices)
	indexBytes := 12 * triangles
	lo := [3]float64{math.Inf(1), math.Inf(1), math.Inf(1)}
	hi := [3]float64{math.Inf(-1), math.Inf(-1), math.Inf(-1)}
	for i, v := range vertices {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return gltfDocument{}, err
			}
		}
		for k, f := range gltfPosition(v) {
			lo[k] = min(lo[k], float64(f))
			hi[k] = max(hi[k], float64(f))
		}
	}
	return gltfDocument{
		Asset:  gltfAsset{Version: "2.0", Generator: "decad"},
		Scene:  0,
		Scenes: []gltfScene{{Nodes: []int{0}}},
		Nodes:  []gltfNode{{Mesh: 0}},
		Meshes: []gltfMesh{{Primitives: []gltfPrimitive{{Attributes: map[string]int{"POSITION": 0}, Indices: 1, Mode: gltfTriangles}}}},
		Accessors: []gltfAccessor{
			{BufferView: 0, ComponentType: gltfFloat, Count: len(vertices), Type: "VEC3", Min: lo[:], Max: hi[:]},
			{BufferView: 1, ComponentType: gltfUnsignedInt, Count: 3 * triangles, Type: "SCALAR"},
		},
		BufferViews: []gltfBufferView{
			{Buffer: 0, ByteOffset: 0, ByteLength: positionBytes, Target: gltfArrayBuffer},
			{Buffer: 0, ByteOffset: positionBytes, ByteLength: indexBytes, Target: gltfElementBuffer},
		},
		Buffers: []gltfBuffer{{ByteLength: positionBytes + indexBytes, URI: gltfDataURI}},
	}, nil
}
