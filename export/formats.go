package export

import (
	"context"
	"fmt"
	"io"
	"strconv"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// STL writes body as deterministic ASCII STL at the requested chord tolerance.
// The mesh defaults to decad.VerifyNone; pass decad.WithVerification to demand
// stronger proofs. A sheet produces an open STL file even though STL uses the
// words "solid" and "endsolid". ctx, w, and body must not be nil.
//
// The file reaches w in blocks of 32 KiB and one shorter last one. The first
// error of w is returned wrapped, and w is not called after it; a write that
// takes fewer bytes without an error is [io.ErrShortWrite]. Once the export
// sees ctx canceled it returns ctx.Err() and calls w no more, so w then holds
// only the whole blocks already sent. A cancellation after the last check is not
// seen. A mesh with no normal for some triangle leaves w untouched.
func STL(ctx context.Context, w io.Writer, body *decad.Body, tol units.Value, opts ...decad.TessellateOption) error {
	if ctx == nil {
		return fmt.Errorf("export: STL: %w: nil context", decad.ErrDegenerate)
	}
	if w == nil {
		return fmt.Errorf("export: STL: %w: nil writer", decad.ErrDegenerate)
	}
	mesh, err := tessellateForExport(ctx, body, tol, opts)
	if err != nil {
		return err
	}
	return writeSTL(ctx, w, mesh)
}

// meshSource is a triangle mesh a writer reads: a body's tessellation or an
// imported mesh body.
type meshSource interface {
	Vertices() []r3.Vec
	Triangles() [][3]int
}

// writeSTL writes the mesh as deterministic ASCII STL.
func writeSTL(ctx context.Context, w io.Writer, mesh meshSource) error {
	vertices, triangles := mesh.Vertices(), mesh.Triangles()
	if err := ctx.Err(); err != nil {
		return err
	}
	out := newBlockWriter(w)
	line := make([]byte, 0, 128)
	line = append(line, "solid decad\n"...)
	_, _ = out.Write(line)
	normals, err := triangleNormals(vertices, triangles)
	if err != nil {
		return fmt.Errorf("export: STL: %w", err)
	}
	// Each vertex is a corner of several facets, and a shortest-form float is the
	// writer's main cost. Its text is made once and copied for every use.
	text := make([]byte, 0, 48*len(vertices))
	ends := make([]int, len(vertices)+1)
	for i, v := range vertices {
		if err := ctx.Err(); err != nil {
			return err
		}
		text = appendPoint(text, v)
		ends[i+1] = len(text)
	}
	var last r3.Vec
	var lastText []byte
	for i, tri := range triangles {
		if err := ctx.Err(); err != nil {
			return err
		}
		// Facets of one flat face follow each other and share a normal.
		if normal := normals[i]; i == 0 || normal != last {
			last, lastText = normal, appendPoint(lastText[:0], normal)
		}
		line = append(line[:0], "  facet normal "...)
		line = append(line, lastText...)
		line = append(line, "\n    outer loop\n"...)
		for _, index := range tri {
			line = append(line, "      vertex "...)
			line = append(line, text[ends[index]:ends[index+1]]...)
			line = append(line, '\n')
		}
		line = append(line, "    endloop\n  endfacet\n"...)
		_, _ = out.Write(line)
	}
	line = append(line[:0], "endsolid decad\n"...)
	_, _ = out.Write(line)
	if err := out.Flush(); err != nil {
		return fmt.Errorf("export: STL write failed: %w", err)
	}
	return nil
}

// OBJ writes body as deterministic Wavefront OBJ at the requested chord
// tolerance. The mesh defaults to decad.VerifyNone; pass
// decad.WithVerification to demand stronger proofs. ctx, w, and body must not
// be nil.
//
// The file reaches w as [STL] sends it: in blocks, with the same errors and the
// same cancellation.
func OBJ(ctx context.Context, w io.Writer, body *decad.Body, tol units.Value, opts ...decad.TessellateOption) error {
	if ctx == nil {
		return fmt.Errorf("export: OBJ: %w: nil context", decad.ErrDegenerate)
	}
	if w == nil {
		return fmt.Errorf("export: OBJ: %w: nil writer", decad.ErrDegenerate)
	}
	mesh, err := tessellateForExport(ctx, body, tol, opts)
	if err != nil {
		return err
	}
	return writeOBJ(ctx, w, mesh)
}

// writeOBJ writes the mesh as deterministic Wavefront OBJ.
func writeOBJ(ctx context.Context, w io.Writer, mesh meshSource) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	out := newBlockWriter(w)
	line := make([]byte, 0, 128)
	for _, v := range mesh.Vertices() {
		if err := ctx.Err(); err != nil {
			return err
		}
		line = append(line[:0], "v "...)
		line = appendCoord(line, v.X)
		line = append(line, ' ')
		line = appendCoord(line, v.Y)
		line = append(line, ' ')
		line = appendCoord(line, v.Z)
		line = append(line, '\n')
		_, _ = out.Write(line)
	}
	for _, tri := range mesh.Triangles() {
		if err := ctx.Err(); err != nil {
			return err
		}
		line = append(line[:0], "f "...)
		line = strconv.AppendInt(line, int64(tri[0]+1), 10)
		line = append(line, ' ')
		line = strconv.AppendInt(line, int64(tri[1]+1), 10)
		line = append(line, ' ')
		line = strconv.AppendInt(line, int64(tri[2]+1), 10)
		line = append(line, '\n')
		_, _ = out.Write(line)
	}
	if err := out.Flush(); err != nil {
		return fmt.Errorf("export: OBJ write failed: %w", err)
	}
	return nil
}

func tessellateForExport(ctx context.Context, body *decad.Body, tol units.Value, opts []decad.TessellateOption) (*decad.Mesh, error) {
	if body == nil {
		return nil, fmt.Errorf("export: %w: nil body", decad.ErrDegenerate)
	}
	options := make([]decad.TessellateOption, 0, len(opts)+1)
	options = append(options, decad.WithVerification(decad.VerifyNone))
	options = append(options, opts...)
	return body.Tessellate(ctx, tol, options...)
}

type stickyWriter struct {
	w   io.Writer
	err error
}

func (sw *stickyWriter) printf(format string, args ...any) {
	if sw.err != nil {
		return
	}
	_, sw.err = fmt.Fprintf(sw.w, format, args...)
}

func (sw *stickyWriter) write(p []byte) {
	if sw.err != nil {
		return
	}
	_, sw.err = sw.w.Write(p)
}

// appendPoint appends p's three coordinates, separated by one space.
func appendPoint(dst []byte, p r3.Vec) []byte {
	dst = appendCoord(dst, p.X)
	dst = append(dst, ' ')
	dst = appendCoord(dst, p.Y)
	dst = append(dst, ' ')
	return appendCoord(dst, p.Z)
}

func appendCoord(dst []byte, x float64) []byte {
	if x == 0 {
		x = 0
	}
	return strconv.AppendFloat(dst, x, 'g', -1, 64)
}
