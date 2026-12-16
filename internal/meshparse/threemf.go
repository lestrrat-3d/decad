package meshparse

import (
	"archive/zip"
	"bytes"
	"context"
	"encoding/xml"
	"errors"
	"fmt"
	"io"
	"math"
	"strconv"
	"strings"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

// threeMFUnits is the length of each 3MF unit in millimetres.
var threeMFUnits = map[string]float64{
	"micron": 1e-3, "millimeter": 1, "centimeter": 10, "meter": 1000, "inch": 25.4, "foot": 304.8,
}

// maxComponentDepth bounds how deep components may nest.
const maxComponentDepth = 16

// threeMFObject is one <object> of the model: a mesh, or components that place
// other objects.
type threeMFObject struct {
	typ        string
	vertices   []r3.Vec
	triangles  [][3]int
	components []threeMFComponent
	hasMesh    bool
	// refused counts the elements readPlainRun failed to take since the last one
	// it took.
	refused int
}

// productionNamespace is the namespace of the 3MF production extension. Its
// path attribute on a component or build item names the package part that holds
// the object.
const productionNamespace = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"

type threeMFComponent struct {
	object string
	// part is the production path as written, empty when there is none.
	part      string
	transform r3.Transform
}

type threeMFItem struct {
	object string
	// part is the production path as written, empty when there is none.
	part      string
	transform r3.Transform
}

// ThreeMF reads a 3MF package into a welded mesh. Every build item that is not
// a support is read: its mesh, or the meshes of its components, moved by the
// transforms on the item and its components and scaled from the model's unit to
// millimetres. Vertices with identical coordinates are welded, as [STL] does.
//
// A transform must be rigid: a rotation, a translation, or a reflection. One
// that scales or shears is [decaderr.ErrUnsupported]. Only the model part is
// read: a followed component or build item whose production path names another
// part is [decaderr.ErrUnsupported]. Materials, colours, textures, slices, beam
// lattices and other extensions are ignored. ctx and r MUST NOT be nil. A
// package that is not a well-formed 3MF model is [ErrMalformed] and one past a
// limit is [ErrTooLarge].
func ThreeMF(ctx context.Context, r io.Reader, l Limits) (Mesh, error) {
	data, err := readAll(r, l)
	if err != nil {
		return Mesh{}, err
	}
	zr, err := zip.NewReader(bytes.NewReader(data), int64(len(data)))
	if err != nil {
		return Mesh{}, fmt.Errorf("3MF: %w: not a zip package: %s", ErrMalformed, err)
	}
	model, modelXML, err := readModelPart(zr, l, len(data))
	if err != nil {
		return Mesh{}, err
	}
	scale, objects, items, err := parseModel(ctx, modelXML, l)
	if err != nil {
		return Mesh{}, err
	}
	if len(items) == 0 {
		return Mesh{}, fmt.Errorf("3MF: %w: the build holds no item", ErrMalformed)
	}
	w := newWelder()
	known := &emptyWalks{}
	var triangles [][3]int
	// left is how many more vertices the walk may place (design row T11).
	left := vertexLimit(l.Triangles, objects)
	// placed counts the vertices welded over the read, for the context polls.
	placed := 0
	for _, item := range items {
		if err := ctx.Err(); err != nil {
			return Mesh{}, err
		}
		err := emit(ctx, objects, model, known, item.object, item.part, item.transform, scale, 0, w, &triangles,
			&left, &placed, l)
		if err != nil {
			return Mesh{}, err
		}
	}
	if len(triangles) == 0 {
		return Mesh{}, fmt.Errorf("3MF: %w: the build holds no triangle", ErrMalformed)
	}
	return w.mesh(triangles), nil
}

// vertexLimit is three vertices for each triangle of the limit plus every vertex
// the objects declare, or the largest int where that does not fit. A walk that
// places each object with an unused vertex at most once stays within it.
func vertexLimit(triangles int, objects map[string]*threeMFObject) int {
	declared := 0
	for _, obj := range objects {
		declared += len(obj.vertices)
	}
	if triangles > (math.MaxInt-declared)/3 {
		return math.MaxInt
	}
	return 3*triangles + declared
}

// emit adds the triangles of the object id, moved by the transform to its
// parent's frame. parent maps the object's frame to the item's. path is the
// production path of the reference to the object, and model the part that
// objects was read from. left is how many more vertices may be placed, and
// placed how many have been: ctx.Err is called after every pollEvery of them.
func emit(ctx context.Context, objects map[string]*threeMFObject, model modelPart, known *emptyWalks,
	id, path string, parent r3.Transform,
	scale float64, depth int, w *welder, triangles *[][3]int, left, placed *int, l Limits) error {
	if depth > maxComponentDepth {
		return fmt.Errorf("3MF: %w: components nest deeper than %d", ErrMalformed, maxComponentDepth)
	}
	// Ids are unique within a part only, so the root's object of the same id is
	// not the one meant.
	if path != "" && !model.named(path) {
		return fmt.Errorf("3MF: %w: object %q is in package part %q, which is not read",
			decaderr.ErrUnsupported, id, path)
	}
	obj, ok := objects[id]
	if !ok {
		return fmt.Errorf("3MF: %w: object %q is not defined", ErrMalformed, id)
	}
	if isSupport(obj) {
		return nil
	}
	// A walk that adds nothing is not made: the instances under one object can
	// number its fan-out to the power of the depth.
	walk, err := known.of(ctx, objects, model, id)
	if err != nil {
		return err
	}
	if walk.empty && depth+walk.height <= maxComponentDepth {
		return nil
	}
	if obj.hasMesh {
		// Both limits are asked before anything of the instance is placed, the
		// triangles first.
		if len(obj.triangles) > l.Triangles-len(*triangles) {
			return fmt.Errorf("3MF: %w: more than %d triangles", ErrTooLarge, l.Triangles)
		}
		if len(obj.vertices) > *left {
			return fmt.Errorf("3MF: %w: the build places more than %d vertices", ErrTooLarge,
				vertexLimit(l.Triangles, objects))
		}
		*left -= len(obj.vertices)
		index := make([]int, len(obj.vertices))
		for i, v := range obj.vertices {
			p := parent.Apply(v)
			index[i] = w.add(r3.Vec{X: p.X * scale, Y: p.Y * scale, Z: p.Z * scale})
			*placed++
			if *placed%pollEvery == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
		}
		for _, t := range obj.triangles {
			tri := [3]int{index[t[0]], index[t[1]], index[t[2]]}
			if parent.IsReflection() {
				tri[1], tri[2] = tri[2], tri[1]
			}
			*triangles = append(*triangles, tri)
		}
	}
	for _, c := range obj.components {
		if err := ctx.Err(); err != nil {
			return err
		}
		next, err := c.transform.Then(parent)
		if err != nil {
			return fmt.Errorf("3MF: %w: a component transform is not finite", ErrMalformed)
		}
		err = emit(ctx, objects, model, known, c.object, c.part, next, scale, depth+1, w, triangles, left, placed, l)
		if err != nil {
			return err
		}
	}
	return nil
}

// modelPart is the part a package's objects were read from.
type modelPart struct {
	// name is the entry's name, without a leading slash.
	name string
	// entries holds the package's entries by name, without a leading slash.
	entries map[string]*zip.File
}

// named reports whether a production path names the model part. Part names are
// the same without regard to ASCII case, but a path that spells another entry of
// the package exactly names that entry.
func (m modelPart) named(path string) bool {
	path = strings.TrimPrefix(path, "/")
	if path == m.name {
		return true
	}
	if _, other := m.entries[path]; other || len(path) != len(m.name) {
		return false
	}
	for i := range len(path) {
		if lowerASCII(path[i]) != lowerASCII(m.name[i]) {
			return false
		}
	}
	return true
}

func lowerASCII(c byte) byte {
	if 'A' <= c && c <= 'Z' {
		return c + 'a' - 'A'
	}
	return c
}

func isSupport(obj *threeMFObject) bool { return obj.typ == "support" || obj.typ == "solidsupport" }

// emptyWalk is what is known of walking one object: whether the walk can add no
// vertex and meets no missing object and no reference to another part, and if
// so how many levels of components it goes down. An object that is not empty is
// never skipped.
type emptyWalk struct {
	empty  bool
	height int
}

// emptyWalks finds the emptyWalk of the objects of one read.
type emptyWalks struct {
	found map[string]emptyWalk
	// looked counts the components taken, over the read, for the context polls.
	looked int
}

// of gives the emptyWalk of the defined object id. It keeps at most
// maxComponentDepth+1 objects open, on a stack of its own, and calls ctx.Err
// after every pollEvery components taken; that error is returned as it is.
//
// The work over one read is linear in the objects and components. An object's
// finding is kept, so its components are taken once, except when more objects
// would be open than the limit: then the object asked about lies over a chain
// too long for any depth, or over something not empty, so walking it ends the
// read with an error. Each later such stop is inside that walk, at a deeper
// level, so there are at most maxComponentDepth+1 of them.
func (w *emptyWalks) of(ctx context.Context, objects map[string]*threeMFObject, model modelPart,
	id string) (emptyWalk, error) {
	if walk, ok := w.found[id]; ok {
		return walk, nil
	}
	if w.found == nil {
		w.found = map[string]emptyWalk{}
	}
	type open struct {
		id   string
		obj  *threeMFObject
		next int
		walk emptyWalk
	}
	var stack []open
	begin := func(id string, obj *threeMFObject) {
		// An object reads as not empty while it is on the stack, so one that
		// lies on a cycle stays not empty.
		w.found[id] = emptyWalk{}
		switch {
		case isSupport(obj):
			w.found[id] = emptyWalk{empty: true}
		case len(obj.vertices) == 0:
			stack = append(stack, open{id: id, obj: obj, walk: emptyWalk{empty: true}})
		}
	}
	begin(id, objects[id])
	for len(stack) > 0 {
		top := &stack[len(stack)-1]
		if !top.walk.empty || top.next == len(top.obj.components) {
			w.found[top.id] = top.walk
			stack = stack[:len(stack)-1]
			continue
		}
		c := top.obj.components[top.next]
		child := c.object
		obj, defined := objects[child]
		// emit refuses a reference to another part, so it must get there.
		if !defined || c.part != "" && !model.named(c.part) {
			top.walk.empty = false
			continue
		}
		walk, seen := w.found[child]
		if !seen {
			if len(stack) > maxComponentDepth && !isSupport(obj) && len(obj.vertices) == 0 {
				// Only the object asked about keeps "not empty": the others
				// that are open are unknown, and are looked at again if asked.
				for _, o := range stack[1:] {
					delete(w.found, o.id)
				}
				break
			}
			begin(child, obj) // the same component is read again once the child is done
			continue
		}
		top.walk.empty = walk.empty
		top.walk.height = max(top.walk.height, walk.height+1)
		top.next++
		w.looked++
		if w.looked%pollEvery == 0 {
			if err := ctx.Err(); err != nil {
				return emptyWalk{}, err
			}
		}
	}
	return w.found[id], nil
}

// readModelPart opens the package's model part: the target of the 3D model
// relationship in _rels/.rels, or 3D/3dmodel.model when there is none. It
// returns that part and its bytes; pkg is the package's size in bytes.
func readModelPart(zr *zip.Reader, l Limits, pkg int) (modelPart, []byte, error) {
	files := map[string]*zip.File{}
	for _, f := range zr.File {
		files[strings.TrimPrefix(f.Name, "/")] = f
	}
	name := "3D/3dmodel.model"
	if rels, ok := files["_rels/.rels"]; ok {
		raw, err := readPart(rels, l, pkg)
		if err != nil {
			return modelPart{}, nil, err
		}
		var parsed struct {
			Relationships []struct {
				Type   string `xml:"Type,attr"`
				Target string `xml:"Target,attr"`
			} `xml:"Relationship"`
		}
		if err := xml.Unmarshal(raw, &parsed); err != nil {
			return modelPart{}, nil, fmt.Errorf("3MF: %w: _rels/.rels: %s", ErrMalformed, err)
		}
		for _, rel := range parsed.Relationships {
			if strings.HasSuffix(rel.Type, "/3dmodel") {
				name = strings.TrimPrefix(rel.Target, "/")
			}
		}
	}
	part, ok := files[name]
	if !ok {
		return modelPart{}, nil, fmt.Errorf("3MF: %w: the package has no model part %q", ErrMalformed, name)
	}
	data, err := readPart(part, l, pkg)
	return modelPart{name: name, entries: files}, data, err
}

// readPart reads one zip entry, refusing a part that expands past the byte limit.
func readPart(f *zip.File, l Limits, pkg int) ([]byte, error) {
	rc, err := f.Open()
	if err != nil {
		return nil, fmt.Errorf("3MF: %w: %s: %s", ErrMalformed, f.Name, err)
	}
	defer func() { _ = rc.Close() }()
	data, err := readSized(ProbeReader(rc, l.Bytes), min(entrySize(f, pkg), ProbeLimit(l.Bytes)))
	if err != nil {
		return nil, fmt.Errorf("3MF: %w: %s: %s", ErrMalformed, f.Name, err)
	}
	if int64(len(data)) > l.Bytes {
		return nil, fmt.Errorf("3MF: %w: part %s expands past %d bytes", ErrTooLarge, f.Name, l.Bytes)
	}
	return data, nil
}

// parseModel reads the model part's unit scale, objects and build items.
func parseModel(ctx context.Context, data []byte, l Limits) (float64, map[string]*threeMFObject, []threeMFItem, error) {
	source := &plainReader{data: data}
	dec := xml.NewDecoder(source)
	scale := 1.0
	objects := map[string]*threeMFObject{}
	var items []threeMFItem
	var current *threeMFObject
	inMesh, triangleCount := false, 0
	attr := func(se xml.StartElement, name string) string {
		for _, a := range se.Attr {
			if a.Name.Local == name {
				return a.Value
			}
		}
		return ""
	}
	productionPath := func(se xml.StartElement) string {
		for _, a := range se.Attr {
			if a.Name.Space == productionNamespace && a.Name.Local == "path" && a.Value != "" {
				return a.Value
			}
		}
		return ""
	}
	number := func(se xml.StartElement, name string) (float64, error) {
		f, err := strconv.ParseFloat(attr(se, name), 64)
		if err != nil || math.IsNaN(f) || math.IsInf(f, 0) {
			return 0, fmt.Errorf("3MF: %w: %s=%q is not a finite number", ErrMalformed, name, attr(se, name))
		}
		return f, nil
	}
	// tick polls ctx before every pollEvery-th token. readPlainRun counts its
	// tokens in step and stops short of the next poll.
	step := 0
	tick := func() error {
		if step%pollEvery == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		step++
		return nil
	}
	malformed := func(err error) error {
		return fmt.Errorf("3MF: %w: the model is not well-formed XML: %s", ErrMalformed, err)
	}
	for {
		if err := tick(); err != nil {
			return 0, nil, nil, err
		}
		tok, err := dec.Token()
		if errors.Is(err, io.EOF) {
			break
		}
		if err != nil {
			return 0, nil, nil, malformed(err)
		}
		switch t := tok.(type) {
		case xml.StartElement:
			switch t.Name.Local {
			case "model":
				if u := attr(t, "unit"); u != "" {
					s, ok := threeMFUnits[u]
					if !ok {
						return 0, nil, nil, fmt.Errorf("3MF: %w: unknown unit %q", ErrMalformed, u)
					}
					scale = s
				}
			case "object":
				id := attr(t, "id")
				if id == "" {
					return 0, nil, nil, fmt.Errorf("3MF: %w: an object has no id", ErrMalformed)
				}
				current = &threeMFObject{typ: attr(t, "type")}
				objects[id] = current
			case "mesh":
				if current == nil {
					return 0, nil, nil, fmt.Errorf("3MF: %w: a mesh outside an object", ErrMalformed)
				}
				inMesh, current.hasMesh = true, true
			case "vertex":
				if current == nil || !inMesh {
					return 0, nil, nil, fmt.Errorf("3MF: %w: a vertex outside a mesh", ErrMalformed)
				}
				var c [3]float64
				for k, n := range []string{"x", "y", "z"} {
					if c[k], err = number(t, n); err != nil {
						return 0, nil, nil, err
					}
				}
				current.vertices = append(current.vertices, r3.Vec{X: c[0], Y: c[1], Z: c[2]})
			case "triangle":
				if current == nil || !inMesh {
					return 0, nil, nil, fmt.Errorf("3MF: %w: a triangle outside a mesh", ErrMalformed)
				}
				triangleCount++
				if triangleCount > l.Triangles {
					return 0, nil, nil, fmt.Errorf("3MF: %w: more than %d triangles", ErrTooLarge, l.Triangles)
				}
				var tri [3]int
				for k, n := range []string{"v1", "v2", "v3"} {
					i, err := strconv.Atoi(attr(t, n))
					if err != nil || i < 0 || i >= len(current.vertices) {
						return 0, nil, nil, fmt.Errorf("3MF: %w: triangle index %s=%q names no vertex", ErrMalformed, n, attr(t, n))
					}
					tri[k] = i
				}
				current.triangles = append(current.triangles, tri)
			case "component":
				if current == nil {
					return 0, nil, nil, fmt.Errorf("3MF: %w: a component outside an object", ErrMalformed)
				}
				tr, err := parseTransform(attr(t, "transform"))
				if err != nil {
					return 0, nil, nil, err
				}
				current.components = append(current.components, threeMFComponent{
					object: attr(t, "objectid"), part: productionPath(t), transform: tr,
				})
			case "item":
				tr, err := parseTransform(attr(t, "transform"))
				if err != nil {
					return 0, nil, nil, err
				}
				items = append(items, threeMFItem{object: attr(t, "objectid"), part: productionPath(t), transform: tr})
			}
		case xml.EndElement:
			switch t.Name.Local {
			case "object":
				current = nil
			case "mesh":
				inMesh = false
			case "vertex", "triangle":
				if current == nil || !inMesh || current.refused >= maxRefused || dec.InputOffset() != source.served {
					break
				}
				readPlainRun(source, current, &triangleCount, l, &step)
				// The line breaks of the run reach the decoder as one token of
				// their own when a '<' or the end follows, which is not counted;
				// otherwise they join the text that follows.
				if source.newlines > 0 && (source.pos >= len(data) || data[source.pos] == '<') {
					if _, err := dec.Token(); err != nil {
						return 0, nil, nil, malformed(err)
					}
				}
			}
		}
	}
	return scale, objects, items, nil
}

// parseTransform reads a 3MF transform attribute: twelve numbers, the rows of a
// 3 x 3 matrix then the translation, for a point as a row vector. An empty
// attribute is the identity. A transform that is not rigid is ErrUnsupported.
func parseTransform(s string) (r3.Transform, error) {
	if strings.TrimSpace(s) == "" {
		return r3.Identity(), nil
	}
	fields := strings.Fields(s)
	if len(fields) != 12 {
		return r3.Transform{}, fmt.Errorf("3MF: %w: a transform holds 12 numbers, got %d", ErrMalformed, len(fields))
	}
	var m [12]float64
	for i, f := range fields {
		v, err := strconv.ParseFloat(f, 64)
		if err != nil || math.IsNaN(v) || math.IsInf(v, 0) {
			return r3.Transform{}, fmt.Errorf("3MF: %w: %q is not a finite number", ErrMalformed, f)
		}
		m[i] = v
	}
	t, err := r3.FromBasis(r3.Basis{
		EX: r3.Vec{X: m[0], Y: m[1], Z: m[2]},
		EY: r3.Vec{X: m[3], Y: m[4], Z: m[5]},
		EZ: r3.Vec{X: m[6], Y: m[7], Z: m[8]},
	}, r3.Vec{X: m[9], Y: m[10], Z: m[11]})
	if err != nil {
		return r3.Transform{}, fmt.Errorf("3MF: %w: a transform that scales or shears is not read: %s", decaderr.ErrUnsupported, err)
	}
	return t, nil
}
