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
	"slices"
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

// maxOpenedParts bounds how many parts besides the model part one read opens.
const maxOpenedParts = 4096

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
// that scales or shears is [decaderr.ErrUnsupported]. A component or build item
// of the model part may name another model part of the package by a production
// extension path; that part is opened when the walk first follows such a
// reference. Materials, colours, textures, slices, beam lattices and other
// extensions are ignored. ctx and r MUST NOT be nil. A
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
	read := &parseState{}
	scale, objects, items, err := parseModel(ctx, modelXML, l, read)
	if err != nil {
		return Mesh{}, err
	}
	if len(items) == 0 {
		return Mesh{}, fmt.Errorf("3MF: %w: the build holds no item", ErrMalformed)
	}
	root := &part{name: model.name, objects: objects}
	b := &threeMFBuild{
		model: model, root: root, scale: scale, limits: l, read: read,
		room: l.Bytes - int64(len(modelXML)), declared: declaredVertices(objects), w: newWelder(), pkg: len(data),
	}
	for _, item := range items {
		if err := ctx.Err(); err != nil {
			return Mesh{}, err
		}
		if err := b.emit(ctx, root, item.object, item.part, item.transform, 0); err != nil {
			return Mesh{}, err
		}
	}
	if len(b.triangles) == 0 {
		return Mesh{}, fmt.Errorf("3MF: %w: the build holds no triangle", ErrMalformed)
	}
	return b.w.mesh(b.triangles), nil
}

// part is one model part of a package and the objects it defines. Ids are
// unique within a part only.
type part struct {
	// name is the entry's name, without a leading slash.
	name    string
	objects map[string]*threeMFObject
	// found holds what emptyWalkOf knows of the objects.
	found map[string]emptyWalk
}

// threeMFBuild is the walk of one package's build items.
type threeMFBuild struct {
	model modelPart
	root  *part
	// opened holds the other parts read so far, by entry name.
	opened map[string]*part
	// folded holds the entry names by their lower-case spelling, built when a
	// path first names no entry exactly.
	folded map[string][]string
	// scale is the model part's unit in millimetres.
	scale  float64
	limits Limits
	read   *parseState
	// room is how many more bytes the parts may expand to.
	room int64
	// declared counts the vertices of every object of the parts read.
	declared  int
	w         *welder
	triangles [][3]int
	// placed counts the vertices placed over the read.
	placed int
	// looked counts the components the finding of empty walks took, over the
	// read, for the context polls.
	looked int
	// pkg is the package's size in bytes.
	pkg int
}

func declaredVertices(objects map[string]*threeMFObject) int {
	n := 0
	for _, obj := range objects {
		n += len(obj.vertices)
	}
	return n
}

// vertexLimit is three vertices for each triangle of the limit plus every vertex
// the parts read so far declare, or the largest int where that does not fit. A
// walk that places each object with an unused vertex at most once stays within
// it.
func vertexLimit(triangles, declared int) int {
	if triangles > (math.MaxInt-declared)/3 {
		return math.MaxInt
	}
	return 3*triangles + declared
}

// emit adds the triangles of the object id, moved by the transform to its
// parent's frame. parent maps the object's frame to the item's. from is the part
// that holds the reference to the object, and path the reference's production
// path, empty for an object of that part.
func (b *threeMFBuild) emit(ctx context.Context, from *part, id, path string, parent r3.Transform, depth int) error {
	if depth > maxComponentDepth {
		return fmt.Errorf("3MF: %w: components nest deeper than %d", ErrMalformed, maxComponentDepth)
	}
	p := from
	if path != "" {
		var err error
		if p, err = b.part(ctx, path); err != nil {
			return err
		}
	}
	obj, ok := p.objects[id]
	if !ok {
		if p != b.root {
			return fmt.Errorf("3MF: %w: object %q of part %q is not defined", ErrMalformed, id, "/"+p.name)
		}
		return fmt.Errorf("3MF: %w: object %q is not defined", ErrMalformed, id)
	}
	if isSupport(obj) {
		return nil
	}
	// A walk that adds nothing is not made: the instances under one object can
	// number its fan-out to the power of the depth.
	walk, err := b.emptyWalkOf(ctx, p, id)
	if err != nil {
		return err
	}
	if walk.empty && depth+walk.height <= maxComponentDepth {
		return nil
	}
	if obj.hasMesh {
		// Both limits are asked before anything of the instance is placed, the
		// triangles first.
		if len(obj.triangles) > b.limits.Triangles-len(b.triangles) {
			return fmt.Errorf("3MF: %w: more than %d triangles", ErrTooLarge, b.limits.Triangles)
		}
		// The bound grows as parts are read, so the room is what it leaves over
		// the vertices placed, never a count kept and added to.
		if bound := vertexLimit(b.limits.Triangles, b.declared); len(obj.vertices) > bound-b.placed {
			return fmt.Errorf("3MF: %w: the build places more than %d vertices", ErrTooLarge, bound)
		}
		index := make([]int, len(obj.vertices))
		for i, v := range obj.vertices {
			at := parent.Apply(v)
			index[i] = b.w.add(r3.Vec{X: at.X * b.scale, Y: at.Y * b.scale, Z: at.Z * b.scale})
			b.placed++
			if b.placed%pollEvery == 0 {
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
			b.triangles = append(b.triangles, tri)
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
		if err := b.emit(ctx, p, c.object, c.part, next, depth+1); err != nil {
			return err
		}
	}
	return nil
}

// part is the part a production path of the model part names, read on its first
// use: the model part itself, else the entry spelled exactly so, else the one
// entry that differs from it only in ASCII case.
func (b *threeMFBuild) part(ctx context.Context, path string) (*part, error) {
	if b.model.named(path) {
		return b.root, nil
	}
	name, entry, ok := b.entryOf(path)
	if !ok {
		return nil, fmt.Errorf("3MF: %w: the package has no one part %q", ErrMalformed, path)
	}
	if p, ok := b.opened[name]; ok {
		return p, nil
	}
	p, err := b.open(ctx, name, entry)
	if err != nil {
		return nil, err
	}
	if b.opened == nil {
		b.opened = map[string]*part{}
	}
	b.opened[name] = p
	return p, nil
}

// partNamed is the part a production path names. ok is false where the path
// names no one entry, and p is nil where it names an entry that is not read yet.
func (b *threeMFBuild) partNamed(path string) (p *part, ok bool) {
	if b.model.named(path) {
		return b.root, true
	}
	name, _, ok := b.entryOf(path)
	if !ok {
		return nil, false
	}
	return b.opened[name], true
}

// entryOf is the one entry a production path names, other than by the model
// part's own name.
func (b *threeMFBuild) entryOf(path string) (string, *zip.File, bool) {
	name := strings.TrimPrefix(path, "/")
	if entry, ok := b.model.entries[name]; ok {
		return name, entry, true
	}
	if b.folded == nil {
		b.folded = map[string][]string{}
		for n := range b.model.entries {
			key := lowerName(n)
			b.folded[key] = append(b.folded[key], n)
		}
	}
	same := b.folded[lowerName(name)]
	if len(same) != 1 {
		return "", nil, false
	}
	return same[0], b.model.entries[same[0]], true
}

// open reads and parses a part other than the model part. Its build places
// nothing, its unit must be the model part's and no component of it may have a
// production path.
func (b *threeMFBuild) open(ctx context.Context, name string, entry *zip.File) (*part, error) {
	if len(b.opened) >= maxOpenedParts {
		return nil, fmt.Errorf("3MF: %w: the build follows more than %d parts besides the model part",
			ErrTooLarge, maxOpenedParts)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	data, over, err := readEntry(entry, b.room, b.pkg)
	if err != nil {
		return nil, err
	}
	if over {
		return nil, fmt.Errorf("3MF: %w: the model parts together expand past %d bytes", ErrTooLarge, b.limits.Bytes)
	}
	b.room -= int64(len(data))
	b.read.child, b.read.path = true, false
	scale, objects, _, err := parseModel(ctx, data, b.limits, b.read)
	if err != nil {
		if errors.Is(err, ErrMalformed) || errors.Is(err, ErrTooLarge) || errors.Is(err, decaderr.ErrUnsupported) {
			return nil, fmt.Errorf("part %q: %w", "/"+name, err)
		}
		return nil, err
	}
	if scale != b.scale {
		return nil, fmt.Errorf("3MF: %w: part %q has another unit than the model part",
			decaderr.ErrUnsupported, "/"+name)
	}
	if b.read.path {
		return nil, fmt.Errorf("3MF: %w: a component of part %q, which is not the model part, has a path",
			ErrMalformed, "/"+name)
	}
	b.declared += declaredVertices(objects)
	return &part{name: name, objects: objects}, nil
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

// lowerName is name with its ASCII capitals in lower case.
func lowerName(name string) string {
	b := []byte(name)
	for i := range b {
		b[i] = lowerASCII(b[i])
	}
	return string(b)
}

func lowerASCII(c byte) byte {
	if 'A' <= c && c <= 'Z' {
		return c + 'a' - 'A'
	}
	return c
}

func isSupport(obj *threeMFObject) bool { return obj.typ == "support" || obj.typ == "solidsupport" }

// emptyWalk is what is known of walking one object: whether the walk can add no
// vertex, meets no missing object and needs no part that is not read yet, and if
// so how many levels of components it goes down. An object that is not empty is
// never skipped.
type emptyWalk struct {
	empty  bool
	height int
}

// emptyWalkOf gives the emptyWalk of the defined object id of the part p. It
// keeps at most maxComponentDepth+1 objects open, on a stack of its own, and
// calls ctx.Err after every pollEvery components taken over the read; that error
// is returned as it is. It reads no part: a reference to a part that is not read
// yet makes the walk that holds it not empty, so emit reads the part where it
// always did. A path that names no one entry makes the walk not empty too, as an
// object that is not defined does: emit refuses there.
//
// An object's finding is kept with its part, so its components are taken once,
// except in two cases, which keep nothing for the objects still open. One is a
// reference to a part not read yet: the walk that follows reads the part or
// fails. The other is more objects open than the limit: the object asked about
// then lies over a chain too long for any depth, or over something not empty, so
// walking it ends the read with an error.
func (b *threeMFBuild) emptyWalkOf(ctx context.Context, p *part, id string) (emptyWalk, error) {
	if walk, ok := p.found[id]; ok {
		return walk, nil
	}
	type open struct {
		p    *part
		id   string
		obj  *threeMFObject
		next int
		walk emptyWalk
	}
	var stack []open
	begin := func(p *part, id string, obj *threeMFObject) {
		if p.found == nil {
			p.found = map[string]emptyWalk{}
		}
		// An object reads as not empty while it is on the stack, so one that
		// lies on a cycle stays not empty.
		p.found[id] = emptyWalk{}
		switch {
		case isSupport(obj):
			p.found[id] = emptyWalk{empty: true}
		case len(obj.vertices) == 0:
			stack = append(stack, open{p: p, id: id, obj: obj, walk: emptyWalk{empty: true}})
		}
	}
	begin(p, id, p.objects[id])
	for len(stack) > 0 {
		top := &stack[len(stack)-1]
		if !top.walk.empty || top.next == len(top.obj.components) {
			top.p.found[top.id] = top.walk
			stack = stack[:len(stack)-1]
			continue
		}
		c := top.obj.components[top.next]
		in := top.p
		if c.part != "" {
			read, ok := b.partNamed(c.part)
			if !ok {
				top.walk.empty = false
				continue
			}
			if read == nil {
				for _, o := range stack {
					delete(o.p.found, o.id)
				}
				return emptyWalk{}, nil
			}
			in = read
		}
		obj, defined := in.objects[c.object]
		if !defined {
			top.walk.empty = false
			continue
		}
		walk, seen := in.found[c.object]
		if !seen {
			if len(stack) > maxComponentDepth && !isSupport(obj) && len(obj.vertices) == 0 {
				// Only the object asked about keeps "not empty": the others
				// that are open are unknown, and are looked at again if asked.
				for _, o := range stack[1:] {
					delete(o.p.found, o.id)
				}
				break
			}
			begin(in, c.object, obj) // the same component is read again once the child is done
			continue
		}
		top.walk.empty = walk.empty
		top.walk.height = max(top.walk.height, walk.height+1)
		top.next++
		b.looked++
		if b.looked%pollEvery == 0 {
			if err := ctx.Err(); err != nil {
				return emptyWalk{}, err
			}
		}
	}
	return p.found[id], nil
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
	data, over, err := readEntry(f, l.Bytes, pkg)
	if err != nil {
		return nil, err
	}
	if over {
		return nil, fmt.Errorf("3MF: %w: part %s expands past %d bytes", ErrTooLarge, f.Name, l.Bytes)
	}
	return data, nil
}

// readEntry reads at most room bytes of a zip entry, and reports whether the
// entry holds more. pkg is the package's size in bytes.
func readEntry(f *zip.File, room int64, pkg int) ([]byte, bool, error) {
	rc, err := f.Open()
	if err != nil {
		return nil, false, fmt.Errorf("3MF: %w: %s: %s", ErrMalformed, f.Name, err)
	}
	defer func() { _ = rc.Close() }()
	data, err := readSized(ProbeReader(rc, room), min(entrySize(f, pkg), ProbeLimit(room)))
	if err != nil {
		return nil, false, fmt.Errorf("3MF: %w: %s: %s", ErrMalformed, f.Name, err)
	}
	return data, int64(len(data)) > room, nil
}

// parseState is what the parses of one read's parts share and report.
type parseState struct {
	// triangles counts the triangles parsed over all parts, against the limit.
	triangles int
	// child says the part is not the model part: its build, with everything in
	// it, is read as XML only.
	child bool
	// path reports that a component of a child part has a production path.
	path bool
}

// parseModel reads a model part's unit scale, objects and build items. read
// carries the triangle count across parts.
func parseModel(ctx context.Context, data []byte, l Limits, read *parseState) (float64, map[string]*threeMFObject,
	[]threeMFItem, error) {
	source := &plainReader{data: data}
	dec := xml.NewDecoder(source)
	scale := 1.0
	objects := map[string]*threeMFObject{}
	var items []threeMFItem
	var current *threeMFObject
	inMesh := false
	// ignored is how many elements deep the read is in the build of a child part.
	ignored := 0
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
			if isProductionPath(a) && a.Value != "" {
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
			if ignored > 0 || read.child && t.Name.Local == "build" {
				ignored++
				continue
			}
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
				read.triangles++
				if read.triangles > l.Triangles {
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
				if read.child && slices.ContainsFunc(t.Attr, isProductionPath) {
					read.path = true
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
			if ignored > 0 {
				ignored--
				continue
			}
			switch t.Name.Local {
			case "object":
				current = nil
			case "mesh":
				inMesh = false
			case "vertex", "triangle":
				if current == nil || !inMesh || current.refused >= maxRefused || dec.InputOffset() != source.served {
					break
				}
				readPlainRun(source, current, &read.triangles, l, &step)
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

func isProductionPath(a xml.Attr) bool {
	return a.Name.Space == productionNamespace && a.Name.Local == "path"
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
