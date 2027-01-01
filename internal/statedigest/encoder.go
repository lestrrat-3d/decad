// Package statedigest encodes a Go value graph to a canonical byte string and
// hashes it. Two graphs get the same digest exactly when they have the same
// shape: the same types, scalars, pointer sharing and identity-equality
// pattern, whatever their addresses and whatever the numeric values of their
// identities (agent-docs/body-digest-design.md).
//
// The package names no decad type. A caller passes the identity types, the
// skipped fields, the opaque pointer types, the owner field that maps a node
// to its handle, and a hook that adds side-table values after a pointer's
// first visit.
package statedigest

import (
	"context"
	"crypto/sha256"
	"encoding/binary"
	"errors"
	"fmt"
	"hash"
	"math"
	"reflect"
	"slices"
	"strings"
	"sync"
	"unsafe"
)

// ErrUnsupported is wrapped by every error the encoder returns for a value it
// cannot state: a function, a channel, an unsafe pointer, an unclassified
// synchronization value, or two map keys that encode alike.
var ErrUnsupported = errors.New("statedigest: unsupported value")

// isolatedLimit bounds the bytes of one isolated encoding (a map key ordered
// before the main walk has met it).
const isolatedLimit = 4 << 20

// maxKeyDepth bounds how many isolated key encodings run inside one another.
// They are the walker's only recursion on the graph. A map with two keys that
// each lead back to it nests them without end.
const maxKeyDepth = 1000

// pollEvery is the number of first visits between two ctx checks.
const pollEvery = 4096

// Config says what the encoder skips, relabels and extends. The zero Config
// encodes every field of every reachable value. A Config is read-only once
// passed to New.
type Config struct {
	// Skip lists, per struct type, the fields left out: result-neutral caches
	// and back-pointers.
	Skip map[reflect.Type][]string
	// OmitZero lists, per struct type, the fields that write nothing while zero, so that a value without one encodes
	// as it did before the type had the field.
	OmitZero map[reflect.Type][]string
	// RefuseTypes lists struct types the encoder will not state, with the
	// reason. A graph that reaches a value of one is ErrUnsupported: the type
	// holds live or lazily built state the digest cannot capture.
	RefuseTypes map[reflect.Type]string
	// RefuseFields lists, per struct type, fields refused with a reason while
	// they hold a non-zero value.
	RefuseFields map[reflect.Type]map[string]string
	// Opaque lists pointer types encoded as one fixed tag, never followed.
	Opaque []reflect.Type
	// IDs lists the integer types whose values of 1 or more are replaced by
	// the order of their first visit. Zero and negative values stay raw.
	IDs []reflect.Type
	// IDFields lists, per struct type, integer fields that hold a value of an
	// identity type as a plain integer. The field is relabeled in that
	// identity type's order, so it stays equal to the identity it copies.
	IDFields map[reflect.Type]map[string]reflect.Type
	// OwnerField names an interface field of a node struct. When it holds a
	// non-nil pointer, a pointer to the node is encoded as that pointer (the
	// node's handle), so a node and its handle are one entry. The field
	// itself is never encoded.
	OwnerField string
	// Prepare completes a pointed-to value on its first visit before encoding.
	Prepare func(reflect.Value)
	// Extra is called with each pointer after its pointee was encoded, on its
	// first visit only. The values it returns are encoded next. It may return
	// nil.
	Extra func(p reflect.Value) []reflect.Value
}

// Encoder holds a compiled Config. It is safe for concurrent use.
type Encoder struct {
	cfg    Config
	opaque map[reflect.Type]struct{}
	ids    map[reflect.Type]struct{}
	infos  sync.Map // reflect.Type -> *structInfo
	plain  sync.Map // reflect.Type -> bool
}

type structInfo struct {
	skip   []bool
	omit   []bool
	refuse []string // reason per field, "" for none
	idOf   []reflect.Type
	owner  int // index of the owner field, or -1
	sync   bool
}

// New compiles cfg.
func New(cfg Config) *Encoder {
	e := &Encoder{cfg: cfg, opaque: map[reflect.Type]struct{}{}, ids: map[reflect.Type]struct{}{}}
	for _, t := range cfg.Opaque {
		e.opaque[t] = struct{}{}
	}
	for _, t := range cfg.IDs {
		if !signedInteger(t) {
			panic(fmt.Sprintf("statedigest: IDs type %s is not a signed integer", t))
		}
		e.ids[t] = struct{}{}
	}
	for t, fields := range cfg.IDFields {
		for name, idType := range fields {
			f, ok := t.FieldByName(name)
			if !ok || !signedInteger(f.Type) || !signedInteger(idType) {
				panic(fmt.Sprintf("statedigest: IDFields %s.%s and its identity type must be a field and a type "+
					"of signed integer kind", t, name))
			}
		}
	}
	return e
}

// signedInteger reports whether t has a signed integer kind, the only kind the walker reads with reflect.Value.Int.
func signedInteger(t reflect.Type) bool {
	switch t.Kind() {
	case reflect.Int, reflect.Int8, reflect.Int16, reflect.Int32, reflect.Int64:
		return true
	}
	return false
}

type nodeKey struct {
	p uintptr
	n int
	t reflect.Type
}

type idKey struct {
	t reflect.Type
	v int64
}

// Walk is the result of one encoding: the digest and the first-visit order of
// every node and identity the walk met. A Walk is read-only.
type Walk struct {
	Sum   [32]byte
	nodes map[nodeKey]int
	ids   map[idKey]int
}

// Nodes returns how many pointer and slice nodes the walk visited.
func (w *Walk) Nodes() int { return len(w.nodes) }

type segment struct {
	t reflect.Type
	i int
}

type walker struct {
	e      *Encoder
	check  func() error // ctx.Err
	h      hash.Hash    // nil for an isolated encoding
	buf    []byte
	seen   map[nodeKey]int
	ids    map[idKey]int
	nextID map[reflect.Type]int
	path   []segment
	stack  []frame
	visits int
	depth  int // isolated encodings this walker runs inside
	err    error
}

// frame is a composite value with children still to encode. The walker keeps
// its own stack of them and never recurses on the graph: the depth of a graph
// grows with its size (a mesh is walked from face to neighbouring face), and a
// large one would overflow the goroutine stack.
type frame struct {
	kind   frameKind
	pathed bool            // a struct frame's field is on the path
	v      reflect.Value   // the struct, array or slice, or the pointer awaiting Extra
	list   []reflect.Value // the children of a list frame
	i      int             // the next field or element
	si     *structInfo
}

type frameKind uint8

const (
	structFrame frameKind = iota
	indexFrame            // the elements of an array or slice
	listFrame             // map keys and values, or the values Extra returned
	extraFrame            // a pointer whose pointee is being encoded
)

// Encode walks root and returns its Walk. prefix is hashed first, so a caller
// can bind settings the graph does not hold. The walk polls ctx and returns
// ctx.Err() unchanged when it is done.
func (e *Encoder) Encode(ctx context.Context, prefix []byte, root reflect.Value) (*Walk, error) {
	w := &walker{
		e: e, check: ctx.Err, h: sha256.New(), seen: map[nodeKey]int{}, ids: map[idKey]int{},
		nextID: map[reflect.Type]int{},
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	w.str(string(prefix))
	w.walk(root)
	if w.err != nil {
		return nil, w.err
	}
	w.flush()
	out := &Walk{nodes: w.seen, ids: w.ids}
	w.h.Sum(out.Sum[:0])
	return out, nil
}

// Shared returns the canonical encoding of what a and b have in common: each
// node and each identity both walks met, as the pair of its first-visit
// orders. Two pairs of walks with equal digests and equal Shared bytes have the
// same joint shape.
func Shared(a, b *Walk) []byte {
	var out []byte
	small, large, swapped := a.nodes, b.nodes, false
	if len(small) > len(large) {
		small, large, swapped = large, small, true
	}
	type pair struct{ a, b int }
	var np []pair
	for k, i := range small {
		j, ok := large[k]
		if !ok {
			continue
		}
		if swapped {
			np = append(np, pair{j, i})
			continue
		}
		np = append(np, pair{i, j})
	}
	out = appendPairs(out, 'N', np, func(p pair) (int, int) { return p.a, p.b })
	type idPair struct {
		t    string
		a, b int
	}
	var ip []idPair
	for k, i := range a.ids {
		if j, ok := b.ids[k]; ok {
			ip = append(ip, idPair{typeName(k.t), i, j})
		}
	}
	slices.SortFunc(ip, func(x, y idPair) int {
		if c := strings.Compare(x.t, y.t); c != 0 {
			return c
		}
		return x.a - y.a
	})
	out = append(out, 'I')
	out = binary.LittleEndian.AppendUint64(out, uint64(len(ip)))
	for _, p := range ip {
		out = binary.LittleEndian.AppendUint64(out, uint64(len(p.t)))
		out = append(out, p.t...)
		out = binary.LittleEndian.AppendUint64(out, uint64(p.a))
		out = binary.LittleEndian.AppendUint64(out, uint64(p.b))
	}
	return out
}

func appendPairs[T any](out []byte, tag byte, ps []T, get func(T) (int, int)) []byte {
	slices.SortFunc(ps, func(x, y T) int {
		xa, _ := get(x)
		ya, _ := get(y)
		return xa - ya
	})
	out = append(out, tag)
	out = binary.LittleEndian.AppendUint64(out, uint64(len(ps)))
	for _, p := range ps {
		a, b := get(p)
		out = binary.LittleEndian.AppendUint64(out, uint64(a))
		out = binary.LittleEndian.AppendUint64(out, uint64(b))
	}
	return out
}

func typeName(t reflect.Type) string { return t.PkgPath() + "|" + t.String() }

func (w *walker) failf(format string, args ...any) {
	if w.err != nil {
		return
	}
	var sb strings.Builder
	for i, s := range w.path {
		if i > 0 {
			sb.WriteByte('.')
		}
		sb.WriteString(s.t.Name())
		if s.i >= 0 {
			sb.WriteByte('.')
			sb.WriteString(s.t.Field(s.i).Name)
		}
	}
	w.err = fmt.Errorf("%w: %s at %s", ErrUnsupported, fmt.Sprintf(format, args...), sb.String())
}

func (w *walker) flush() {
	if w.h == nil || len(w.buf) == 0 {
		return
	}
	w.h.Write(w.buf)
	w.buf = w.buf[:0]
}

func (w *walker) room() {
	if w.h != nil && len(w.buf) > 1<<16 {
		w.flush()
	}
	if w.h == nil && len(w.buf) > isolatedLimit {
		w.failf("isolated encoding exceeds %d bytes", isolatedLimit)
	}
}

func (w *walker) u64(x uint64) {
	w.buf = binary.LittleEndian.AppendUint64(w.buf, x)
	w.room()
}

func (w *walker) tag(b byte) { w.buf = append(w.buf, b) }

func (w *walker) str(s string) {
	w.u64(uint64(len(s)))
	w.buf = append(w.buf, s...)
	w.room()
}

func (w *walker) raw(p unsafe.Pointer, n uintptr) {
	if n == 0 {
		return
	}
	b := unsafe.Slice((*byte)(p), n)
	if w.h == nil {
		w.buf = append(w.buf, b...)
		w.room()
		return
	}
	w.flush()
	w.h.Write(b)
}

func (w *walker) poll() {
	w.visits++
	if w.visits%pollEvery != 0 || w.err != nil {
		return
	}
	if err := w.check(); err != nil {
		w.err = err
	}
}

func (e *Encoder) info(t reflect.Type) *structInfo {
	if v, ok := e.infos.Load(t); ok {
		return v.(*structInfo) //nolint:forcetypeassert // the map holds only *structInfo
	}
	si := &structInfo{skip: make([]bool, t.NumField()), refuse: make([]string, t.NumField()),
		idOf: make([]reflect.Type, t.NumField()), owner: -1,
		omit: make([]bool, t.NumField())}
	switch t.PkgPath() {
	case "sync", "sync/atomic":
		si.sync = true
	}
	skipNames := e.cfg.Skip[t]
	for i := range t.NumField() {
		name := t.Field(i).Name
		si.skip[i] = slices.Contains(skipNames, name)
		si.omit[i] = slices.Contains(e.cfg.OmitZero[t], name)
		si.refuse[i] = e.cfg.RefuseFields[t][name]
		si.idOf[i] = e.cfg.IDFields[t][name]
		if e.cfg.OwnerField != "" && name == e.cfg.OwnerField && t.Field(i).Type.Kind() == reflect.Interface {
			si.owner = i
		}
	}
	e.infos.Store(t, si)
	return si
}

func (e *Encoder) isID(t reflect.Type) bool {
	_, ok := e.ids[t]
	return ok
}

// plainType reports a type whose values are hashable as raw bytes: scalars,
// arrays and structs of them with no padding, no identity type and no skipped
// field.
func (e *Encoder) plainType(t reflect.Type) bool {
	if v, ok := e.plain.Load(t); ok {
		return v.(bool) //nolint:forcetypeassert // the map holds only bool
	}
	var r bool
	switch t.Kind() {
	case reflect.Bool, reflect.Int8, reflect.Uint8, reflect.Int16, reflect.Uint16, reflect.Int32, reflect.Uint32,
		reflect.Int64, reflect.Uint64, reflect.Int, reflect.Uint, reflect.Float32, reflect.Float64:
		r = !e.isID(t)
	case reflect.Array:
		r = e.plainType(t.Elem())
	case reflect.Struct:
		si := e.info(t)
		r = !si.sync
		var sum uintptr
		for i := 0; r && i < t.NumField(); i++ {
			r = !si.skip[i] && !si.omit[i] && si.refuse[i] == "" && si.idOf[i] == nil && i != si.owner && e.plainType(t.Field(i).Type)
			sum += t.Field(i).Type.Size()
		}
		r = r && sum == t.Size()
	}
	e.plain.Store(t, r)
	return r
}

func (w *walker) id(v reflect.Value) { w.idOf(v.Type(), v.Int()) }

func (w *walker) idOf(t reflect.Type, x int64) {
	if x <= 0 {
		w.tag('-')
		w.u64(uint64(x))
		return
	}
	k := idKey{t, x}
	c, ok := w.ids[k]
	if !ok {
		w.nextID[k.t]++
		c = w.nextID[k.t]
		w.ids[k] = c
	}
	w.tag('#')
	w.u64(uint64(c))
}

// canon maps a pointer to a node onto its handle.
func (w *walker) canon(v reflect.Value) reflect.Value {
	et := v.Type().Elem()
	if et.Kind() != reflect.Struct {
		return v
	}
	si := w.e.info(et)
	if si.owner < 0 {
		return v
	}
	o := v.Elem().Field(si.owner)
	if o.IsNil() {
		return v
	}
	h := o.Elem()
	if h.Kind() != reflect.Pointer || h.IsNil() || h.Elem().Kind() != reflect.Struct {
		return v
	}
	if !holdsNode(h.Elem(), v) {
		return v
	}
	return h
}

// holdsNode reports whether the handle struct h embeds, or points to, the very node p points at. A by-value copy of
// a node keeps its Owner but is not held by that handle.
func holdsNode(h, p reflect.Value) bool {
	want := p.Pointer()
	for _, f := range h.Fields() {
		switch {
		case f.Type() == p.Type().Elem() && f.CanAddr():
			if f.Addr().Pointer() == want {
				return true
			}
		case f.Type() == p.Type() && f.Pointer() == want:
			return true
		}
	}
	return false
}

// walk encodes root and everything it reaches, depth first.
func (w *walker) walk(root reflect.Value) {
	w.visit(root)
	for w.err == nil && len(w.stack) > 0 {
		w.step()
	}
}

// step encodes the next child of the top frame, or drops a finished frame.
// visit may grow the stack, so f is not used after it.
func (w *walker) step() {
	f := &w.stack[len(w.stack)-1]
	switch f.kind {
	case structFrame:
		w.field(f)
	case indexFrame:
		if f.i == f.v.Len() {
			w.pop()
			return
		}
		f.i++
		w.visit(f.v.Index(f.i - 1))
	case listFrame:
		if f.i == len(f.list) {
			w.pop()
			return
		}
		f.i++
		w.visit(f.list[f.i-1])
	case extraFrame:
		p := f.v
		w.pop()
		extra := w.e.cfg.Extra(p)
		if len(extra) == 0 {
			return
		}
		w.tag('S')
		w.stack = append(w.stack, frame{kind: listFrame, list: extra})
	}
}

func (w *walker) pop() {
	w.stack[len(w.stack)-1] = frame{}
	w.stack = w.stack[:len(w.stack)-1]
}

// visit writes what v states by itself and follows pointers and interfaces.
// A value with several children becomes a frame for step to drain.
func (w *walker) visit(v reflect.Value) {
	for w.err == nil {
		t := v.Type()
		if w.e.isID(t) {
			w.id(v)
			return
		}
		switch v.Kind() {
		case reflect.Bool:
			if v.Bool() {
				w.tag(1)
			} else {
				w.tag(0)
			}
		case reflect.Int, reflect.Int8, reflect.Int16, reflect.Int32, reflect.Int64:
			w.u64(uint64(v.Int()))
		case reflect.Uint, reflect.Uint8, reflect.Uint16, reflect.Uint32, reflect.Uint64, reflect.Uintptr:
			w.u64(v.Uint())
		case reflect.Float32, reflect.Float64:
			w.u64(math.Float64bits(v.Float()))
		case reflect.Complex64, reflect.Complex128:
			c := v.Complex()
			w.u64(math.Float64bits(real(c)))
			w.u64(math.Float64bits(imag(c)))
		case reflect.String:
			w.str(v.String())
		case reflect.Pointer:
			elem, ok := w.pointer(v)
			if !ok {
				return
			}
			v = elem
			continue
		case reflect.Interface:
			if v.IsNil() {
				w.tag('n')
				return
			}
			v = v.Elem()
			w.tag('i')
			w.str(typeName(v.Type()))
			continue
		case reflect.Struct:
			w.structure(v, t)
		case reflect.Slice:
			w.slice(v, t)
		case reflect.Array:
			if w.e.plainType(t) && v.CanAddr() {
				w.raw(v.Addr().UnsafePointer(), t.Size())
				return
			}
			w.stack = append(w.stack, frame{kind: indexFrame, v: v})
		case reflect.Map:
			if v.IsNil() {
				w.tag('n')
				return
			}
			w.mapping(v)
		case reflect.Func, reflect.Chan, reflect.UnsafePointer:
			if v.IsNil() {
				w.tag('n')
				return
			}
			w.failf("non-nil %s value", t)
		default:
			w.failf("kind %v", v.Kind())
		}
		return
	}
}

// pointer writes a nil, opaque or already met pointer whole. On a first visit
// it returns the pointee for the caller to encode, and leaves a frame that asks
// Extra once the pointee is done.
func (w *walker) pointer(v reflect.Value) (reflect.Value, bool) {
	if v.IsNil() {
		w.tag('n')
		return reflect.Value{}, false
	}
	if _, ok := w.e.opaque[v.Type()]; ok {
		w.tag('D')
		return reflect.Value{}, false
	}
	v = w.canon(v)
	if _, ok := w.e.opaque[v.Type()]; ok {
		w.tag('D')
		return reflect.Value{}, false
	}
	k := nodeKey{p: v.Pointer(), t: v.Type()}
	if i, ok := w.seen[k]; ok {
		w.tag('r')
		w.u64(uint64(i))
		return reflect.Value{}, false
	}
	w.seen[k] = len(w.seen)
	w.poll()
	if w.e.cfg.Prepare != nil && w.err == nil {
		w.e.cfg.Prepare(v)
	}
	w.tag('p')
	if w.e.cfg.Extra != nil {
		w.stack = append(w.stack, frame{kind: extraFrame, v: v})
	}
	return v.Elem(), true
}

func (w *walker) structure(v reflect.Value, t reflect.Type) {
	si := w.e.info(t)
	if si.sync {
		w.failf("unclassified synchronization value %s", t)
		return
	}
	if reason, ok := w.e.cfg.RefuseTypes[t]; ok {
		w.failf("%s: %s", t, reason)
		return
	}
	w.stack = append(w.stack, frame{kind: structFrame, v: v, si: si})
}

// field encodes the next field of the struct frame f.
func (w *walker) field(f *frame) {
	if f.pathed {
		w.path = w.path[:len(w.path)-1]
		f.pathed = false
	}
	t, si := f.v.Type(), f.si
	for f.i < len(si.skip) && (si.skip[f.i] || f.i == si.owner || si.omit[f.i] && f.v.Field(f.i).IsZero()) {
		f.i++
	}
	if f.i == len(si.skip) {
		w.pop()
		return
	}
	i := f.i
	f.i++
	f.pathed = true
	w.path = append(w.path, segment{t, i})
	v := f.v.Field(i)
	if si.refuse[i] != "" && !v.IsZero() {
		w.failf("%s", si.refuse[i])
		return
	}
	if si.idOf[i] != nil {
		w.idOf(si.idOf[i], v.Int())
		return
	}
	w.visit(v)
}

func (w *walker) slice(v reflect.Value, t reflect.Type) {
	if v.IsNil() {
		w.tag('n')
		return
	}
	n := v.Len()
	if n == 0 {
		w.tag('e')
		return
	}
	k := nodeKey{p: v.Pointer(), n: n, t: t}
	if i, ok := w.seen[k]; ok {
		w.tag('r')
		w.u64(uint64(i))
		return
	}
	w.seen[k] = len(w.seen)
	w.poll()
	w.tag('s')
	w.u64(uint64(n))
	if w.e.plainType(t.Elem()) {
		w.raw(v.UnsafePointer(), uintptr(n)*t.Elem().Size())
		return
	}
	w.stack = append(w.stack, frame{kind: indexFrame, v: v})
}

// mapping encodes a map as its length and entries in a canonical order. A key
// that is a pointer the walk already met sorts by its visit order. Any other
// key sorts by its isolated encoding, and two keys that encode alike are an
// error, because their order could then depend on map iteration.
func (w *walker) mapping(v reflect.Value) {
	type entry struct {
		key  string
		k, e reflect.Value
	}
	es := make([]entry, 0, v.Len())
	it := v.MapRange()
	for it.Next() {
		k := it.Key()
		if k.Kind() == reflect.Pointer && !k.IsNil() {
			if _, opaque := w.e.opaque[k.Type()]; !opaque {
				c := w.canon(k)
				if i, ok := w.seen[nodeKey{p: c.Pointer(), t: c.Type()}]; ok {
					es = append(es, entry{string(binary.BigEndian.AppendUint64([]byte{0}, uint64(i))), k, it.Value()})
					continue
				}
			}
		}
		if w.depth == maxKeyDepth {
			w.failf("map keys nest more than %d deep", maxKeyDepth)
			return
		}
		// sub appends to path beyond its length only, and w waits until it is done.
		sub := &walker{e: w.e, check: w.check, seen: map[nodeKey]int{}, ids: map[idKey]int{}, nextID: map[reflect.Type]int{},
			path: w.path, depth: w.depth + 1}
		sub.walk(k)
		if sub.err != nil {
			w.err = sub.err
			return
		}
		es = append(es, entry{string(append([]byte{1}, sub.buf...)), k, it.Value()})
	}
	slices.SortFunc(es, func(a, b entry) int { return strings.Compare(a.key, b.key) })
	for i := 1; i < len(es); i++ {
		if es[i].key == es[i-1].key {
			w.failf("two keys of %s encode alike", v.Type())
			return
		}
	}
	w.tag('m')
	w.u64(uint64(len(es)))
	list := make([]reflect.Value, 0, 2*len(es))
	for _, x := range es {
		list = append(list, x.k, x.e)
	}
	w.stack = append(w.stack, frame{kind: listFrame, list: list})
}
