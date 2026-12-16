package meshparse

// A mesh of a model part is mostly <vertex/> and <triangle/> elements, and the
// XML decoder allocates several objects for each. readPlainRun takes runs of
// the plain ones from the bytes, between two tokens of that decoder. It never
// reports an error: at the first thing it does not take it stops, and the
// decoder reads on from there, so every error is the decoder's.

import (
	"bytes"
	"io"
	"math"
	"strconv"

	"github.com/lestrrat-3d/r3"
)

// pollEvery is the number of tokens between two polls of the context.
const pollEvery = 4096

// maxPlainValue bounds a value readPlainRun takes. A longer one is left to the
// decoder.
const maxPlainValue = 32

// maxRefused is how many tries of readPlainRun may fail, with no element taken
// between them, before it is no longer called for their object. A writer that
// spells one element so spells them all, and each try reads an element the
// decoder then reads again.
const maxRefused = 4

// plainReader serves a model part to the decoder one byte at a time, so the
// decoder buffers nothing of its own and pos is where it stands.
type plainReader struct {
	data []byte
	pos  int
	// newlines counts the line breaks among the bytes readPlainRun took, still
	// to be served: the decoder's error texts name lines it counts itself.
	newlines int
	// served counts the bytes handed to the decoder. It equals the decoder's
	// InputOffset exactly when the decoder holds no byte it has yet to use.
	served int64
}

func (r *plainReader) ReadByte() (byte, error) {
	if r.newlines > 0 {
		r.newlines--
		r.served++
		return '\n', nil
	}
	if r.pos >= len(r.data) {
		return 0, io.EOF
	}
	b := r.data[r.pos]
	r.pos++
	r.served++
	return b, nil
}

// Read is there for xml.NewDecoder's parameter type; the decoder reads by
// ReadByte.
func (r *plainReader) Read(p []byte) (int, error) {
	if len(p) == 0 {
		return 0, nil
	}
	b, err := r.ReadByte()
	if err != nil {
		return 0, err
	}
	p[0] = b
	return 1, nil
}

// readPlainRun appends to obj the plain elements that follow the reader's
// position. The reader is left at the '<' of the first element it does not
// take, or at white space that no '<' follows. White space before a '<' is one
// token to the decoder, and it is counted and consumed here, whether or not the
// element after it is taken; an element is two tokens.
//
// step is the number of the next token. The run never polls, because a poll
// must come before the token is scanned or its element appended: it stops before
// white space whose token a poll precedes, and before an element when a poll
// precedes its start or its end, and the decoder's loop polls and reads those.
func readPlainRun(r *plainReader, obj *threeMFObject, triangles *int, l Limits, step *int) {
	for {
		if *step%pollEvery == 0 {
			return
		}
		at, newlines := r.pos, 0
		for at < len(r.data) && isXMLSpace(r.data[at]) {
			if r.data[at] == '\n' {
				newlines++
			}
			at++
		}
		if at >= len(r.data) || r.data[at] != '<' {
			return
		}
		if at > r.pos {
			*step++
			r.pos, r.newlines = at, r.newlines+newlines
		}
		if *step%pollEvery == 0 {
			return
		}
		if (*step+1)%pollEvery == 0 {
			return
		}
		end, refused := takePlain(r.data, at, obj, triangles, l)
		if refused {
			obj.refused++
		}
		if end == 0 {
			return
		}
		obj.refused = 0
		*step += 2
		r.pos, r.newlines = end, r.newlines+bytes.Count(r.data[at:end], []byte{'\n'})
	}
}

// takePlain appends the element at data[at:] to obj and returns where it ends,
// or 0 where it takes nothing. refused reports a vertex or triangle element that
// is not a plain one. It takes nothing the decoder's path would refuse.
func takePlain(data []byte, at int, obj *threeMFObject, triangles *int, l Limits) (end int, refused bool) {
	switch {
	case bytes.HasPrefix(data[at:], []byte("<vertex")):
		var v [3][]byte
		after, ok := matchPlain(data, at+len("<vertex"), vertexAttribute, &v)
		if !ok {
			return 0, true
		}
		var c [3]float64
		for k := range c {
			f, err := strconv.ParseFloat(string(v[k]), 64)
			if err != nil || math.IsNaN(f) || math.IsInf(f, 0) {
				return 0, true
			}
			c[k] = f
		}
		obj.vertices = append(obj.vertices, r3.Vec{X: c[0], Y: c[1], Z: c[2]})
		return after, false
	case bytes.HasPrefix(data[at:], []byte("<triangle")):
		var v [3][]byte
		after, ok := matchPlain(data, at+len("<triangle"), triangleAttribute, &v)
		if !ok {
			return 0, true
		}
		if *triangles >= l.Triangles {
			return 0, false
		}
		var tri [3]int
		for k := range tri {
			i, err := strconv.Atoi(string(v[k]))
			if err != nil || i < 0 || i >= len(obj.vertices) {
				return 0, true
			}
			tri[k] = i
		}
		*triangles++
		obj.triangles = append(obj.triangles, tri)
		return after, false
	}
	return 0, false
}

// vertexAttribute numbers the attributes a plain vertex may hold: x, y and z.
func vertexAttribute(name []byte) int {
	switch string(name) {
	case "x":
		return 0
	case "y":
		return 1
	case "z":
		return 2
	}
	return -1
}

// triangleAttribute numbers the attributes a plain triangle may hold: the three
// corners, then the property references, which the reader ignores.
func triangleAttribute(name []byte) int {
	switch string(name) {
	case "v1":
		return 0
	case "v2":
		return 1
	case "v3":
		return 2
	case "pid":
		return 3
	case "p1":
		return 4
	case "p2":
		return 5
	case "p3":
		return 6
	}
	return -1
}

// matchPlain reads the attributes of an element whose name ends at data[i:],
// through its "/>". Each attribute follows white space, is one number names,
// occurs once and holds only the bytes of a decimal number, so the decoder
// would hand out the same value unchanged. The first three must all occur;
// their values go to values.
func matchPlain(data []byte, i int, number func([]byte) int, values *[3][]byte) (int, bool) {
	seen := 0
	for {
		start := i
		for i < len(data) && isXMLSpace(data[i]) {
			i++
		}
		if i+1 < len(data) && data[i] == '/' {
			return i + 2, data[i+1] == '>' && seen&7 == 7
		}
		if i == start {
			return 0, false
		}
		name := i
		for i < len(data) && (data[i] >= 'a' && data[i] <= 'z' || data[i] >= '0' && data[i] <= '9') {
			i++
		}
		k := number(data[name:i])
		if k < 0 || seen&(1<<k) != 0 || i+1 >= len(data) || data[i] != '=' || data[i+1] != '"' && data[i+1] != '\'' {
			return 0, false
		}
		seen |= 1 << k
		quote := data[i+1]
		i += 2
		value := i
		for i < len(data) && i-value <= maxPlainValue && isPlainValueByte(data[i]) {
			i++
		}
		if i >= len(data) || data[i] != quote || i-value > maxPlainValue {
			return 0, false
		}
		if k < len(values) {
			values[k] = data[value:i]
		}
		i++
	}
}

func isXMLSpace(c byte) bool {
	return c == ' ' || c == '\t' || c == '\r' || c == '\n'
}

func isPlainValueByte(c byte) bool {
	return c >= '0' && c <= '9' || c == '+' || c == '-' || c == '.' || c == 'e' || c == 'E'
}
