// Package igesread parses the fixed-format records of an IGES file into entities
// (agent-docs/format-io-design.md). It reads the sections of IGES 5.3, the global
// parameters that fix the delimiters and the unit, the directory entries and the parameter
// data of each entity, and interprets none of the geometry.
package igesread

import (
	"context"
	"errors"
	"fmt"
	"strconv"
	"strings"

	"github.com/lestrrat-3d/decad/internal/ctxpoll"
)

// ErrMalformed marks a file that is not well-formed IGES.
var ErrMalformed = errors.New("igesread: malformed IGES")

// Entity is one directory entry with its parameter data.
type Entity struct {
	// Seq is the sequence number of the entity's first directory line, the number the other entities point
	// at it with.
	Seq int
	// Type and Form are the entity type and form numbers.
	Type, Form int
	// Transform is the directory pointer to a transformation matrix, zero for none.
	Transform int
	// Params are the entity's parameters after the entity type number, as text with Hollerith strings and
	// the delimiters removed.
	Params []string
}

// Model is a parsed file.
type Model struct {
	pdelim, rdelim byte
	// Scale is the length of the file's unit in millimetres.
	Scale float64
	// ModelScale is the ratio of model space to physical space the global section states.
	ModelScale float64
	// Entities maps a directory sequence number to its entity.
	Entities map[int]*Entity
}

// units are the lengths in millimetres of the global section's unit flags 1 to 11.
var units = map[int]float64{
	1: 25.4, 2: 1, 4: 304.8, 5: 1609344, 6: 1000, 7: 1e6, 8: 0.0254, 9: 0.001, 10: 10, 11: 0.0000254,
}

// MaxLines bounds the records Parse reads.
const MaxLines = 4_000_000

// Parse reads an IGES file. It looks at ctx as it goes and returns ctx's error,
// unwrapped, when ctx is done; every other error wraps ErrMalformed. ctx MUST
// NOT be nil.
func Parse(ctx context.Context, data []byte) (*Model, error) {
	return parse(ctx, data, ctxpoll.Stride)
}

// parse is Parse with the units of work between two looks at ctx. A unit is one
// byte: of the text a whole pass has read, of a record, of the joined parameter
// records of an entity, or of the parameters split. A look comes at the first
// batch that completes a stride: one pass of the strings package over the text,
// one record, the tally and joining of one entity's records, or one parameter.
// None of these is interrupted, nor is the count of the delimiters in one entity's
// text or in the global section, which comes before its first parameter.
//
//nolint:dupl // The test file keeps the former form beside it for comparison.
func parse(ctx context.Context, data []byte, every int) (*Model, error) {
	poll := ctxpoll.New(ctx, every)
	text := strings.ReplaceAll(string(data), "\r\n", "\n")
	if err := poll.Add(len(data)); err != nil {
		return nil, err
	}
	text = strings.ReplaceAll(text, "\r", "\n")
	if err := poll.Add(len(text)); err != nil {
		return nil, err
	}
	text = strings.TrimRight(text, "\n")
	// Counted before the split, which would first make a header for each line.
	if strings.Count(text, "\n") >= MaxLines {
		return nil, fmt.Errorf("%w: more than %d records", ErrMalformed, MaxLines)
	}
	if err := poll.Add(len(text)); err != nil {
		return nil, err
	}
	lines := strings.Split(text, "\n")
	if err := poll.Add(len(text)); err != nil {
		return nil, err
	}
	var global strings.Builder
	// dir takes the place of lines: a directory record is written at or before the line just read, so no line still to
	// be read is written over.
	dir := lines[:0]
	params := map[int][]string{}
	sawTerminate := false
	for n, line := range lines {
		if err := poll.Add(len(line) + 1); err != nil {
			return nil, err
		}
		if len(line) < 73 {
			line += strings.Repeat(" ", 80-len(line))
		}
		switch line[72] {
		case 'S':
		case 'G':
			global.WriteString(strings.TrimRight(line[:72], " "))
		case 'D':
			dir = append(dir, line)
		case 'P':
			de, err := strconv.Atoi(strings.TrimSpace(line[64:72]))
			if err != nil {
				return nil, fmt.Errorf("%w: record %d has no directory pointer", ErrMalformed, n+1)
			}
			params[de] = append(params[de], line[:64])
		case 'T':
			sawTerminate = true
		default:
			return nil, fmt.Errorf("%w: record %d has the section code %q", ErrMalformed, n+1, line[72])
		}
	}
	if !sawTerminate {
		return nil, fmt.Errorf("%w: the file has no terminate record", ErrMalformed)
	}
	m := &Model{}
	if err := m.global(global.String(), poll); err != nil {
		return nil, err
	}
	if len(dir)%2 != 0 {
		return nil, fmt.Errorf("%w: the directory holds an odd number of records", ErrMalformed)
	}
	// The model's entities share one slice; none is kept past the model. Each stored entity has parameter records
	// under its own key of params, and the loop below stops at the first pair without any, so i/2 stays inside.
	entities := make([]Entity, min(len(dir)/2, len(params)))
	m.Entities = make(map[int]*Entity, len(entities))
	pd, rd := m.pdelim, m.rdelim
	for i := 0; i < len(dir); i += 2 {
		a, b := dir[i], dir[i+1]
		field := func(s string, k int) string { return strings.TrimSpace(s[8*k : 8*k+8]) }
		num := func(s string, k int) (int, error) {
			f := field(s, k)
			if f == "" {
				return 0, nil
			}
			return strconv.Atoi(f)
		}
		typ, err := num(a, 0)
		if err != nil {
			return nil, fmt.Errorf("%w: directory entry %d has no entity type", ErrMalformed, i/2+1)
		}
		if _, err := num(a, 1); err != nil {
			return nil, fmt.Errorf("%w: directory entry %d has no parameter pointer", ErrMalformed, i/2+1)
		}
		xform, err := num(a, 6)
		if err != nil {
			return nil, fmt.Errorf("%w: directory entry %d has a bad transformation pointer", ErrMalformed, i/2+1)
		}
		form, err := num(b, 4)
		if err != nil {
			return nil, fmt.Errorf("%w: directory entry %d has a bad form number", ErrMalformed, i/2+1)
		}
		seq := i + 1
		// The parameter records name their entity by the sequence number of its first directory line.
		lines := params[seq]
		if lines == nil {
			return nil, fmt.Errorf("%w: entity at directory line %d has no parameter records", ErrMalformed, seq)
		}
		joined := 0
		for _, l := range lines {
			joined += len(l)
		}
		if err := poll.Add(joined); err != nil {
			return nil, err
		}
		fields, err := splitParams(strings.Join(lines, ""), pd, rd, poll)
		if err != nil {
			if stop := poll.Stopped(); stop != nil {
				return nil, stop
			}
			return nil, fmt.Errorf("%w: entity at directory line %d: %s", ErrMalformed, seq, err)
		}
		if len(fields) == 0 {
			return nil, fmt.Errorf("%w: entity at directory line %d has no parameters", ErrMalformed, seq)
		}
		if t, err := strconv.Atoi(fields[0]); err != nil || t != typ {
			return nil, fmt.Errorf("%w: entity at directory line %d names type %d in its parameters and %d in the directory",
				ErrMalformed, seq, t, typ)
		}
		e := &entities[i/2]
		*e = Entity{Seq: seq, Type: typ, Form: form, Transform: xform, Params: fields[1:]}
		m.Entities[seq] = e
	}
	return m, nil
}

// Reals reads parameters as numbers, accepting the Fortran D exponent.
func Reals(params []string) ([]float64, error) {
	out := make([]float64, len(params))
	for i, p := range params {
		v, err := Real(p)
		if err != nil {
			return nil, err
		}
		out[i] = v
	}
	return out, nil
}

// fortranExponent rewrites the Fortran D exponent. A text without D or d comes back as it is, without an allocation.
var fortranExponent = strings.NewReplacer("D", "E", "d", "e")

// Real reads one parameter as a number, accepting the D exponent and an empty text as zero.
func Real(p string) (float64, error) {
	p = strings.TrimSpace(p)
	if p == "" {
		return 0, nil
	}
	p = fortranExponent.Replace(p)
	v, err := strconv.ParseFloat(p, 64)
	if err != nil {
		return 0, fmt.Errorf("%w: %q is not a number", ErrMalformed, p)
	}
	return v, nil
}

// Int reads one parameter as an integer.
func Int(p string) (int, error) {
	n, err := strconv.Atoi(strings.TrimSpace(p))
	if err != nil {
		return 0, fmt.Errorf("%w: %q is not an integer", ErrMalformed, p)
	}
	return n, nil
}

// splitParams splits a record's text at the parameter delimiter up to the record delimiter, taking a Hollerith
// string (nHtext) whole and trimming spaces from every other parameter. A record delimiter ends the list. poll
// counts each parameter's bytes after it is read; its error is returned as it is. The list is reserved at its
// length where the delimiters give it, and otherwise grows as it is filled.
//
//nolint:dupl // The test file keeps the former form beside it for comparison.
func splitParams(s string, pd, rd byte, poll *ctxpoll.Counter) ([]string, error) {
	// Without an 'H' ahead of the first record delimiter no parameter there is a Hollerith string, so each parameter
	// delimiter ends one and the list is reserved at its length. With one, delimiters may be a string's text and are
	// not counted. Nor are spaces that delimit, since those ahead of a parameter are skipped.
	var out []string
	n, k := 1, 0
	for ; k < len(s) && s[k] != rd && s[k] != 'H'; k++ {
		if s[k] == pd {
			n++
		}
	}
	if pd != ' ' && (k == len(s) || s[k] == rd) {
		out = make([]string, 0, n)
	}
	i := 0
	for i <= len(s) {
		// One parameter starts at i.
		at := i
		start := i
		for start < len(s) && s[start] == ' ' {
			start++
		}
		j := start
		digits := 0
		for j < len(s) && s[j] >= '0' && s[j] <= '9' {
			j++
			digits++
		}
		if digits > 0 && j < len(s) && s[j] == 'H' {
			n, _ := strconv.Atoi(s[start:j])
			if n > len(s)-j-1 {
				return nil, fmt.Errorf("a Hollerith string runs past the record")
			}
			out = append(out, s[j+1:j+1+n])
			i = j + 1 + n
			for i < len(s) && s[i] == ' ' {
				i++
			}
		} else {
			end := start
			for end < len(s) && s[end] != pd && s[end] != rd {
				end++
			}
			out = append(out, strings.TrimSpace(s[start:end]))
			i = end
		}
		if err := poll.Add(i - at + 1); err != nil {
			return nil, err
		}
		if i >= len(s) {
			return out, fmt.Errorf("the record has no record delimiter")
		}
		switch s[i] {
		case rd:
			return out, nil
		case pd:
			i++
		default:
			return nil, fmt.Errorf("unexpected %q after a parameter", s[i])
		}
	}
	return nil, fmt.Errorf("the record has no record delimiter")
}

// global reads the global section: the delimiters, the scale and the unit.
//
//nolint:dupl // The test file keeps the former form beside it for comparison.
func (m *Model) global(s string, poll *ctxpoll.Counter) error {
	pd, rd := byte(','), byte(';')
	// The first two parameters are the delimiters: spelled out as Hollerith strings (1H,,1H;) or left empty for the
	// defaults (,,).
	if strings.HasPrefix(s, "1H") && len(s) >= 3 {
		pd = s[2]
		if len(s) >= 7 && (s[3] == pd || s[3] == ',') && s[4:6] == "1H" {
			rd = s[6]
		}
	}
	body := s
	m.pdelim, m.rdelim = pd, rd
	fields, err := globalFields(body, pd, rd, poll)
	if err != nil {
		if stop := poll.Stopped(); stop != nil {
			return stop
		}
		return fmt.Errorf("%w: global section: %s", ErrMalformed, err)
	}
	get := func(k int) string {
		if k-1 < len(fields) {
			return fields[k-1]
		}
		return ""
	}
	m.ModelScale = 1
	if v := get(13); v != "" {
		x, err := Real(v)
		if err != nil || !(x > 0) {
			return fmt.Errorf("%w: global section: the model space scale %q is not a positive number", ErrMalformed, v)
		}
		m.ModelScale = x
	}
	flag := 1
	if v := get(14); v != "" {
		f, err := Int(v)
		if err != nil {
			return fmt.Errorf("%w: global section: the unit flag %q is not an integer", ErrMalformed, v)
		}
		flag = f
	}
	scale, ok := units[flag]
	if !ok {
		return fmt.Errorf("%w: global section: the unit flag %d names no unit this reader knows", ErrMalformed, flag)
	}
	m.Scale = scale
	return nil
}

// globalFields splits the global section, whose first two parameters may be left out.
//
//nolint:dupl // The test file keeps the former form beside it for comparison.
func globalFields(s string, pd, rd byte, poll *ctxpoll.Counter) ([]string, error) {
	// The first two parameters are the delimiters themselves; a file that leaves a delimiter out starts that
	// parameter empty. Parse them by hand and give the rest to splitParams.
	var out []string
	rest := s
	for k := range 2 {
		switch {
		case strings.HasPrefix(rest, "1H") && len(rest) >= 3:
			out = append(out, rest[2:3])
			rest = rest[3:]
		case len(rest) > 0 && rest[0] == pd:
			out = append(out, "")
		default:
			return nil, fmt.Errorf("the delimiter parameters are malformed")
		}
		// The first two parameters are set off by the default delimiter or by the one just defined.
		if len(rest) == 0 || (rest[0] != pd && rest[0] != rd && rest[0] != ',') {
			return nil, fmt.Errorf("a delimiter parameter is not followed by a delimiter")
		}
		if rest[0] == rd && k == 1 {
			return out, nil
		}
		rest = rest[1:]
	}
	more, err := splitParams(rest, pd, rd, poll)
	if err != nil {
		return nil, err
	}
	return append(out, more...), nil
}
