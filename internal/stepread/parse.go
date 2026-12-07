// Package stepread adapts Part 21 records to Decad's entity graph.
package stepread

import (
	"errors"
	"fmt"

	"github.com/lestrrat-3d/step"
)

// ErrMalformed marks input that is not a well-formed STEP file.
var ErrMalformed = errors.New("stepread: malformed STEP file")

// MaxDepth is the deepest aggregate nesting Parse reads. An entity's (or a
// complex part's) parameter list is level 0; each nested list, and each typed
// value's parameter list, adds one level. A deeper value is ErrMalformed, so
// crafted nesting cannot exhaust the stack.
const MaxDepth = 256

// Value is one parameter: a Ref, String, Number, Enum, List, Typed, Null or
// Omitted.
type Value interface{ value() }

// Ref is a reference to the entity #N.
type Ref int

// String is a quoted string with doubled quotes resolved and directives retained.
type String string

// Number is an integer or a real.
type Number float64

// Enum is an enumeration or logical value without its dots: .T. is Enum("T").
type Enum string

// List is a parenthesised list.
type List []Value

// Typed is a value wrapped in a type name, such as LENGTH_MEASURE(1.5).
type Typed struct {
	Name   string
	Values List
}

// Null is the undefined value $.
type Null struct{}

// Omitted is the derived value *.
type Omitted struct{}

func (Ref) value()     {}
func (String) value()  {}
func (Number) value()  {}
func (Enum) value()    {}
func (List) value()    {}
func (Typed) value()   {}
func (Null) value()    {}
func (Omitted) value() {}

// Entity is one #N = NAME(params) instance. A complex instance, written as a
// parenthesised run of several names, holds each in Parts and has no Name.
type Entity struct {
	ID     int
	Name   string
	Params List
	Parts  []Part
}

// Part is one named member of a complex entity instance.
type Part struct {
	Name   string
	Params List
}

// Model is the DATA section's instances by number.
type Model struct {
	Entities map[int]Entity
}

// Parse reads the first DATA section using the caller's already bounded input.
// Each DATA sentence and parameter occupies at least one input byte.
func Parse(data []byte) (*Model, error) {
	builder := &modelValues{model: &Model{Entities: make(map[int]Entity)}}
	err := step.BuildDataWithLimits[Value, Part](data, step.ReadLimits{
		MaxBytes: int64(len(data)), MaxEntities: len(data), MaxValues: len(data),
	}, builder, builder.insert)
	if err != nil {
		if errors.Is(err, step.ErrReadLimit) {
			return nil, fmt.Errorf("%w: aggregate nesting exceeds %d levels: %w", ErrMalformed, MaxDepth, err)
		}
		return nil, fmt.Errorf("%w: %w", ErrMalformed, err)
	}
	return builder.model, nil
}

type modelValues struct {
	model *Model
}

func (b *modelValues) insert(id uint64, name string, params []Value, parts []Part) (bool, error) {
	key := int(id)
	if _, duplicate := b.model.Entities[key]; duplicate {
		return true, nil
	}
	b.model.Entities[key] = Entity{ID: key, Name: name, Params: params, Parts: parts}
	return false, nil
}

func (*modelValues) Reference(id uint64) Value { return Ref(id) }
func (*modelValues) Binary(string) Value       { return nil }

func (*modelValues) String(s string, _ bool) Value { return String(s) }
func (*modelValues) Integer(n int64) Value         { return Number(n) }
func (*modelValues) Real(n float64) Value          { return Number(n) }
func (*modelValues) Enumeration(s string) Value    { return Enum(s) }
func (*modelValues) List(values []Value) Value     { return List(values) }

func (*modelValues) Typed(name string, value Value) Value {
	return Typed{Name: name, Values: List{value}}
}

func (*modelValues) TypedParameters(name string, values []Value) Value {
	return Typed{Name: name, Values: values}
}

func (*modelValues) Part(name string, params []Value) Part {
	return Part{Name: name, Params: params}
}

func (*modelValues) Missing(omitted bool) Value {
	if omitted {
		return Omitted{}
	}
	return Null{}
}
