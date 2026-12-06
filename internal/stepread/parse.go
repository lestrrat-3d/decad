// Package stepread adapts the STEP library's Part 21 values to Decad's
// entity graph. Application protocol interpretation lives in the callers.
package stepread

import (
	"bytes"
	"errors"
	"fmt"
	"math"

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

// Parse reads the first DATA section with the caller's existing byte bound.
// Each entity and parameter takes at least one input byte.
func Parse(data []byte) (*Model, error) {
	entities, err := step.ReadDataWithLimits(bytes.NewReader(data), step.ReadLimits{
		MaxBytes: int64(len(data)), MaxEntities: len(data), MaxValues: len(data),
	})
	if err != nil {
		// The limits derived from input length cannot be exceeded. The
		// remaining read limit is the library's aggregate nesting limit.
		if errors.Is(err, step.ErrReadLimit) {
			return nil, fmt.Errorf("%w: aggregate nesting exceeds %d levels: %w", ErrMalformed, MaxDepth, err)
		}
		return nil, fmt.Errorf("%w: %w", ErrMalformed, err)
	}

	model := &Model{Entities: make(map[int]Entity, len(entities))}
	var slots, parts int
	for _, entity := range entities {
		slots += listSlots(entity.Parameters)
		parts += len(entity.Components)
		for _, component := range entity.Components {
			slots += listSlots(component.Parameters)
		}
	}
	storage := modelStorage{values: make(List, slots), parts: make([]Part, parts)}
	for _, src := range entities {
		entity, err := storage.entity(src)
		if err != nil {
			return nil, fmt.Errorf("%w: entity #%d: %w", ErrMalformed, src.ID, err)
		}
		model.Entities[entity.ID] = entity
	}
	return model, nil
}

// modelStorage gives each retained list and part group a disjoint slice.
type modelStorage struct {
	values List
	parts  []Part
}

func listSlots(values []step.Value) int {
	slots := len(values)
	for _, value := range values {
		slots += nestedSlots(value)
	}
	return slots
}

func nestedSlots(value step.Value) int {
	switch v := value.(type) {
	case step.List:
		return listSlots(v)
	case step.Typed:
		return 1 + nestedSlots(v.Value)
	default:
		return 0
	}
}

func (p *modelStorage) take(n int) List {
	out := p.values[:n:n]
	p.values = p.values[n:]
	return out
}

func (p *modelStorage) entity(src step.Entity) (Entity, error) {
	if src.ID > math.MaxInt {
		return Entity{}, errors.New("instance ID exceeds int range")
	}
	params, err := p.list(src.Parameters)
	if err != nil {
		return Entity{}, err
	}
	entity := Entity{ID: int(src.ID), Name: src.Name, Params: params}
	if n := len(src.Components); n > 0 {
		entity.Parts = p.parts[:n:n]
		p.parts = p.parts[n:]
	}
	for i, component := range src.Components {
		params, err := p.list(component.Parameters)
		if err != nil {
			return Entity{}, err
		}
		entity.Parts[i] = Part{Name: component.Name, Params: params}
	}
	return entity, nil
}

func (p *modelStorage) list(src []step.Value) (List, error) {
	if len(src) == 0 {
		return nil, nil
	}
	out := p.take(len(src))
	for i, value := range src {
		converted, err := p.value(value)
		if err != nil {
			return nil, err
		}
		out[i] = converted
	}
	return out, nil
}

func (p *modelStorage) value(value step.Value) (Value, error) {
	switch v := value.(type) {
	case step.Reference:
		if v > math.MaxInt {
			return nil, fmt.Errorf("reference #%d exceeds int range", v)
		}
		return Ref(v), nil
	case step.RawString:
		return String(v), nil
	case step.Integer:
		return Number(v), nil
	case step.Real:
		return Number(v), nil
	case step.Enumeration:
		return Enum(v), nil
	case step.List:
		return p.list(v)
	case step.Typed:
		param, err := p.value(v.Value)
		if err != nil {
			return nil, err
		}
		params := p.take(1)
		params[0] = param
		return Typed{Name: v.Type, Values: params}, nil
	case step.Null:
		return Null{}, nil
	case step.Omitted:
		return Omitted{}, nil
	default:
		return nil, fmt.Errorf("unsupported parameter type %T", value)
	}
}
