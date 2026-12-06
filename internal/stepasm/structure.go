// Package stepasm reads the single-level AP214 product structure of a parsed
// STEP model into plain data: the assembly's name, its distinct products with
// their solid and surface-model entity numbers and colours, and one placed
// occurrence per geometry-bearing NEXT_ASSEMBLY_USAGE_OCCURRENCE
// (agent-docs/format-io-design.md, STEP assembly import §2). It reads no B-rep:
// internal/stepbrep.ReadItems reads each product's items. Every rule refuses;
// none picks a default, swaps an order or chooses among candidates.
package stepasm

import (
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// ErrMalformed marks a product structure whose entities do not form what they
// claim.
var ErrMalformed = errors.New("stepasm: malformed product structure")

// Structure is a file's single-level product structure.
type Structure struct {
	Name        string
	Products    []Product    // in order of first occurrence
	Occurrences []Occurrence // in ascending NAUO entity number
}

// Product is one distinct part.
type Product struct {
	Name        string
	Description string
	Items       []int     // solid and surface-model entity numbers, ascending
	Color       *[3]uint8 // nil unless the file states one colour this reader reads (SA13)
}

// Occurrence is one placed use of a product.
type Occurrence struct {
	Name      string
	Product   int // index into Structure.Products
	Placement r3.Transform
}

const (
	nauoName      = "NEXT_ASSEMBLY_USAGE_OCCURRENCE"
	axisPlacement = "AXIS2_PLACEMENT_3D"
	shapeRep      = "SHAPE_REPRESENTATION"
	brepRep       = "ADVANCED_BREP_SHAPE_REPRESENTATION"
	surfaceRep    = "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
	shapeRelation = "SHAPE_REPRESENTATION_RELATIONSHIP"
	repRelation   = "REPRESENTATION_RELATIONSHIP"
)

// refusedNames are the product-structure and mapping entities SA1 refuses.
var refusedNames = map[string]struct{}{
	"PRODUCT_DEFINITION_USAGE":            {},
	"ASSEMBLY_COMPONENT_USAGE":            {},
	"QUANTIFIED_ASSEMBLY_COMPONENT_USAGE": {},
	"PROMISSORY_USAGE_OCCURRENCE":         {},
	"SPECIFIED_HIGHER_USAGE_OCCURRENCE":   {},
	"MAKE_FROM_USAGE_OPTION":              {},
	"MAPPED_ITEM":                         {},
	"REPRESENTATION_MAP":                  {},
}

// geometryNames are the solid and surface items SA7 accounts for.
var geometryNames = map[string]struct{}{
	"FACETED_BREP":              {},
	"MANIFOLD_SOLID_BREP":       {},
	"BREP_WITH_VOIDS":           {},
	"SHELL_BASED_SURFACE_MODEL": {},
}

// index holds the reverse indexes Read builds in one pass over the entities.
type index struct {
	m        *stepread.Model
	nauos    []int
	pds      map[int][]int // PRODUCT_DEFINITION_SHAPE by definition
	sdr      map[int][]int // SHAPE_DEFINITION_REPRESENTATION by definition
	cdsr     map[int][]int // CONTEXT_DEPENDENT_SHAPE_REPRESENTATION by represented_product_relation
	styled   map[int][]int // STYLED_ITEM by item
	links    map[int][]int // representation relationships by endpoint
	geometry []int         // every solid and surface model
	items    map[int]repItems
}

// repItems is a representation's items as a set.
type repItems map[int]struct{}

// Read walks the product structure of a model that holds at least one
// NEXT_ASSEMBLY_USAGE_OCCURRENCE. Refusals of constructs it does not read wrap
// decaderr.ErrUnsupported; a structure that is not what it claims is
// ErrMalformed; string and unit errors keep their own class.
func Read(m *stepread.Model) (Structure, error) {
	x, err := buildIndex(m)
	if err != nil {
		return Structure{}, err
	}
	if len(x.nauos) == 0 {
		return Structure{}, fmt.Errorf("%w: the model has no %s", ErrMalformed, nauoName)
	}
	usages := make([]usage, len(x.nauos))
	relating := map[int]struct{}{}
	for i, id := range x.nauos {
		if usages[i], err = x.usage(id); err != nil {
			return Structure{}, err
		}
		relating[usages[i].relating] = struct{}{}
	}
	// SA3: one root, and no definition both relating and related.
	if len(relating) != 1 {
		return Structure{}, fmt.Errorf("%w: the model has nested or several top-level assemblies (%d assembling definitions)",
			decaderr.ErrUnsupported, len(relating))
	}
	root := usages[0].relating
	for _, u := range usages {
		if _, ok := relating[u.related]; ok {
			return Structure{}, fmt.Errorf("%w: definition #%d is both a part and an assembly: nested or several top-level assemblies are not read",
				decaderr.ErrUnsupported, u.related)
		}
	}
	scale, err := lengthScale(m)
	if err != nil {
		return Structure{}, err
	}
	var s Structure
	if s.Name, err = x.productName(root); err != nil {
		return Structure{}, err
	}
	rootRep, err := x.shapeRepresentation(root, true)
	if err != nil {
		return Structure{}, err
	}
	if _, err := x.representationItems(rootRep, true); err != nil {
		return Structure{}, err
	}
	// SA8–SA10 validate these relationships as occurrence placements. Any
	// other relationship touching a plain leaf is a candidate geometry link.
	placementLinks := map[int]struct{}{}
	for i := range usages {
		id, err := x.occurrenceRelationship(usages[i].id)
		if err != nil {
			return Structure{}, err
		}
		usages[i].relation = id
		placementLinks[id] = struct{}{}
	}
	for rep, links := range x.links {
		x.links[rep] = slices.DeleteFunc(links, func(id int) bool {
			_, placement := placementLinks[id]
			return placement
		})
	}
	products := map[int]int{} // product index by related definition, or -1 for a placement-only leaf
	leafReps := map[int]int{} // representation by related definition
	covered := map[int]struct{}{}
	for _, u := range usages {
		k, seen := products[u.related]
		if !seen {
			p, rep, err := x.product(u.related)
			if err != nil {
				return Structure{}, err
			}
			for _, id := range p.Items {
				covered[id] = struct{}{}
			}
			k = -1
			if len(p.Items) != 0 {
				k = len(s.Products)
				s.Products = append(s.Products, p)
			}
			products[u.related] = k
			leafReps[u.related] = rep
		}
		placement, err := x.placement(u, leafReps[u.related], rootRep, scale)
		if err != nil {
			return Structure{}, err
		}
		if k < 0 {
			continue
		}
		s.Occurrences = append(s.Occurrences, Occurrence{Name: u.name, Product: k, Placement: placement})
	}
	// SA7: reading only the products' items would drop any other solid.
	for _, id := range x.geometry {
		if _, ok := covered[id]; !ok {
			return Structure{}, fmt.Errorf("%w: #%d is in no part; reading would drop it", decaderr.ErrUnsupported, id)
		}
	}
	if len(s.Products) == 0 {
		return Structure{}, fmt.Errorf("%w: assembly has no geometry-bearing products", decaderr.ErrUnsupported)
	}
	for i := range s.Products {
		rgb, ok, err := x.colour(s.Products[i].Items)
		if err != nil {
			return Structure{}, err
		}
		if ok {
			s.Products[i].Color = &rgb
		}
	}
	return s, nil
}

// buildIndex makes every reverse index in one pass over the entities, and
// refuses the constructs SA0 and SA1 name.
func buildIndex(m *stepread.Model) (*index, error) {
	x := &index{
		m:      m,
		pds:    map[int][]int{},
		sdr:    map[int][]int{},
		cdsr:   map[int][]int{},
		styled: map[int][]int{},
		links:  map[int][]int{},
		items:  map[int]repItems{},
	}
	ids := make([]int, 0, len(m.Entities))
	for id := range m.Entities {
		ids = append(ids, id)
	}
	slices.Sort(ids)
	for _, id := range ids {
		e := m.Entities[id]
		if _, ok := refusedNames[e.Name]; ok {
			return nil, fmt.Errorf("%w: #%d is a %s, which is not read", decaderr.ErrUnsupported, id, e.Name)
		}
		for _, p := range e.Parts {
			if _, ok := refusedNames[p.Name]; ok {
				return nil, fmt.Errorf("%w: #%d has a %s part, which is not read", decaderr.ErrUnsupported, id, p.Name)
			}
			if p.Name == nauoName {
				return nil, fmt.Errorf("%w: #%d is a %s inside a complex instance, which is not read", decaderr.ErrUnsupported, id, nauoName)
			}
			if p.Name == repRelation || p.Name == shapeRelation {
				addRef(x.links, id, p.Params, 2)
				addRef(x.links, id, p.Params, 3)
			}
		}
		if _, ok := geometryNames[e.Name]; ok {
			x.geometry = append(x.geometry, id)
		}
		switch e.Name {
		case nauoName:
			x.nauos = append(x.nauos, id)
		case "PRODUCT_DEFINITION_SHAPE":
			addRef(x.pds, id, e.Params, 2)
		case "SHAPE_DEFINITION_REPRESENTATION":
			addRef(x.sdr, id, e.Params, 0)
		case "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION":
			addRef(x.cdsr, id, e.Params, 1)
		case "STYLED_ITEM":
			addRef(x.styled, id, e.Params, 2)
		case shapeRelation, repRelation:
			addRef(x.links, id, e.Params, 2)
			addRef(x.links, id, e.Params, 3)
		}
	}
	return x, nil
}

// addRef indexes an entity ID under the reference its param k holds.
func addRef(by map[int][]int, id int, params stepread.List, k int) {
	if len(params) <= k {
		return
	}
	if ref, ok := params[k].(stepread.Ref); ok {
		by[int(ref)] = append(by[int(ref)], id)
	}
}

// entity resolves a reference to a defined entity, else ErrMalformed.
func (x *index) entity(v stepread.Value, what string) (stepread.Entity, error) {
	ref, ok := v.(stepread.Ref)
	if !ok {
		return stepread.Entity{}, fmt.Errorf("%w: a %s is not a reference", ErrMalformed, what)
	}
	e, ok := x.m.Entities[int(ref)]
	if !ok {
		return stepread.Entity{}, fmt.Errorf("%w: %s #%d is not defined", ErrMalformed, what, ref)
	}
	return e, nil
}

// nameOf is an entity's name, or "complex entity" for a complex instance.
func nameOf(e stepread.Entity) string {
	if e.Name != "" {
		return e.Name
	}
	return "complex entity"
}

// usage records a NAUO and its occurrence relationship.
type usage struct {
	id                int
	name              string
	relating, related int
	relation          int
}

// usage reads a NAUO (SA2, SA12).
func (x *index) usage(id int) (usage, error) {
	e := x.m.Entities[id]
	if len(e.Params) < 5 {
		return usage{}, fmt.Errorf("%w: #%d is not a %s", ErrMalformed, id, nauoName)
	}
	raw, ok := e.Params[1].(stepread.String)
	if !ok {
		return usage{}, fmt.Errorf("%w: %s #%d has no name", ErrMalformed, nauoName, id)
	}
	name, err := stepread.DecodeString(raw)
	if err != nil {
		return usage{}, fmt.Errorf("%s #%d: %w", nauoName, id, err)
	}
	u := usage{id: id, name: name}
	for i, at := range []*int{&u.relating, &u.related} {
		def, err := x.entity(e.Params[3+i], "product definition")
		if err != nil {
			return usage{}, err
		}
		if err := checkDefinition(def); err != nil {
			return usage{}, err
		}
		*at = def.ID
	}
	if u.relating == u.related {
		return usage{}, fmt.Errorf("%w: %s #%d relates definition #%d to itself", ErrMalformed, nauoName, id, u.relating)
	}
	return u, nil
}

// checkDefinition accepts a simple PRODUCT_DEFINITION only (SA2).
func checkDefinition(def stepread.Entity) error {
	switch {
	case def.Name == "PRODUCT_DEFINITION":
		return nil
	case def.Name == "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS":
		return fmt.Errorf("%w: #%d is a %s, which is not read", decaderr.ErrUnsupported, def.ID, def.Name)
	case slices.ContainsFunc(def.Parts, func(p stepread.Part) bool { return p.Name == "PRODUCT_DEFINITION" }):
		return fmt.Errorf("%w: product definition #%d is a complex instance, which is not read", decaderr.ErrUnsupported, def.ID)
	}
	return fmt.Errorf("%w: #%d is a %s, not a PRODUCT_DEFINITION", ErrMalformed, def.ID, nameOf(def))
}

// productName follows a definition's formation to its PRODUCT and decodes
// the product's name (SA4).
func (x *index) productName(def int) (string, error) {
	product, err := x.productEntity(def)
	if err != nil {
		return "", err
	}
	raw, ok := product.Params[1].(stepread.String)
	if !ok {
		return "", fmt.Errorf("%w: product #%d has no name", ErrMalformed, product.ID)
	}
	name, err := stepread.DecodeString(raw)
	if err != nil {
		return "", fmt.Errorf("product #%d: %w", product.ID, err)
	}
	return name, nil
}

func (x *index) productEntity(def int) (stepread.Entity, error) {
	d := x.m.Entities[def]
	if len(d.Params) < 3 {
		return stepread.Entity{}, fmt.Errorf("%w: product definition #%d has no formation", ErrMalformed, def)
	}
	formation, err := x.entity(d.Params[2], "product definition formation")
	if err != nil {
		return stepread.Entity{}, err
	}
	if (formation.Name != "PRODUCT_DEFINITION_FORMATION" && formation.Name != "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE") ||
		len(formation.Params) < 3 {
		return stepread.Entity{}, fmt.Errorf("%w: #%d is a %s, not a product definition formation", ErrMalformed, formation.ID, nameOf(formation))
	}
	product, err := x.entity(formation.Params[2], "product")
	if err != nil {
		return stepread.Entity{}, err
	}
	if product.Name != "PRODUCT" || len(product.Params) < 2 {
		return stepread.Entity{}, fmt.Errorf("%w: #%d is a %s, not a PRODUCT", ErrMalformed, product.ID, nameOf(product))
	}
	return product, nil
}

// shapeRepresentation is the one representation a definition's shapes name
// (SA5): a SHAPE_REPRESENTATION for the root or a plain, advanced B-rep
// or manifold surface shape representation for a part.
func (x *index) shapeRepresentation(def int, root bool) (int, error) {
	var sdrs []int
	for _, pds := range x.pds[def] {
		sdrs = append(sdrs, x.sdr[pds]...)
	}
	if len(sdrs) != 1 {
		return 0, fmt.Errorf("%w: product definition #%d has %d shape representations, and only one is read",
			decaderr.ErrUnsupported, def, len(sdrs))
	}
	sdr := x.m.Entities[sdrs[0]]
	if len(sdr.Params) < 2 {
		return 0, fmt.Errorf("%w: #%d names no representation", ErrMalformed, sdr.ID)
	}
	rep, err := x.entity(sdr.Params[1], "representation")
	if err != nil {
		return 0, err
	}
	if rep.Name == shapeRep || !root && (rep.Name == brepRep || rep.Name == surfaceRep) {
		return rep.ID, nil
	}
	return 0, fmt.Errorf("%w: product definition #%d is represented by a %s, which is not read", decaderr.ErrUnsupported, def, nameOf(rep))
}

// representationItems checks a representation's items (SA6), records them as
// a set and returns its solids and surface models in ascending order.
func (x *index) representationItems(rep int, root bool) ([]int, error) {
	e := x.m.Entities[rep]
	if len(e.Params) < 2 {
		return nil, fmt.Errorf("%w: representation #%d has no items", ErrMalformed, rep)
	}
	list, ok := e.Params[1].(stepread.List)
	if !ok {
		return nil, fmt.Errorf("%w: representation #%d has no item list", ErrMalformed, rep)
	}
	allowed := map[string]struct{}{axisPlacement: {}}
	switch {
	case e.Name == brepRep || e.Name == shapeRep && !root:
		allowed["MANIFOLD_SOLID_BREP"], allowed["BREP_WITH_VOIDS"] = struct{}{}, struct{}{}
	case e.Name == surfaceRep:
		allowed["SHELL_BASED_SURFACE_MODEL"] = struct{}{}
	}
	if e.Name == shapeRep && !root {
		allowed["FACETED_BREP"] = struct{}{}
	}
	set := make(repItems, len(list))
	var geometry []int
	for _, v := range list {
		item, err := x.entity(v, "representation item")
		if err != nil {
			return nil, err
		}
		if _, dup := set[item.ID]; dup {
			return nil, fmt.Errorf("%w: representation #%d lists #%d twice", ErrMalformed, rep, item.ID)
		}
		set[item.ID] = struct{}{}
		if _, ok := allowed[item.Name]; !ok {
			return nil, fmt.Errorf("%w: representation #%d holds a %s, which is not read", decaderr.ErrUnsupported, rep, nameOf(item))
		}
		if _, ok := geometryNames[item.Name]; ok {
			geometry = append(geometry, item.ID)
		}
	}
	if !root && len(geometry) == 0 && (e.Name != shapeRep || len(set) == 0) {
		return nil, fmt.Errorf("%w: representation #%d: product has no geometry", decaderr.ErrUnsupported, rep)
	}
	slices.Sort(geometry)
	x.items[rep] = set
	return geometry, nil
}

// productItems reads a leaf's geometry while keeping its placement axes on
// the representation used by the occurrence relationship.
func (x *index) productItems(rep int) ([]int, error) {
	geometry, err := x.representationItems(rep, false)
	if err != nil || x.m.Entities[rep].Name != shapeRep || len(x.links[rep]) == 0 {
		return geometry, err
	}
	links := x.links[rep]
	if len(links) != 1 || len(geometry) != 0 {
		return nil, fmt.Errorf("%w: representation #%d has ambiguous direct or linked geometry", decaderr.ErrUnsupported, rep)
	}
	link := x.m.Entities[links[0]]
	if len(link.Parts) != 0 {
		return nil, fmt.Errorf("%w: representation #%d has a complex geometry relationship #%d", decaderr.ErrUnsupported, rep, link.ID)
	}
	if len(link.Params) < 4 {
		return nil, fmt.Errorf("%w: representation relationship #%d has no geometry target", ErrMalformed, link.ID)
	}
	if link.Name != shapeRelation || link.Params[2] != stepread.Ref(rep) {
		return nil, fmt.Errorf("%w: representation #%d has an unread geometry relationship #%d", decaderr.ErrUnsupported, rep, link.ID)
	}
	target, err := x.entity(link.Params[3], "linked geometry representation")
	if err != nil {
		return nil, err
	}
	if target.Name != brepRep {
		return nil, fmt.Errorf("%w: geometry relationship #%d names a %s, which is not read", decaderr.ErrUnsupported, link.ID, nameOf(target))
	}
	return x.representationItems(target.ID, false)
}

// product reads a part's definition: its name, its representation and items.
func (x *index) product(def int) (Product, int, error) {
	name, err := x.productName(def)
	if err != nil {
		return Product{}, 0, err
	}
	rep, err := x.shapeRepresentation(def, false)
	if err != nil {
		return Product{}, 0, err
	}
	geometry, err := x.productItems(rep)
	if err != nil {
		return Product{}, 0, err
	}
	entity, err := x.productEntity(def)
	if err != nil {
		return Product{}, 0, err
	}
	var description string
	if len(entity.Params) >= 3 {
		if raw, ok := entity.Params[2].(stepread.String); ok {
			description = string(raw)
		}
	}
	return Product{Name: name, Description: description, Items: geometry}, rep, nil
}

// occurrenceRelationship resolves the relationship named by a NAUO's CDSR.
func (x *index) occurrenceRelationship(usageID int) (int, error) {
	shapes := x.pds[usageID]
	if len(shapes) != 1 {
		return 0, fmt.Errorf("%w: %s #%d has %d shapes, and only one is read", decaderr.ErrUnsupported, nauoName, usageID, len(shapes))
	}
	placements := x.cdsr[shapes[0]]
	if len(placements) != 1 {
		return 0, fmt.Errorf("%w: %s #%d has %d placements, and only one is read", decaderr.ErrUnsupported, nauoName, usageID, len(placements))
	}
	cdsr := x.m.Entities[placements[0]]
	if len(cdsr.Params) < 2 {
		return 0, fmt.Errorf("%w: #%d names no relationship", ErrMalformed, cdsr.ID)
	}
	rel, err := x.entity(cdsr.Params[0], "representation relationship")
	return rel.ID, err
}

// relationship validates the relationship that places a NAUO (SA8 and SA9)
// and returns its transformation's item_1 and item_2.
func (x *index) relationship(u usage, leafRep, rootRep int) ([2]stepread.Entity, error) {
	var none, items [2]stepread.Entity
	rel := x.m.Entities[u.relation]
	parts := map[string]stepread.Part{}
	for _, p := range rel.Parts {
		parts[p.Name] = p
	}
	rr, okRR := parts[repRelation]
	rrwt, okRRWT := parts["REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"]
	_, okSRR := parts[shapeRelation]
	if len(rel.Parts) != 3 || len(parts) != 3 || !okRR || !okRRWT || !okSRR {
		return none, fmt.Errorf("%w: #%d is not the complex shape representation relationship with a transformation that is read",
			decaderr.ErrUnsupported, rel.ID)
	}
	if len(rr.Params) < 4 {
		return none, fmt.Errorf("%w: relationship #%d names no representations", ErrMalformed, rel.ID)
	}
	rep1, ok1 := rr.Params[2].(stepread.Ref)
	rep2, ok2 := rr.Params[3].(stepread.Ref)
	switch {
	case ok1 && ok2 && int(rep1) == leafRep && int(rep2) == rootRep:
	case ok1 && ok2 && int(rep1) == rootRep && int(rep2) == leafRep:
		return none, fmt.Errorf("%w: relationship #%d is a reversed relationship: rep_1 is the assembly", decaderr.ErrUnsupported, rel.ID)
	default:
		return none, fmt.Errorf("%w: relationship #%d does not relate #%d to #%d", ErrMalformed, rel.ID, leafRep, rootRep)
	}
	if len(rrwt.Params) < 1 {
		return none, fmt.Errorf("%w: relationship #%d has no transformation", ErrMalformed, rel.ID)
	}
	transform, err := x.entity(rrwt.Params[0], "transformation")
	if err != nil {
		return none, err
	}
	if transform.Name != "ITEM_DEFINED_TRANSFORMATION" {
		return none, fmt.Errorf("%w: relationship #%d is transformed by a %s, which is not read", decaderr.ErrUnsupported, rel.ID, nameOf(transform))
	}
	if len(transform.Params) < 4 {
		return none, fmt.Errorf("%w: #%d does not name two items", ErrMalformed, transform.ID)
	}
	for i, rep := range []int{leafRep, rootRep} {
		item, err := x.entity(transform.Params[2+i], "transformation item")
		if err != nil {
			return none, err
		}
		if _, ok := x.items[rep][item.ID]; !ok {
			return none, fmt.Errorf("%w: item_%d #%d of #%d is not an item of representation #%d", ErrMalformed, i+1, item.ID, transform.ID, rep)
		}
		if item.Name != axisPlacement {
			return none, fmt.Errorf("%w: item_%d of #%d is a %s, and only an %s places a part", decaderr.ErrUnsupported, i+1, transform.ID, nameOf(item), axisPlacement)
		}
		items[i] = item
	}
	return items, nil
}
