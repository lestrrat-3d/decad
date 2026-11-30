package stepread

import (
	"fmt"
	"strings"
	"unicode/utf8"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// DecodeString resolves the Part 21 control directives of a parsed string:
// `\\` is a backslash, `\X\HH` the code point U+00HH, and `\X2\` and `\X4\`
// open a run of 4- or 8-digit upper-case hexadecimal code points that `\X0\`
// closes. The page and alphabet directives `\S\` and `\P?\` wrap
// decaderr.ErrUnsupported. Any other backslash sequence, a lower-case or
// missing hexadecimal digit, an empty run, a surrogate or out-of-range code
// point, a truncated directive and a result that is not valid UTF-8 are
// ErrMalformed. Bytes outside directives pass through.
func DecodeString(s String) (string, error) {
	src := string(s)
	var sb strings.Builder
	sb.Grow(len(src))
	for i := 0; i < len(src); {
		if src[i] != '\\' {
			sb.WriteByte(src[i])
			i++
			continue
		}
		n, err := decodeDirective(&sb, src, i)
		if err != nil {
			return "", err
		}
		i += n
	}
	out := sb.String()
	if !utf8.ValidString(out) {
		return "", fmt.Errorf("%w: a string is not valid UTF-8", ErrMalformed)
	}
	return out, nil
}

// decodeDirective resolves the directive that starts at src[i], a
// backslash, writes its runes and returns how many bytes it spans.
func decodeDirective(sb *strings.Builder, src string, i int) (int, error) {
	rest := src[i:]
	switch {
	case strings.HasPrefix(rest, `\\`):
		sb.WriteByte('\\')
		return 2, nil
	case strings.HasPrefix(rest, `\X\`):
		if len(rest) < 5 {
			return 0, malformedDirective(i)
		}
		v, ok := upperHex(rest[3:5])
		if !ok {
			return 0, malformedDirective(i)
		}
		sb.WriteRune(rune(v))
		return 5, nil
	case strings.HasPrefix(rest, `\X2\`):
		return decodeRun(sb, src, i, 4)
	case strings.HasPrefix(rest, `\X4\`):
		return decodeRun(sb, src, i, 8)
	case strings.HasPrefix(rest, `\S\`) && len(rest) >= 4:
		return 0, fmt.Errorf("%w: a string uses the \\S\\ alphabet directive at byte %d", decaderr.ErrUnsupported, i)
	case strings.HasPrefix(rest, `\P`) && len(rest) >= 4 && rest[3] == '\\':
		return 0, fmt.Errorf("%w: a string uses the \\P\\ code page directive at byte %d", decaderr.ErrUnsupported, i)
	default:
		return 0, malformedDirective(i)
	}
}

// decodeRun resolves a `\X2\` or `\X4\` run at src[i] of width-digit groups
// closed by `\X0\`.
func decodeRun(sb *strings.Builder, src string, i, width int) (int, error) {
	pos := i + 4
	groups := 0
	for {
		if strings.HasPrefix(src[pos:], `\X0\`) {
			if groups == 0 {
				return 0, malformedDirective(i)
			}
			return pos + 4 - i, nil
		}
		if len(src)-pos < width {
			return 0, malformedDirective(i)
		}
		v, ok := upperHex(src[pos : pos+width])
		if !ok || v > utf8.MaxRune || v >= 0xD800 && v <= 0xDFFF {
			return 0, malformedDirective(i)
		}
		sb.WriteRune(rune(v))
		groups++
		pos += width
	}
}

// upperHex reads digits as an upper-case hexadecimal number.
func upperHex(digits string) (uint64, bool) {
	var v uint64
	for i := range len(digits) {
		c := digits[i]
		switch {
		case c >= '0' && c <= '9':
			v = v<<4 | uint64(c-'0')
		case c >= 'A' && c <= 'F':
			v = v<<4 | uint64(c-'A'+10)
		default:
			return 0, false
		}
	}
	return v, true
}

func malformedDirective(i int) error {
	return fmt.Errorf("%w: a string has a malformed control directive at byte %d", ErrMalformed, i)
}
