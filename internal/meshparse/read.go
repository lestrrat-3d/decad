package meshparse

// io.ReadAll reads into chunks and copies them into one slice at the end, so it
// allocates the file more than twice. Where the size is known, from a standard
// reader or a zip entry, one buffer of that size is enough. The size is only a
// hint: it changes how much is allocated, never what is read or returned. It
// decides only the first buffer, which is at most 64 MiB; everything after that
// is read as io.ReadAll reads it.

import (
	"archive/zip"
	"bytes"
	"io"
	"os"
	"strings"
)

// The first buffer of a sized read is at least minFirstBuffer bytes, the first
// read of io.ReadAll, and at most maxFirstBuffer.
const (
	minFirstBuffer = 512
	maxFirstBuffer = 64 << 20
)

// entryExpansion is how far a zip entry is believed to expand. Deflate can
// expand about 1032 times, so a truthful header may claim more; its claim is
// then not used past this.
const entryExpansion = 64

// ReadBounded reads what io.ReadAll(io.LimitReader(r, limit)) reads and returns
// its error. A *bytes.Reader, *bytes.Buffer, *strings.Reader or *os.File is
// asked for its size. Any other reader, also one that wraps one of these, is
// read by exactly that expression: its Read may depend on the buffer's length.
func ReadBounded(r io.Reader, limit int64) ([]byte, error) {
	return readSized(io.LimitReader(r, limit), min(statedSize(r), limit))
}

// statedSize is the number of bytes a known reader says it holds, or 0. A file
// read from its middle says more than is left.
func statedSize(r io.Reader) int64 {
	switch s := r.(type) {
	case *bytes.Reader:
		return int64(s.Len())
	case *bytes.Buffer:
		return int64(s.Len())
	case *strings.Reader:
		return int64(s.Len())
	case *os.File:
		info, err := s.Stat()
		if err != nil || !info.Mode().IsRegular() {
			return 0
		}
		return info.Size()
	}
	return 0
}

// entrySize is the size hint for a zip entry of a package of pkg bytes: what the
// entry declares, at most entryExpansion times its compressed bytes. The header
// fields are uint64 and compared as such before any conversion.
//
// Only Store and Deflate give a hint. A program may register any other method
// ([zip.RegisterDecompressor]), and its reader may depend on the buffer's
// length, so such an entry is read by io.ReadAll itself.
func entrySize(f *zip.File, pkg int) int64 {
	if f.Method != zip.Store && f.Method != zip.Deflate {
		return 0
	}
	compressed := min(f.CompressedSize64, uint64(max(pkg, 0)))
	n := f.UncompressedSize64
	if compressed <= maxFirstBuffer/entryExpansion {
		n = min(n, compressed*entryExpansion)
	}
	if n > maxFirstBuffer {
		return 0
	}
	return int64(n)
}

// readSized is io.ReadAll(r) with a first buffer for hint bytes and the end of
// the input. A hint of 0 or less is no hint, and so is one whose buffer would
// pass maxFirstBuffer. It never passes Read an empty buffer, and calls it no
// more after an error. The r it is given must not fail by the buffer's length.
func readSized(r io.Reader, hint int64) ([]byte, error) {
	if hint <= 0 || hint >= maxFirstBuffer {
		return io.ReadAll(r)
	}
	// One byte more than the hint, so a true hint leaves room to read the end.
	data := make([]byte, 0, max(hint+1, minFirstBuffer))
	for len(data) < cap(data) {
		n, err := r.Read(data[len(data):cap(data)])
		data = data[:len(data)+n]
		if err != nil {
			if err == io.EOF {
				err = nil
			}
			return data, err
		}
	}
	// The hint was too small: read it all as without one.
	return io.ReadAll(io.MultiReader(bytes.NewReader(data), r))
}
