package meshparse

// io.ReadAll reads into chunks and copies them into one slice at the end, so it
// allocates the file more than twice. Where the size is stated, by the reader or
// by a zip entry, one buffer of that size is enough. A stated size is only a
// hint: it changes how much is allocated, never what is read or returned.

import (
	"archive/zip"
	"io"
	"io/fs"
)

// maxSizeHint is the largest stated size a buffer is made for at once. A larger
// claim is read as io.ReadAll reads it, so a false one allocates at most this
// much above the bytes really read.
const maxSizeHint = 64 << 20

// entryExpansion is how far a zip entry is believed to expand. Deflate can
// expand about 1032 times, so a truthful header may claim more; its claim is
// then not used past this.
const entryExpansion = 64

// ReadBounded reads what io.ReadAll(io.LimitReader(r, limit)) reads and returns
// its error. A reader with Len() int, or Stat() (fs.FileInfo, error) for a
// regular file, is asked once for its size before the first Read, and only for a
// size: a wrong answer changes nothing it returns.
func ReadBounded(r io.Reader, limit int64) ([]byte, error) {
	return readSized(io.LimitReader(r, limit), min(statedSize(r), limit))
}

// statedSize is the number of bytes r says it holds, or 0.
func statedSize(r io.Reader) int64 {
	switch s := r.(type) {
	case interface{ Len() int }:
		return int64(s.Len())
	case interface{ Stat() (fs.FileInfo, error) }:
		info, err := s.Stat()
		if err != nil || info == nil || !info.Mode().IsRegular() {
			return 0
		}
		return info.Size()
	}
	return 0
}

// entrySize is the size hint for a zip entry of a package of pkg bytes: what the
// entry declares, at most entryExpansion times its compressed bytes. The header
// fields are uint64 and compared as such before any conversion.
func entrySize(f *zip.File, pkg int) int64 {
	compressed := min(f.CompressedSize64, uint64(max(pkg, 0)))
	n := f.UncompressedSize64
	if compressed <= maxSizeHint/entryExpansion {
		n = min(n, compressed*entryExpansion)
	}
	if n > maxSizeHint {
		return 0
	}
	return int64(n)
}

// readSized is io.ReadAll(r) with one buffer of hint bytes to read into first.
// A hint of 0 or less, or past maxSizeHint, is no hint. It never passes Read an
// empty buffer, and calls it no more after an error.
func readSized(r io.Reader, hint int64) ([]byte, error) {
	if hint <= 0 || hint > maxSizeHint {
		return io.ReadAll(r)
	}
	// One byte more than the hint, so a true hint leaves room to read the end.
	data := make([]byte, 0, hint+1)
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
	// The hint was too small: the rest is read as without one.
	rest, err := io.ReadAll(r)
	if len(rest) > 0 {
		data = append(data, rest...)
	}
	return data, err
}
