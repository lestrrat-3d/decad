package export

import (
	"bufio"
	"io"
)

// blockSize is the size of the blocks in which the STL, OBJ and glTF writers send their file.
const blockSize = 32 << 10

// blockWriter gathers a file into blocks of blockSize for the caller's writer. It keeps the writer's first error and
// calls the writer no more after it. A writer that takes fewer bytes than it is given without an error gives
// io.ErrShortWrite.
type blockWriter struct{ bw *bufio.Writer }

// newBlockWriter returns a blockWriter for w. w is wrapped so that a bufio.Writer of the caller's own is never taken
// for the block buffer, which Flush would then flush.
func newBlockWriter(w io.Writer) blockWriter {
	return blockWriter{bw: bufio.NewWriterSize(struct{ io.Writer }{w}, blockSize)}
}

// Write adds p to the file. It hands the buffer no slice longer than a block: bufio passes a longer one straight to
// the writer and repeats a write that takes nothing and reports no error.
func (b blockWriter) Write(p []byte) (int, error) {
	total := 0
	for {
		n, err := b.bw.Write(p[:min(len(p), blockSize)])
		total += n
		p = p[n:]
		if err != nil || len(p) == 0 {
			return total, err
		}
	}
}

// Flush sends what is still held, and returns the writer's first error.
func (b blockWriter) Flush() error { return b.bw.Flush() }
