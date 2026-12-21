"""Decode XWD (TrueColor) to PNG using numpy + PIL."""
import struct, sys
import numpy as np
from PIL import Image

def decode(path, out):
    raw = open(path, "rb").read()
    (hdr_size, ver, fmt, depth, width, height, xoff, byte_order, bitmap_unit, bitmap_bit_order, bitmap_pad,
     bpp, bytes_per_line, visual_class, rmask, gmask, bmask, bits_rgb, cmap_entries, ncolors,
     win_w, win_h, win_x, win_y, bdr) = struct.unpack(">25I", raw[:100])
    print("xwd: %dx%d depth=%d bpp=%d byte_order=%d visual=%d hdr=%d bpl=%d ncolors=%d" % (width, height, depth, bpp, byte_order, visual_class, hdr_size, bytes_per_line, ncolors), flush=True)
    pos = hdr_size + ncolors * 12
    data = raw[pos:pos + bytes_per_line * height]
    arr = np.frombuffer(data, dtype=np.uint8).reshape(height, bytes_per_line)
    if bpp == 32:
        px = arr[:, :width * 4].reshape(height, width, 4)
        # XWD byte_order 0=LSBFirst => B,G,R,X in memory for masks 0xff0000/0xff00/0xff
        if byte_order == 0:
            rgb = px[:, :, [2, 1, 0]]
        else:
            rgb = px[:, :, [1, 2, 3]]
    elif bpp == 24:
        px = arr[:, :width * 3].reshape(height, width, 3)
        rgb = px[:, :, [2, 1, 0]] if byte_order == 0 else px
    else:
        raise RuntimeError("unsupported bpp %d" % bpp)
    # apply masks generically when standard 0xff0000 etc.
    Image.fromarray(np.ascontiguousarray(rgb)).save(out)
    print("saved", out, rgb.shape, flush=True)

if __name__ == "__main__":
    decode(sys.argv[1], sys.argv[2])
