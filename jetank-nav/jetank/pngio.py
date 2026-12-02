"""Minimal 8-bit PNG reader and writer, so maps need no third-party packages."""
import struct
import zlib

_SIGNATURE = b"\x89PNG\r\n\x1a\n"
_CHANNELS = {0: 1, 2: 3, 4: 2, 6: 4}


def _chunk(kind, data):
    crc = zlib.crc32(kind + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", crc)


def write_png(path, width, height, pixels, channels):
    """Write top-to-bottom interleaved pixels. channels is 1 (gray) or 3 (RGB)."""
    color_type = {1: 0, 3: 2}[channels]
    stride = width * channels
    raw = bytearray()
    for row in range(height):
        raw.append(0)
        raw.extend(pixels[row * stride:(row + 1) * stride])
    header = struct.pack(">IIBBBBB", width, height, 8, color_type, 0, 0, 0)
    with open(path, "wb") as handle:
        handle.write(_SIGNATURE)
        handle.write(_chunk(b"IHDR", header))
        handle.write(_chunk(b"IDAT", zlib.compress(bytes(raw))))
        handle.write(_chunk(b"IEND", b""))


def _paeth(a, b, c):
    p = a + b - c
    pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
    if pa <= pb and pa <= pc:
        return a
    return b if pb <= pc else c


def read_png_gray(path):
    """Return (width, height, top-to-bottom gray bytes). Alpha is ignored."""
    with open(path, "rb") as handle:
        blob = handle.read()
    if blob[:8] != _SIGNATURE:
        raise ValueError("{} is not a PNG file".format(path))
    offset, width, height, color_type, idat = 8, 0, 0, 0, bytearray()
    while offset < len(blob):
        length, kind = struct.unpack(">I4s", blob[offset:offset + 8])
        data = blob[offset + 8:offset + 8 + length]
        offset += 12 + length
        if kind == b"IHDR":
            width, height, depth, color_type, _, _, interlace = struct.unpack(
                ">IIBBBBB", data)
            if depth != 8 or interlace != 0 or color_type not in _CHANNELS:
                raise ValueError(
                    "{}: save the map as a non-interlaced 8-bit gray or RGB "
                    "PNG (no palette)".format(path))
        elif kind == b"IDAT":
            idat.extend(data)
    channels = _CHANNELS[color_type]
    stride = width * channels
    raw = zlib.decompress(bytes(idat))
    gray = bytearray(width * height)
    previous = bytearray(stride)
    for row in range(height):
        start = row * (stride + 1)
        kind = raw[start]
        line = bytearray(raw[start + 1:start + 1 + stride])
        for i in range(stride):
            left = line[i - channels] if i >= channels else 0
            up = previous[i]
            corner = previous[i - channels] if i >= channels else 0
            if kind == 1:
                line[i] = (line[i] + left) & 255
            elif kind == 2:
                line[i] = (line[i] + up) & 255
            elif kind == 3:
                line[i] = (line[i] + (left + up) // 2) & 255
            elif kind == 4:
                line[i] = (line[i] + _paeth(left, up, corner)) & 255
        for col in range(width):
            pixel = col * channels
            if channels >= 3:
                value = (line[pixel] + line[pixel + 1] + line[pixel + 2]) // 3
            else:
                value = line[pixel]
            gray[row * width + col] = value
        previous = line
    return width, height, bytes(gray)
