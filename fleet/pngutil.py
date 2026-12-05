"""Kleine PNG-Hilfe fuer Engines (nur numpy + zlib, kein PIL)."""
import struct
import zlib

import numpy as np


def png_palette(img, palette):
    """uint8-Bild (H, W) mit Palettenindizes -> PNG-Bytes (Farbtyp 3 mit Transparenz).
    palette: Liste (r, g, b, a) je Index."""
    img = np.asarray(img, np.uint8)
    if img.size == 0:
        img = np.zeros((1, 1), np.uint8)
    h, w = img.shape
    raw = np.hstack([np.zeros((h, 1), np.uint8), np.ascontiguousarray(img, np.uint8)]).tobytes()

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    plte = b"".join(bytes(c[:3]) for c in palette)
    trns = bytes(c[3] for c in palette)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 3, 0, 0, 0))
            + chunk(b"PLTE", plte) + chunk(b"tRNS", trns) + chunk(b"IDAT", zlib.compress(raw, 6))
            + chunk(b"IEND", b""))
