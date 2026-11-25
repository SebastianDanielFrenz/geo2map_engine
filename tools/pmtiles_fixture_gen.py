#!/usr/bin/env python3
"""Deterministic PMTiles v3 fixture archives for the C++ reader's cross-check (acquisition increment 3).

Writes testdata/pmtiles/{small,deep}.pmtiles and testdata/pmtiles/expected.json. The archives are built here with
the standard library only; every expectation in expected.json is computed by the Python reference reader
tools/extract_mapterhorn_pmtiles.py (PMTilesArchive), never by this generator, so the C++ reader is compared with an
independent decoder. Run: python -I tools/pmtiles_fixture_gen.py   (rewrites the files; output is byte-identical).

small.pmtiles: root directory only, uncompressed internal/tile data, one run-length entry (a tile repeated).
deep.pmtiles:  root -> three leaf directories (gzip), gzip tiles, contiguous tile data, a sparse hole, a tile run.
Fake WebP payloads (RIFF....WEBP + a patterned body): the reader never decodes WebP.
"""
import gzip
import hashlib
import importlib.util
import json
import struct
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = ROOT / "testdata" / "pmtiles"

SPEC = importlib.util.spec_from_file_location("extract_mapterhorn_pmtiles", HERE / "extract_mapterhorn_pmtiles.py")
pm = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(pm)


def varint(value):
    out = bytearray()
    while value > 0x7F:
        out.append((value & 0x7F) | 0x80)
        value >>= 7
    out.append(value)
    return bytes(out)


def directory(entries):
    """entries: (tile_id, offset, length, run_length), ascending id. Offsets are written contiguously where possible."""
    out = bytearray(varint(len(entries)))
    previous = 0
    for tile_id, _, _, _ in entries:
        out += varint(tile_id - previous)
        previous = tile_id
    for _, _, _, run in entries:
        out += varint(run)
    for _, _, length, _ in entries:
        out += varint(length)
    for index, (_, offset, _, _) in enumerate(entries):
        if index and offset == entries[index - 1][1] + entries[index - 1][2]:
            out += varint(0)
        else:
            out += varint(offset + 1)
    return bytes(out)


def fake_webp(seed, size):
    body = bytes((seed * 31 + i * 7) & 0xFF for i in range(size))
    riff = b"WEBP" + body
    return b"RIFF" + struct.pack("<I", len(riff)) + riff


def header(root, metadata, leaf_len, tile_len, *, addressed, entries, contents, internal, tile_comp, min_z, max_z):
    root_off = 127
    meta_off = root_off + len(root)
    leaf_off = meta_off + len(metadata)
    tile_off = leaf_off + leaf_len
    h = bytearray(b"PMTiles") + bytes([3])
    for value in (root_off, len(root), meta_off, len(metadata), leaf_off, leaf_len, tile_off, tile_len,
                  addressed, entries, contents):
        h += struct.pack("<Q", value)
    h += bytes([1, internal, tile_comp, 4, min_z, max_z])
    for value in (-100000000, 400000000, 100000000, 600000000):   # lon/lat * 1e7
        h += struct.pack("<i", value)
    h += bytes([max_z]) + struct.pack("<ii", 0, 500000000)
    assert len(h) == 127, len(h)
    return bytes(h)


def build_small():
    ids = [pm.zxy_to_tileid(2, x, y) for x, y in ((0, 0), (1, 1), (2, 3), (3, 3))]
    tiles = [fake_webp(i + 1, 200 + 37 * i) for i in range(4)]
    data = b"".join(tiles)
    entries, offset = [], 0
    for index, tile_id in enumerate(ids):
        entries.append((tile_id, offset, len(tiles[index]), 1))
        offset += len(tiles[index])
    # A run: the last entry repeats its tile for three consecutive ids.
    entries[-1] = (entries[-1][0], entries[-1][1], entries[-1][2], 3)
    root = directory(entries)
    metadata = json.dumps({"name": "fixture-small", "attribution": "fixture"}, sort_keys=True).encode()
    h = header(root, metadata, 0, len(data), addressed=6, entries=4, contents=4, internal=1, tile_comp=1, min_z=2, max_z=2)
    return h + root + metadata + data


def build_deep():
    z = 6
    coords = [(x, y) for y in range(0, 12, 2) for x in range(0, 24, 3)]
    ids = sorted({pm.zxy_to_tileid(z, x, y) for x, y in coords})
    tiles = [fake_webp(i, 150 + (i * 53) % 400) for i in range(len(ids))]
    blobs = [gzip.compress(t, mtime=0) for t in tiles]
    tile_data = b"".join(blobs)
    offsets, offset = [], 0
    for blob in blobs:
        offsets.append(offset)
        offset += len(blob)
    # Three leaves of roughly equal size; entry n of leaf k is a tile entry (run_length 1).
    per_leaf = (len(ids) + 2) // 3
    leaves, root_entries = [], []
    leaf_offset = 0
    for k in range(3):
        lo, hi = k * per_leaf, min(len(ids), (k + 1) * per_leaf)
        chunk = [(ids[i], offsets[i], len(blobs[i]), 1) for i in range(lo, hi)]
        raw = gzip.compress(directory(chunk), mtime=0)
        root_entries.append((chunk[0][0], leaf_offset, len(raw), 0))
        leaves.append(raw)
        leaf_offset += len(raw)
    root = gzip.compress(directory(root_entries), mtime=0)
    assert len(root) <= 16257
    metadata = gzip.compress(json.dumps({"name": "fixture-deep", "attribution": "fixture"}, sort_keys=True).encode(), mtime=0)
    leaf_blob = b"".join(leaves)
    h = header(root, metadata, len(leaf_blob), len(tile_data), addressed=len(ids), entries=len(ids), contents=len(ids),
               internal=2, tile_comp=2, min_z=z, max_z=z)
    return h + root + metadata + leaf_blob + tile_data


def describe(path):
    """Everything the C++ tests compare, produced by the Python reference reader."""
    blob = path.read_bytes()
    archive = pm.PMTilesArchive(path)
    try:
        hdr = archive.header
        root_raw = blob[hdr["root_offset"]:hdr["root_offset"] + hdr["root_length"]]
        meta_raw = blob[hdr["metadata_offset"]:hdr["metadata_offset"] + hdr["metadata_length"]]
        identity = hashlib.sha256(blob[:127] + root_raw + meta_raw).hexdigest()
        tiles = []
        leaves = []
        for tile_id, offset, length, run in archive.root:
            if run == 0:
                entries = archive._leaf(offset, length, 1)
                leaves.append({"offset": offset, "length": length,
                               "entries": [list(e) for e in entries]})
        # Every id of the archive's z range that the reference can resolve, plus absent ids.
        probe = {}
        z0, z1 = hdr["min_zoom"], hdr["max_zoom"]
        for z in range(z0, z1 + 1):
            for x in range(1 << z):
                for y in range(1 << z):
                    if z > 6 and (x > 3 or y > 3):
                        continue
                    tile_id = pm.zxy_to_tileid(z, x, y)
                    entry = archive.tile_entry(tile_id)
                    if entry is not None:
                        data = archive.read_tile(entry)
                        probe[tile_id] = {"id": tile_id, "z": z, "x": x, "y": y, "offset": entry[1], "length": entry[2],
                                          "sha256": hashlib.sha256(data).hexdigest(), "size": len(data)}
        absent = []
        for tile_id in (0, 1, 2, 3, 5, 100, 4095, 20000, 99999):
            if archive.tile_entry(tile_id) is None:
                absent.append(tile_id)
        return {
            "file": path.name,
            "size": len(blob),
            "file_sha256": hashlib.sha256(blob).hexdigest(),
            "identity_sha256": identity,
            "header": {k: hdr[k] for k in ("root_offset", "root_length", "metadata_offset", "metadata_length",
                                           "leaf_offset", "leaf_length", "tile_offset", "tile_length",
                                           "addressed_tiles", "tile_entries", "tile_contents", "clustered",
                                           "internal_compression", "tile_compression", "tile_type",
                                           "min_zoom", "max_zoom")},
            "metadata": archive.metadata,
            "root_entries": [list(e) for e in archive.root],
            "leaves": leaves,
            "tiles": [probe[k] for k in sorted(probe)],
            "absent_ids": absent,
        }
    finally:
        archive.close()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "small.pmtiles").write_bytes(build_small())
    (OUT / "deep.pmtiles").write_bytes(build_deep())
    expected = {"format": "g2m.pmtiles_fixture_expected/1",
                "reference": "tools/extract_mapterhorn_pmtiles.py",
                "archives": [describe(OUT / "small.pmtiles"), describe(OUT / "deep.pmtiles")]}
    (OUT / "expected.json").write_text(json.dumps(expected, indent=1, sort_keys=True) + "\n", encoding="utf-8", newline="\n")
    for archive in expected["archives"]:
        print(archive["file"], archive["size"], "bytes", len(archive["tiles"]), "tiles", len(archive["leaves"]), "leaves")


if __name__ == "__main__":
    main()
