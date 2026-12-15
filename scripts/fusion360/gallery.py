"""Fetch pinned Fusion 360 Gallery samples for non-commercial research.

License: https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md
"""

import argparse
import hashlib
import json
import lzma
import time
import urllib.request
from pathlib import Path


SAMPLES = {"53060_44095911": "door.index.json", "54660_4b18a395": "gears.index.json"}
GALLERY = Path(__file__).resolve().parents[2] / "local-data/fusion360/gallery"
EXTRACTED = GALLERY / "extracted"
ARCHIVE = "a1.0.0_04.7z"
URL = "https://fusion-360-gallery-dataset.s3.us-west-2.amazonaws.com/assembly/a1.0.0/" + ARCHIVE


def _read_range(start, end):
    size = end - start + 1
    local = GALLERY / ARCHIVE
    if local.is_file():
        with local.open("rb") as stream:
            stream.seek(start)
            return stream.read(size)

    request = urllib.request.Request(URL, headers={"Range": f"bytes={start}-{end}"})
    for attempt in range(3):
        try:
            with urllib.request.urlopen(request, timeout=45) as response:
                if response.status != 206:
                    raise ValueError("Expected a partial response for the Fusion archive")
                data = response.read(size + 1)
                if len(data) != size:
                    raise OSError("Incomplete Fusion archive range")
                return data
        except OSError:
            if attempt == 2:
                raise
            time.sleep(2 ** attempt)


def fetch(sample_id: str) -> Path:
    """Verify local files and fill any gaps from the archive or a small HTTP range."""
    if sample_id not in SAMPLES:
        raise ValueError(f"Unknown Fusion sample: {sample_id}")
    folder = EXTRACTED / sample_id
    index = json.loads(Path(__file__).with_name(SAMPLES[sample_id]).read_bytes())
    missing = {}
    for name, (offset, size, expected) in index["files"].items():
        if name != Path(name).name:
            raise ValueError(f"Invalid gallery filename: {name}")
        path = folder / name
        if not path.exists():
            missing[path] = (offset, size, expected)
        elif path.stat().st_size != size or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f"Modified Fusion file: {path}. Move it aside before fetching again.")
    if not missing:
        return folder

    # The pinned range begins at an LZMA2 dictionary reset in this solid 7z
    # archive. The index stores [uncompressed offset, length, SHA-256] per file.
    chunk = _read_range(index["start"], index["end"])
    if hashlib.sha256(chunk).hexdigest() != index["sha256"]:
        raise ValueError("Unexpected Fusion archive range hash")
    decoder = lzma.LZMADecompressor(
        format=lzma.FORMAT_RAW, filters=[{"id": lzma.FILTER_LZMA2, "dict_size": 1 << 26}]
    )
    data = decoder.decompress(chunk, max_length=max(i + n for i, n, _ in missing.values()))
    folder.mkdir(parents=True, exist_ok=True)
    for path, (offset, size, expected) in missing.items():
        content = data[offset:offset + size]
        if len(content) != size or hashlib.sha256(content).hexdigest() != expected:
            raise ValueError(f"Fusion extraction failed for {path.name}")
        with path.open("xb") as stream:
            stream.write(content)
    return folder


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample", nargs="*", help="Gallery assembly IDs, defaults to both")
    for sample_id in parser.parse_args().sample or SAMPLES:
        print(fetch(sample_id))
