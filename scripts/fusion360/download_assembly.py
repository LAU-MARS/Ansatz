"""Resume and verify Fusion 360 Gallery Assembly a1.0.0 for non-commercial research.

Source: https://github.com/AutodeskAILab/Fusion360GalleryDataset/tree/master/tools/assembly_download
License: https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md
"""

import argparse
from collections import Counter
import concurrent.futures as cf
import hashlib
from http.client import HTTPException
import json
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time
import urllib.request
import zlib

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "local-data/fusion360"
BASE = "https://fusion-360-gallery-dataset.s3.us-west-2.amazonaws.com/assembly/a1.0.0/"
# Official S3 lengths and multipart ETags. This release used 8 MiB parts.
PART = 8 * 1024 * 1024
VOLUMES = [
    (2514242842, "f2e6f2c6abf61541f4ff21eb2880597e-300"),
    (2211529612, "82a22711c684ea564e2c7ad9c0ee76b5-264"),
    (2108715291, "3151d1c7f4bfe5082232536de8817243-252"),
    (1975524796, "77f2a87c82b5ffb3166a726c0bea7365-236"),
    (1202111575, "760ff8d4f96523658d195a37a9743593-144"),
    (2091036039, "510e10a2d1f5e0488fa694ab4e4c3b8a-250"),
    (1650695992, "743c87d6c03b3ae14206562a4c7915da-197"),
    (2093110875, "2c5e944bb126841a7d4fb3cbf196f908-250"),
    (1555441511, "189e7a2024670de797e1a4ff3427f9b8-186"),
    (1315661285, "9fa419453a4d04e58ce3fbfb38c063b2-157"),
    (1508431532, "4ac041e36b9d07f24aef31ffa6f0a813-180"),
]


LOG_LOCK = threading.Lock()


class DownloadInterrupted(OSError):
    """An unavailable range can be retried after the other volumes finish."""


def log(*args):
    with LOG_LOCK:
        print(time.strftime("%Y-%m-%d %H:%M:%S"), *args, flush=True)


def fetch(name, size, etag, chunk):
    start = chunk * PART
    end = min(start + PART, size) - 1
    headers = {"Range": f"bytes={start}-{end}", "If-Match": f'"{etag}"'}
    for attempt in range(8):
        try:
            with urllib.request.urlopen(urllib.request.Request(BASE + name, headers=headers),
                                        timeout=75) as response:
                if (response.status != 206
                        or response.headers.get("Content-Range") != f"bytes {start}-{end}/{size}"):
                    raise OSError("unexpected HTTP range")
                if response.headers.get("ETag") != f'"{etag}"':
                    raise ValueError("unexpected archive ETag")
                data = response.read(end - start + 2)
                if len(data) != end - start + 1:
                    raise OSError("incomplete range")
            return data
        except (OSError, HTTPException) as error:
            log(name, chunk, error)
            if attempt == 7:
                raise DownloadInterrupted(f"{name} part {chunk}: {error}") from error
            time.sleep(min(30, 2**attempt))


def verify(path, size, etag):
    if path.stat().st_size != size:
        raise ValueError(f"Wrong size for {path}")
    sha = hashlib.sha256()
    checksum = hashlib.md5(usedforsecurity=False)
    count = 0
    with path.open("rb") as stream:
        while part := stream.read(PART):
            count += 1
            sha.update(part)
            checksum.update(hashlib.md5(part, usedforsecurity=False).digest())
    if f"{checksum.hexdigest()}-{count}" != etag:
        raise ValueError(f"Multipart ETag mismatch for {path}")
    log(path.name, "size and ETag verified", size, sha.hexdigest())
    return sha.hexdigest()


def download(gallery, number, workers):
    size, etag = VOLUMES[number]
    name = f"a1.0.0_{number:02}.7z"
    archive = gallery / name
    if archive.is_file():
        return verify(archive, size, etag)
    partial = gallery / (name + ".partial")
    journal = gallery / (name + ".parts")
    count = (size + PART - 1) // PART
    done = set()
    if partial.is_file() and journal.is_file():
        with partial.open("rb") as stream:
            for line in journal.read_text(encoding="ascii").splitlines():
                fields = line.split()
                if len(fields) != 2 or not fields[0].isdecimal():
                    continue
                index = int(fields[0])
                if 0 <= index < count:
                    stream.seek(index * PART)
                    block = stream.read(PART)
                    if (len(block) == min(PART, size - index * PART)
                            and hashlib.sha256(block).hexdigest() == fields[1]):
                        done.add(index)
    log(name, "resuming", len(done), "/", count)
    lock = threading.Lock()
    partial.touch(exist_ok=True)
    with partial.open("r+b") as stream, journal.open("a", encoding="ascii") as progress:
        def work(index):
            block = fetch(name, size, etag, index)
            digest = hashlib.sha256(block).hexdigest()
            with lock:
                stream.seek(index * PART)
                stream.write(block)
                stream.flush()
                progress.write(f"\n{index} {digest}")
                progress.flush()
                done.add(index)
                if len(done) % 10 == 0 or len(done) == count:
                    log(name, len(done), "/", count)
        with cf.ThreadPoolExecutor(workers) as pool:
            missing = sorted(set(range(count)) - done)
            list(pool.map(work, missing))
    sha = verify(partial, size, etag)
    if archive.exists():
        raise FileExistsError(archive)
    partial.rename(archive)
    journal.unlink()
    return sha


def download_volumes(gallery, numbers, archives, workers, retries):
    # Give the other archives a turn after one range exhausts its retries.
    # A new pass checks the journal and keeps every successfully written part.
    # Local file and verification errors cannot be fixed by a network retry.
    pending = list(numbers)
    results = {}
    with cf.ThreadPoolExecutor(archives) as pool:
        for attempt in range(retries + 1):
            if not pending:
                break
            if attempt:
                delay = 30 * 2 ** min(attempt - 1, 2)
                log("Retrying volumes", pending, "after", delay, "seconds")
                time.sleep(delay)
            jobs = {pool.submit(download, gallery, n, workers): n for n in pending}
            pending = []
            for job in cf.as_completed(jobs):
                n = jobs[job]
                try:
                    results[n] = job.result()
                except DownloadInterrupted as error:
                    log("INTERRUPTED", n, error)
                    pending.append(n)
                except Exception as error:
                    log("FAILED", n, error)
    if pending:
        log("Retry limit reached for volumes", sorted(pending))
    return results


def status(gallery, numbers):
    total = received = 0
    for number in numbers:
        size = VOLUMES[number][0]
        archive = gallery / f"a1.0.0_{number:02}.7z"
        journal = gallery / (archive.name + ".parts")
        if archive.is_file():
            n = archive.stat().st_size
            state = "present" if n == size else "wrong size"
        elif journal.is_file():
            lines = journal.read_text(encoding="ascii").splitlines()
            parts = {int(x.split()[0]) for x in lines if re.fullmatch(r"\d+ [0-9a-f]{64}", x)}
            n = sum(min(PART, size - i * PART) for i in parts if i * PART < size)
            state = "partial"
        else:
            n, state = 0, "pending"
        print(archive.name, state, n, "/", size)
        total += size
        received += n
    print("Total", received, "/", total, f"({received / total:.2%})")


def extract(archive, output, sevenzip):
    """Only write assembly.json under its volume. Preserve the source archive."""
    def command(*args, capture=False):
        return subprocess.run([sevenzip, *args], check=True,
                              stdout=subprocess.PIPE if capture else subprocess.DEVNULL).stdout

    listing = command("l", "-slt", "-ba", str(archive), "-r", "assembly.json", capture=True)
    expected = {}
    for group in listing.decode("ascii").replace("\r", "").strip().split("\n\n"):
        fields = dict(line.split(" = ", 1) for line in group.splitlines() if " = " in line)
        path = fields["Path"].replace("\\", "/")
        if not re.fullmatch(r"\d+_[a-fA-F0-9]+/assembly\.json", path) or path in expected:
            raise ValueError(f"Unexpected assembly entry {path}")
        expected[path] = (int(fields["Size"]), int(fields["CRC"], 16))
    if not expected:
        raise ValueError(f"Missing assembly metadata in {archive}")
    log(archive.name, "testing entire 7z archive")
    command("t", str(archive), "-bd")
    log(archive.name, "7z test passed", len(expected), "assembly records")
    output.mkdir(parents=True, exist_ok=True)
    command("x", str(archive), "-o" + str(output), "-aos", "-bd", "-r", "assembly.json")
    samples = {}
    for name, (size, crc) in expected.items():
        data = (output / name).read_bytes()
        if len(data) != size or zlib.crc32(data) != crc:
            raise ValueError(f"Bad or modified metadata: {output / name}")
        source = json.loads(data)
        kinds = Counter(j["joint_motion"]["joint_type"].removesuffix("JointType")
                        for k in ("joints", "as_built_joints") for j in (source.get(k) or {}).values())
        samples[name.split("/")[0]] = dict(types=dict(kinds), sha256=hashlib.sha256(data).hexdigest())
    return samples


def summarize(volumes):
    ids = {}
    totals = Counter()
    duplicates = []
    for number, volume in sorted(volumes.items()):
        for sample, info in volume["samples"].items():
            if sample in ids:
                duplicates.append(dict(sample=sample, volume=number,
                                       sameContent=ids[sample]["sha256"] == info["sha256"]))
            else:
                ids[sample] = info
                totals.update(info["types"])
    empty = sum(not info["types"] for info in ids.values())
    rigid = sum(set(info["types"]) == {"Rigid"} for info in ids.values())
    return dict(volumes=len(volumes), unique=len(ids), duplicates=duplicates,
                noJoints=empty, rigidOnly=rigid, active=len(ids)-empty-rigid, types=dict(totals))


def extract_completed(gallery, numbers, output, sevenzip, wait):
    """Watch for final, verified archives in a directory populated by the downloader."""
    local = ROOT / "target/fusion360/deps/node_modules/7zip-bin/win/x64/7za.exe"
    tool = sevenzip or shutil.which("7z") or shutil.which("7zz") or shutil.which(str(local))
    if not tool:
        raise ValueError("Missing 7-Zip. Specify --sevenzip PATH.")
    output.mkdir(parents=True, exist_ok=True)
    complete = {}
    failures = []
    pending = set(numbers)
    until = time.monotonic() + wait
    while pending:
        available = False
        for number in sorted(pending):
            name = f"a1.0.0_{number:02}.7z"
            archive = gallery / name
            if not archive.is_file():
                continue
            available = True
            pending.remove(number)
            key = f"{number:02}"
            try:
                size, etag = VOLUMES[number]
                sha = verify(archive, size, etag)
                samples = extract(archive, output / key, tool)
                complete[key] = dict(archive=name, bytes=size, etag=etag, sha256=sha,
                                     samples=samples)
            except Exception as error:
                log("FAILED", name, error)
                failures.append(number)
            totals = summarize(complete)
            report = dict(summary=totals, verified=complete, failed=failures, pending=sorted(pending))
            tmp = output / "inventory.json.tmp"
            tmp.write_text(json.dumps(report, sort_keys=True, indent=2) + "\n", encoding="utf-8")
            tmp.replace(output / "inventory.json")
            log("inventory", json.dumps(totals))
        if not available:
            if time.monotonic() >= until:
                break
            time.sleep(min(15., max(0., until - time.monotonic())))
    if pending or failures:
        raise SystemExit(f"Missing {sorted(pending)}, failed {failures}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DATA / "gallery")
    parser.add_argument("--archives", type=int, default=4)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--volume-retries", type=int, default=3,
                        help="extra passes to resume interrupted downloads (default 3)")
    parser.add_argument("--status", action="store_true", help="read progress without starting any downloads")
    parser.add_argument("--extract-to", type=Path, help="7z-test volumes and extract assembly JSON here")
    parser.add_argument("--sevenzip", help="7-Zip executable for --extract-to")
    parser.add_argument("--extract-only", action="store_true", help="never download")
    parser.add_argument("--wait", type=int, default=0, help="seconds to wait for missing archives when extracting")
    parser.add_argument("volumes", type=int, nargs="*")
    args = parser.parse_args()
    numbers = args.volumes or sorted(range(len(VOLUMES)), key=lambda i: VOLUMES[i][0])
    if len(set(numbers)) != len(numbers) or any(n not in range(len(VOLUMES)) for n in numbers):
        parser.error("Use distinct volume numbers from 0 to 10")
    if args.volume_retries < 0 or args.archives < 1 or args.workers < 1:
        parser.error("Expected positive concurrency and nonnegative retry count")
    if args.status:
        status(args.output, numbers)
        return
    if args.extract_only and not args.extract_to:
        parser.error("--extract-only requires --extract-to")
    if args.extract_only:
        extract_completed(args.output, numbers, args.extract_to, args.sevenzip, args.wait)
        return
    args.output.mkdir(exist_ok=True, parents=True)
    results = download_volumes(args.output, numbers, args.archives, args.workers, args.volume_retries)
    log(json.dumps(results, sort_keys=True))
    if len(results) != len(numbers):
        raise SystemExit(1)
    if args.extract_to:
        extract_completed(args.output, numbers, args.extract_to, args.sevenzip, args.wait)


if __name__ == "__main__":
    main()
