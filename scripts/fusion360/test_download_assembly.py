"""Offline transfer and inventory regressions. Only temporary directories are used."""

import hashlib
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from urllib.error import URLError

import download_assembly as gallery


def sha(data):
    return hashlib.sha256(data).hexdigest()


class DownloadTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.archive = self.root / "a1.0.0_00.7z"
        self.partial = self.root / "a1.0.0_00.7z.partial"
        self.journal = self.root / "a1.0.0_00.7z.parts"
        self.blocks = [b"abcd", b"efgh", b"ij"]
        self.data = b"".join(self.blocks)
        digests = b"".join(hashlib.md5(b, usedforsecurity=False).digest() for b in self.blocks)
        self.etag = hashlib.md5(digests, usedforsecurity=False).hexdigest() + "-3"
        self.replace(gallery, "PART", 4)
        self.replace(gallery, "VOLUMES", [(len(self.data), self.etag)] * 2)
        self.replace(gallery, "log", lambda *args: None)
        self.sleep = self.replace(gallery.time, "sleep", autospec=True)
        self.urlopen = self.replace(gallery.urllib.request, "urlopen", side_effect=self.response)

    def replace(self, obj, name, *args, **kwargs):
        change = patch.object(obj, name, *args, **kwargs)
        self.addCleanup(change.stop)
        return change.start()

    def response(self, request, timeout):
        self.assertGreater(timeout, 0)
        self.assertEqual(request.get_header("If-match"), f'"{self.etag}"')
        interval = request.get_header("Range").removeprefix("bytes=")
        start, end = map(int, interval.split("-"))
        self.assertLess(end, len(self.data))
        result = io.BytesIO(self.data[start:end+1])
        result.status = 206
        result.headers = {"ETag": f'"{self.etag}"', "Content-Range": f"bytes {interval}/10"}
        return result

    def saved(self, data, parts):
        self.partial.write_bytes(data)
        self.journal.write_text("".join(f"{i} {sha(self.blocks[i])}\n" for i in parts),
                                encoding="ascii")

    def test_resume_keeps_noncontiguous_valid_parts_and_short_tail(self):
        self.saved(b"abcd....ij", [2, 0])
        with self.journal.open("a", encoding="ascii") as stream:
            stream.write("1 partial")
        self.assertEqual(gallery.download(self.root, 0, 2), sha(self.data))
        self.assertEqual(self.urlopen.call_count, 1)
        self.assertEqual(self.urlopen.call_args.args[0].get_header("Range"), "bytes=4-7")
        self.assertEqual(self.archive.read_bytes(), self.data)
        self.assertFalse(self.partial.exists())
        self.assertFalse(self.journal.exists())
        self.assertEqual(gallery.download(self.root, 0, 2), sha(self.data))
        self.assertEqual(self.urlopen.call_count, 1)

    def test_redownloads_only_corrupted_or_truncated_parts(self):
        self.saved(b"abcdBAD!i", [0, 1, 2])
        gallery.download(self.root, 0, 2)
        self.assertCountEqual([c.args[0].get_header("Range") for c in self.urlopen.call_args_list],
                              ["bytes=4-7", "bytes=8-9"])
        self.assertEqual(self.archive.read_bytes(), self.data)

    def test_incomplete_response_is_retried_without_publishing_a_short_part(self):
        self.saved(b"abcdefgh", [0, 1])

        def transient(request, timeout):
            response = self.response(request, timeout)
            if self.urlopen.call_count == 1:
                response.truncate(1)
            return response

        self.urlopen.side_effect = transient
        self.assertEqual(gallery.download(self.root, 0, 1), sha(self.data))
        self.assertEqual(self.urlopen.call_count, 2)
        self.assertEqual(self.archive.read_bytes(), self.data)

    def test_rejects_wrong_remote_etag_before_journaling(self):
        def wrong_version(request, timeout):
            result = self.response(request, timeout)
            result.headers["ETag"] = '"different"'
            return result

        self.saved(b"abcdefgh", [0, 1])
        before = self.journal.read_bytes()
        self.urlopen.side_effect = wrong_version
        self.assertEqual(gallery.download_volumes(self.root, [0], 1, 1, 3), {})
        self.assertFalse(self.archive.exists())
        self.assertEqual(self.journal.read_bytes(), before)
        self.assertEqual(self.urlopen.call_count, 1)
        self.sleep.assert_not_called()

    def test_verifies_multipart_checksum_and_preserves_existing_bad_archive(self):
        self.archive.write_bytes(b"abcdefghXX")
        with self.assertRaisesRegex(ValueError, "ETag mismatch"):
            gallery.download(self.root, 0, 2)
        self.assertEqual(self.archive.read_bytes(), b"abcdefghXX")
        self.urlopen.assert_not_called()

    def test_proxy_outage_resumes_only_the_failed_volume(self):
        self.saved(b"abcdefgh", [0, 1])
        requests = []

        def outage(request, timeout):
            requests.append((request.full_url.split("/")[-1], request.get_header("Range")))
            if len(requests) <= 8:
                raise URLError("proxy connection refused")
            return self.response(request, timeout)

        self.urlopen.side_effect = outage
        results = gallery.download_volumes(self.root, [0, 1], 1, 1, 3)
        self.assertEqual(results, {0: sha(self.data), 1: sha(self.data)})
        self.assertEqual(requests[:8], [(self.archive.name, "bytes=8-9")] * 8)
        self.assertEqual([name for name, _ in requests[8:-1]], ["a1.0.0_01.7z"] * 3)
        self.assertEqual(requests[-1], (self.archive.name, "bytes=8-9"))
        self.assertEqual(self.archive.read_bytes(), self.data)

    def test_persistent_interruption_stops_after_configured_retries(self):
        self.saved(b"abcdefgh", [0, 1])
        self.urlopen.side_effect = URLError("unavailable")
        self.assertEqual(gallery.download_volumes(self.root, [0], 1, 1, 2), {})
        self.assertEqual(self.urlopen.call_count, 8 * 3)
        self.assertFalse(self.archive.exists())
        self.assertEqual(self.partial.read_bytes(), b"abcdefgh")

    def test_duplicate_ids_are_reported_without_double_counting_joints(self):
        active = dict(sha256="a", types={"Revolute": 2, "Rigid": 1})
        rigid = dict(sha256="b", types={"Rigid": 3})
        empty = dict(sha256="c", types={})
        volumes = {
            "01": dict(samples={"1_a": active, "2_b": empty, "3_c": empty}),
            "00": dict(samples={"1_a": active, "2_b": rigid}),
        }
        self.assertEqual(gallery.summarize(volumes), dict(
            volumes=2, unique=3, active=1, rigidOnly=1, noJoints=1,
            types={"Revolute": 2, "Rigid": 4},
            duplicates=[dict(sample="1_a", volume="01", sameContent=True),
                        dict(sample="2_b", volume="01", sameContent=False)]))


if __name__ == "__main__":
    unittest.main()
