"""Exercise the actual pipe, snapshot hand-off and read-only HTTP interface."""
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import sys
from threading import Thread
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "viewer"))
from server import Handler, Latest

EXE = sys.argv.pop(1)
PACKET = b"100 113 1 0 0 .5 0 1 1\n.04 .04 0\n.03 .03 .4\n"


class Pipeline(unittest.TestCase):
    def test_bad_input(self):
        for bad in (b"", b"100 1 1 0 0 .5 0 -1 0", PACKET[:-3], PACKET*2):
            result = subprocess.run([EXE, "--replay", "-"], input=bad, capture_output=True)
            self.assertNotEqual(result.returncode, 0)

    def test_pipe_to_browser(self):
        with subprocess.Popen([EXE, "--replay", "-"], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE) as child:
            child.stdin.write(PACKET)
            child.stdin.close()
            latest = Latest()
            latest.consume(child)
        self.assertEqual(latest.read()[0], "ended")
        with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
            server.latest = latest
            url = f"http://127.0.0.1:{server.server_port}"
            thread = Thread(target=server.serve_forever)
            thread.start()
            try:
                for path in ("/", "/view.js", "/view.css"):
                    with urllib.request.urlopen(url+path, timeout=2) as r:
                        self.assertGreater(len(r.read()), 0)
                with urllib.request.urlopen(url+"/frame", timeout=2) as r:
                    self.assertEqual(r.headers["X-Stream"], "ended")
                    doc = json.load(r)
                    self.assertFalse(doc["demo"])
                    self.assertEqual(doc["cells"], [[2628,3,3,0,.4,0,0,0,0,0]])
                with self.assertRaises(urllib.error.HTTPError) as error:
                    urllib.request.urlopen(url+"/server.py", timeout=2)
                self.assertEqual(error.exception.code, 404)
            finally:
                server.shutdown()
                thread.join()
        latest.state = "running"
        with patch("server.monotonic", return_value=latest.received+1):
            self.assertEqual(latest.read()[0], "stale")


if __name__ == "__main__":
    unittest.main()
