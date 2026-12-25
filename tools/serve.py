"""Static server for public that tells the browser to revalidate every file (no stale page after an edit).

Usage: python tools/serve.py [port]   (default 8776, bound to 127.0.0.1)
"""
import functools, http.server, sys
from pathlib import Path

PUBLIC = Path(__file__).resolve().parents[1] / "public"


class NoCache(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):                       # page, scripts and the model revalidate; the 11 MB wasm and meshes cache
        path = self.path.split("?")[0]
        if path.endswith(("/", ".html", ".js", ".xml", ".css", ".json")):
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()


port = int(sys.argv[1]) if len(sys.argv) > 1 else 8776
http.server.ThreadingHTTPServer(("127.0.0.1", port), functools.partial(NoCache, directory=str(PUBLIC))).serve_forever()
