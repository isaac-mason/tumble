from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import os
import sys
from pathlib import Path


class Handler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cross-Origin-Opener-Policy", "same-origin")
        self.send_header("Cross-Origin-Embedder-Policy", "require-corp")
        super().end_headers()


os.chdir(Path(__file__).resolve().parents[2] / "build/demo/web/demos" / sys.argv[1] / "dist")
port = int(os.getenv("PORT", 8080))
print(f"Serving http://localhost:{port}/", flush=True)
ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()
