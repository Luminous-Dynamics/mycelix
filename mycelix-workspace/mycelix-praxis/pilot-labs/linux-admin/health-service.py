#!/usr/bin/env python3
"""Small standard-library-only service target for the Praxis Linux lab."""

from __future__ import annotations

import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Final

BIND_ADDRESS: Final[str] = "127.0.0.1"
DEFAULT_PORT: Final[int] = 8080


class HealthHandler(BaseHTTPRequestHandler):
    server_version = "PraxisLabHealth/0.1"

    def do_GET(self) -> None:  # noqa: N802 - BaseHTTPRequestHandler API
        if self.path not in {"/", "/healthz"}:
            self.send_error(404, "not found")
            return

        payload = {
            "service": "praxis-linux-admin-lab",
            "status": "ok",
        }
        body = json.dumps(payload, sort_keys=True).encode("utf-8")

        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format_string: str, *args: object) -> None:
        super().log_message(format_string, *args)


def main() -> None:
    raw_port = os.environ.get("PORT", str(DEFAULT_PORT))
    try:
        port = int(raw_port)
    except ValueError as exc:
        raise SystemExit("PORT must be an integer") from exc

    if not 1 <= port <= 65535:
        raise SystemExit("PORT must be between 1 and 65535")

    server = ThreadingHTTPServer((BIND_ADDRESS, port), HealthHandler)
    server.serve_forever()


if __name__ == "__main__":
    main()
