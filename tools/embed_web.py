"""PlatformIO pre-build step: turn web/index.html into src/web_page.h so the
dashboard ships inside the firmware (no separate filesystem upload)."""
import gzip
import pathlib

Import("env")  # noqa: F821  (provided by PlatformIO)

root = pathlib.Path(env["PROJECT_DIR"])  # noqa: F821
html = (root / "web" / "index.html").read_bytes()
packed = gzip.compress(html, 9)
out = root / "src" / "web_page.h"
rows = [", ".join(str(b) for b in packed[i:i + 20]) for i in range(0, len(packed), 20)]
text = (
    "// Generated from web/index.html by tools/embed_web.py. Do not edit.\n"
    "#pragma once\n#include <Arduino.h>\n"
    f"static const size_t WEB_PAGE_GZ_LEN = {len(packed)};\n"
    "static const uint8_t WEB_PAGE_GZ[] PROGMEM = {\n    " + ",\n    ".join(rows) + "\n};\n"
)
if not out.exists() or out.read_text() != text:
    out.write_text(text)
print(f"embed_web: dashboard {len(html)} bytes -> {len(packed)} bytes gzipped")
