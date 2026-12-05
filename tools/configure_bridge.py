"""Generate the private build's optional Hermes bridge address."""
import json
import os
from pathlib import Path
from urllib.parse import urlsplit

Import("env")

address = os.environ.get("HERMES_BRIDGE_URL", "").strip().rstrip("/")
if address:
    url = urlsplit(address)
    if (url.scheme != "https" or not url.hostname or url.username or url.password
            or url.query or url.fragment or not address.isascii()
            or any(ch.isspace() for ch in address)):
        raise ValueError("HERMES_BRIDGE_URL must be an HTTPS base URL")

build = Path(env.subst("$BUILD_DIR"))
build.mkdir(parents=True, exist_ok=True)
target = build / "bridge_config.h"
header = f"#pragma once\n\nconstexpr char HermesBridgeUrl[] = {json.dumps(address)};\n"
if not target.exists() or target.read_text() != header:
    target.write_text(header)
env.Append(CPPPATH=[str(build)])
