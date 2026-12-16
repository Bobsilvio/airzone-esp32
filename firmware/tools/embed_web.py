#!/usr/bin/env python3
"""Genera src/web_gz.h da web/index.html: pagina principale compressa (gzip) + ETag.

PlatformIO lo lancia prima di ogni build (extra_scripts in platformio.ini);
si può anche eseguire a mano:  python3 tools/embed_web.py
La compressione è deterministica (mtime=0), così l'header cambia solo se cambia la pagina.
"""
import gzip
import hashlib
import os

def project_dir():
    g = globals()
    if "Import" in g:                   # dentro PlatformIO (__file__ non è definito): Import("env") crea la variabile env
        g["Import"]("env")
        return g["env"]["PROJECT_DIR"]
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate():
    root = project_dir()
    src = os.path.join(root, "web", "index.html")
    dst = os.path.join(root, "src", "web_gz.h")
    html = open(src, "rb").read()
    gz = gzip.compress(html, 9, mtime=0)
    etag = hashlib.md5(gz).hexdigest()[:12]
    rows = [",".join("0x%02x" % b for b in gz[i:i + 24]) for i in range(0, len(gz), 24)]
    out = ("// GENERATO da web/index.html da tools/embed_web.py: non modificare a mano.\n"
           "// Pagina principale compressa (%d -> %d byte), servita a blocchi da handleRoot().\n"
           "#pragma once\n"
           "#define WEB_GZ_LEN %d\n"
           '#define WEB_ETAG "%s"\n'
           "static const uint8_t WEB_GZ[] = {\n%s\n};\n") % (len(html), len(gz), len(gz), etag, ",\n".join(rows))
    old = open(dst, "r", encoding="utf-8").read() if os.path.exists(dst) else None
    if old != out:                      # riscrivi solo se il contenuto cambia (non invalida la build)
        with open(dst, "w", encoding="utf-8") as f:
            f.write(out)
        print("embed_web: web_gz.h aggiornato (%d byte gzip, etag %s)" % (len(gz), etag))


if "Import" in globals():               # dentro PlatformIO
    generate()
elif __name__ == "__main__":
    generate()
