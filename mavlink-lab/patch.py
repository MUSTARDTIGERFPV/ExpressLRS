"""CRLF-safe exact-substring patching for the ELRS tree (working copies here are CRLF).
usage in python: from patch import rep; rep(path, old, new)   (old must occur exactly once; \\n in old/new is mapped
to the file's newline)"""
import os

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")


def rep(path, old, new, count=1):
    p = os.path.join(ROOT, path)
    s = open(p, newline="").read()
    nl = "\r\n" if "\r\n" in s else "\n"
    o, n = old.replace("\n", nl), new.replace("\n", nl)
    c = s.count(o)
    if c != count:
        raise SystemExit(f"{path}: expected {count} match(es), found {c}:\n{old[:200]}")
    s = s.replace(o, n)
    open(p, "w", newline="").write(s)
    print(f"patched {path}")
