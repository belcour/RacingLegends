#!/usr/bin/env python3
"""Small reverse-engineering helpers over re/out (run with tools/venv/bin/python3).

  retool.py fn <addr|name>...          print decompiled function(s) (gpl_rc.c)
  retool.py range <lo> <hi>            print all functions in an address range
  retool.py up <addr> [depth]          callers tree
  retool.py down <addr> [depth]        callees tree
  retool.py dis <addr> [count]         disassemble gpl.exe at address
  retool.py writers <hexaddr>          functions writing a global (datarefs)
"""
import collections
import os
import re
import struct
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.join(ROOT, "re", "out")
EXE = os.path.join(ROOT, "..", "gpl.exe")
HDR = re.compile(r"/\* ==== (\S+) @ ([0-9a-f]{8}) ==== \*/")


def functions():
    res = collections.OrderedDict()
    for name in ("gpl_rc.c", "gpl_rc_part.c"):
        if os.path.exists(os.path.join(OUT, name)):
            _load(os.path.join(OUT, name), res)
    return res


def _load(path, res):
    cur, buf = None, []
    with open(path, errors="replace") as f:
        for line in f:
            m = HDR.match(line)
            if m:
                if cur:
                    res[cur[1]] = (cur[0], "".join(buf))
                cur, buf = (m.group(1), m.group(2)), [line]
            elif cur:
                buf.append(line)
    if cur:
        res[cur[1]] = (cur[0], "".join(buf))


def graph():
    callers, callees, name = collections.defaultdict(set), collections.defaultdict(set), {}
    for l in open(os.path.join(OUT, "calls.tsv")):
        a, an, b, bn = l.rstrip("\n").split("\t")
        callers[b].add(a)
        callees[a].add(b)
        name[a], name[b] = an, bn
    return callers, callees, name


def tree(edges, name, f, depth, maxd, seen):
    print("  " * depth + name.get(f, f), f)
    if depth >= maxd:
        return
    for c in sorted(edges[f]):
        if c not in seen:
            seen.add(c)
            tree(edges, name, c, depth + 1, maxd, seen)


def main():
    cmd, args = sys.argv[1], sys.argv[2:]
    if cmd in ("fn", "range"):
        fs = functions()
        if cmd == "fn":
            byname = {v[0]: k for k, v in fs.items()}
            for a in args:
                k = byname.get(a, a.lower().zfill(8))
                print(fs.get(k, ("", "/* not found: %s */\n" % a))[1])
        else:
            lo, hi = int(args[0], 16), int(args[1], 16)
            for k, v in fs.items():
                if lo <= int(k, 16) < hi:
                    print(v[1])
    elif cmd in ("up", "down"):
        callers, callees, name = graph()
        f = args[0].lower().zfill(8)
        tree(callers if cmd == "up" else callees, name, f, 0, int(args[1]) if len(args) > 1 else 4, {f})
    elif cmd == "dis":
        import capstone
        import pefile
        pe = pefile.PE(EXE)
        base = pe.OPTIONAL_HEADER.ImageBase
        img = pe.get_memory_mapped_image()
        md = capstone.Cs(capstone.CS_ARCH_X86, capstone.CS_MODE_32)
        a = int(args[0], 16)
        n = int(args[1]) if len(args) > 1 else 40
        for ins in md.disasm(img[a - base:a - base + n * 15], a):
            print("%08x: %-8s %s" % (ins.address, ins.mnemonic, ins.op_str))
            n -= 1
            if n <= 0:
                break
    elif cmd == "writers":
        a = args[0].lower().zfill(8)
        for l in open(os.path.join(OUT, "datarefs.tsv")):
            r = l.rstrip("\n").split("\t")
            if r[2] == a:
                print(r[1], r[3])


if __name__ == "__main__":
    main()
