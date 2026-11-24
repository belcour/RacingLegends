#!/usr/bin/env python3
"""Regenerate src/sim/gen from re/select/sim.txt.

Runs decomp2c.py, then writes:
  gen/gcall_table.inc  address -> function entries for translated, overridden and native functions
  gen/gcall_protos.h   unprototyped declarations for those functions
  gen/stubs.c          loud stubs for functions referenced but neither translated nor provided
Native functions are those defined in src/sim/*.c (psys etc.) or src/sim/fix/*.c whose names
match an original function name.
"""
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SIM = os.path.join(ROOT, "src", "sim")
GEN = os.path.join(SIM, "gen")
RE_OUT = os.path.join(ROOT, "re", "out")


def defined_functions(paths):
    names = set()
    rx = re.compile(r"^[A-Za-z_][\w \*]*?\b([A-Za-z_]\w*)\s*\([^;{]*\)\s*\{", re.M)
    for p in paths:
        for root, _, files in os.walk(p) if os.path.isdir(p) else [(os.path.dirname(p), [], [os.path.basename(p)])]:
            for fn in files:
                if fn.endswith(".c"):
                    with open(os.path.join(root, fn)) as f:
                        names.update(rx.findall(f.read()))
    return names


def main():
    os.makedirs(GEN, exist_ok=True)
    out = os.path.join(GEN, "sim_gen.c")
    subprocess.check_call([sys.executable, os.path.join(ROOT, "re", "tools", "decomp2c.py"),
                           "--select", os.path.join(ROOT, "re", "select", "sim.txt"),
                           "--out", out, "--overrides", os.path.join(SIM, "fix")])

    name_to_addr = {}
    with open(os.path.join(RE_OUT, "functions.tsv")) as f:
        for line in f:
            a, n = line.split("\t")[:2]
            name_to_addr.setdefault(n, a)

    native_files = [os.path.join(SIM, fn) for fn in os.listdir(SIM) if fn.endswith(".c")]
    natives = defined_functions(native_files + [os.path.join(SIM, "fix")])
    natives |= {"__ftol"}  # inline in ghidra.h

    entries = []
    with open(out + ".gcall.inc") as f:
        for line in f:
            m = re.search(r"\{0x([0-9a-f]{8}), \(code \*\)(\w+)\}", line)
            if m:
                entries.append((m.group(1), m.group(2)))
    have = set(n for _, n in entries)
    for n in sorted(natives):
        if n == "__ftol":
            continue
        if n in name_to_addr and n not in have:
            entries.append((name_to_addr[n], n))
            have.add(n)

    missing = []
    with open(out + ".missing.txt") as f:
        for line in f:
            ad, nm, proto = line.rstrip("\n").split("\t")
            nm = nm.replace("::", "__").replace("~", "dtor_")
            if nm not in natives:
                missing.append((ad, nm, proto))
    for ad, nm, _ in missing:
        if nm not in have and nm != "__ftol":
            entries.append((ad, nm))
            have.add(nm)

    with open(os.path.join(GEN, "gcall_table.inc"), "w") as f:
        for ad, nm in sorted(entries):
            f.write("    GCALL_ENTRY(0x%s, %s)\n" % (ad, nm))
    with open(os.path.join(GEN, "gcall_protos.h"), "w") as f:
        f.write("/* Generated. */\n")
        for _, nm in sorted(entries, key=lambda e: e[1]):
            f.write("void %s();\n" % nm)

    with open(os.path.join(GEN, "stubs.c"), "w") as f:
        f.write('/* Generated stubs: original functions not translated yet. Calling one aborts. */\n')
        f.write('#include "ghidra.h"\n#include "sim_gen.c.protos.h"\n#include "stub.h"\n\n')
        for ad, nm, proto in missing:
            ret = proto.split(nm)[0].strip()
            body = 'gpl_stub("%s", 0x%s);' % (nm, ad)
            if ret != "void":
                body += " return 0;" if "*" not in ret else " return 0;"
                if ret in ("float", "double", "float10"):
                    body = body.replace("return 0;", "return 0.0;")
            f.write("%s { %s }\n" % (proto, body))
    print("gcall entries: %d, stubs: %d, natives: %d" % (len(entries), len(missing), len(natives)))


if __name__ == "__main__":
    main()
