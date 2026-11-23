#!/usr/bin/env python3
"""Translate Ghidra decompiler output (re/out/gpl_all.c) into compilable i386 C.

    decomp2c.py --select ranges.txt --out src/sim/gen/sim_gen.c [--overrides src/sim/fix]

The selection file lists one item per line: a function address (004a38f0), a range
(45f400-467100), or a "tree:<addr>[:stop1,stop2]" call-graph closure. Lines starting with '#'
or '-' (exclusions, e.g. "-004a7f4a") are honoured.

Translation rules (see src/sim/ghidra.h for the runtime side):
  * globals become typed lvalue macros at their original address, defined per function with
    the type the decompiler used there;
  * every call through a function pointer goes through GCALL(), which maps original code
    addresses (as stored in game memory) to translated functions;
  * functions and code labels used as values become their original addresses;
  * functions with a hand-written override (any FUN_xxxxxxxx defined under --overrides) are
    skipped.
Outputs <out>, <out>.protos.h (all prototypes), <out>.missing.txt (called, not translated) and
<out>.gcall.inc (address -> function table entries).
"""
import argparse
import collections
import os
import re
import sys

RE_OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out")
HDR = re.compile(r"/\* ==== (\S+) @ ([0-9a-f]{8}) ==== \*/")
GLOBAL_RE = re.compile(
    r"\b((?:_?DAT|PTR_[A-Za-z0-9_]*?|s_[A-Za-z0-9_]*?|u_[A-Za-z0-9_]*?|BYTE|WORD|DWORD|FLOAT|DOUBLE|UNK|"
    r"switchD_[0-9a-f]{8}::switchdataD|LAB|PTR_LAB|PTR_FUN|PTR_PTR|PTR_DAT|"
    r"[A-Za-z_][A-Za-z0-9_]*?)_([0-9a-f]{8}))\b")
FUNC_NAME_RE = re.compile(r"\b(FUN_[0-9a-f]{8}|thunk_FUN_[0-9a-f]{8})\b")
IDENT_RE = re.compile(r"\b[A-Za-z_][A-Za-z0-9_]*\b")

C_KNOWN_TYPES = {
    "void", "char", "short", "int", "long", "float", "double", "bool", "byte", "uint", "ushort",
    "ulong", "longlong", "ulonglong", "float10", "float4", "float8", "undefined", "undefined1",
    "undefined2", "undefined3", "undefined4", "undefined5", "undefined6", "undefined7",
    "undefined8", "uint3", "int3", "dword", "word", "code", "success", "PapyFile", "piffChunk",
    "piffParseList", "HANDLE", "HWND", "HMODULE", "DWORD", "UINT", "WORD", "BOOL", "LCID", "FARPROC",
    "unsigned", "signed", "wchar16", "uint8_t", "uint16_t", "uint32_t", "int32_t",
}


SRC_FILE = "gpl_rc.c"


def _load_c(path, funcs):
    cur = None
    buf = []
    with open(path, errors="replace") as f:
        for line in f:
            m = HDR.match(line)
            if m:
                if cur:
                    funcs[cur[1]] = (cur[0], "".join(buf))
                cur = (m.group(1), m.group(2))
                buf = []
            elif cur:
                buf.append(line)
    if cur:
        funcs[cur[1]] = (cur[0], "".join(buf))


def load_functions():
    """gpl_rc.c, overlaid by gpl_rc_part.c (partial re-exports after signature fixes)."""
    funcs = collections.OrderedDict()
    _load_c(os.path.join(RE_OUT, SRC_FILE), funcs)
    part = os.path.join(RE_OUT, "gpl_rc_part.c")
    if os.path.exists(part):
        _load_c(part, funcs)
    return funcs


def load_tsv(name):
    rows = []
    with open(os.path.join(RE_OUT, name), errors="replace") as f:
        for line in f:
            rows.append(line.rstrip("\n").split("\t"))
    return rows


def c_type(tname, size):
    """Map a Ghidra data type display name to (decl_prefix, decl_suffix) for a macro lvalue."""
    t = tname.strip()
    m = re.match(r"^(.*?)\s*\[(\d*)\]$", t)
    if m:  # array
        elem, _ = c_type(m.group(1), 0)
        n = m.group(2) or "1"
        return elem, "[" + n + "]"
    stars = ""
    while t.endswith("*"):
        stars += "*"
        t = t[:-1].strip()
    base = {
        "undefined": "undefined", "undefined1": "undefined1", "undefined2": "undefined2",
        "undefined4": "undefined4", "undefined8": "undefined8", "byte": "byte", "char": "char",
        "uchar": "byte", "short": "short", "ushort": "ushort", "word": "ushort", "int": "int",
        "uint": "uint", "dword": "uint", "long": "long", "ulong": "ulong", "float": "float",
        "double": "double", "float10": "float10", "bool": "bool", "longlong": "longlong",
        "ulonglong": "ulonglong", "pointer": "undefined *", "void": "void", "code": "code",
        "string": "char", "TerminatedCString": "char", "unicode": "ushort",
        "PascalUnicode": "ushort", "ImageBaseOffset32": "uint",
    }.get(t)
    if base is None:
        if t in C_KNOWN_TYPES:
            base = t
        elif stars:
            base = "void"
        else:  # unknown struct: raw bytes
            return "undefined", "[%d]" % max(int(size or 1), 1)
    if t in ("string", "TerminatedCString", "unicode", "PascalUnicode") and not stars:
        return base, "[1]"
    return base + (" " + stars if stars else ""), ""


def sanitize_signature(sig):
    """Make a Ghidra prototype compilable: unknown type names become void (behind pointers)."""
    sig = sig.strip().rstrip(";")
    sig = sig.replace("__thiscall ", "").replace("__cdecl ", "").replace("__stdcall ", "")
    sig = sig.replace("__fastcall ", "")

    def fix_types(seg):
        out = []
        for tok in re.split(r"(\W)", seg):
            if re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", tok) and tok not in C_KNOWN_TYPES and not tok.startswith(("param_", "this", "FUN_", "thunk_")) and tok not in ("const", "struct", "enum"):
                out.append(tok)
            else:
                out.append(tok)
        return "".join(out)

    m = re.match(r"^(.*?)\b([A-Za-z_][A-Za-z0-9_]*)\s*\((.*)\)$", sig)
    if not m:
        return None
    ret, name, params = m.group(1).strip(), m.group(2), m.group(3).strip()

    def fix_decl(d, is_ret=False):
        d = d.strip()
        if d in ("void", "") or d == "...":
            return d
        toks = re.findall(r"[A-Za-z_][A-Za-z0-9_]*|\*|\[\d*\]", d)
        # last identifier is the name (for params), unless it's a return type
        words = [t for t in toks if re.match(r"[A-Za-z_]", t)]
        if not words:
            return d
        if is_ret:
            typ, pname = words, None
        else:
            typ, pname = (words[:-1], words[-1]) if len(words) > 1 else (words, None)
        nstars = d.count("*")
        base = " ".join(typ)
        base = re.sub(r"\b(struct|enum|class)\b\s*", "", base).strip()
        if base not in C_KNOWN_TYPES and " " not in base:
            if nstars == 0:
                base = "undefined4"
            else:
                base = "void"
        if base == "long":
            base = "long"
        r = base + (" " + "*" * nstars if nstars else "")
        if pname:
            r += " " + pname
        return r

    ret_c = fix_decl(ret, True) if ret else "void"
    if params in ("", "void"):
        plist = "void"
    else:
        parts = [p for p in params.split(",")]
        plist = ", ".join(fix_decl(p) for p in parts)
    return "%s %s(%s)" % (ret_c, name, plist)


def find_matching(s, i):
    """s[i] == '(' ; return index of matching ')'."""
    depth = 0
    for j in range(i, len(s)):
        c = s[j]
        if c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return j
    return -1


def rewrite_indirect_calls(body):
    """(*E)(args) -> GCALL(E)(args) for any callee expression E."""
    out = []
    i = 0
    n = len(body)
    while i < n:
        if body[i] == "(" and i + 1 < n and body[i + 1] == "*":
            j = find_matching(body, i)
            if j > 0:
                k = j + 1
                while k < n and body[k] in " \t":
                    k += 1
                prev = body[:i].rstrip()[-1:] if body[:i].rstrip() else ""
                # A call through a pointer: "(*E)(" not preceded by an identifier/')' (which
                # would make it a parenthesised multiplication operand of a call).
                if k < n and body[k] == "(" and not re.match(r"[A-Za-z0-9_\]]", prev or " "):
                    inner = body[i + 2:j]
                    inner = rewrite_indirect_calls(inner)
                    out.append("GCALL(" + inner + ")")
                    i = j + 1
                    continue
        out.append(body[i])
        i += 1
    return "".join(out)


STACK_VAR_RE = re.compile(
    r"^(\s*)([A-Za-z_][\w ]*?(?:\s*\*+)?)\s*\b((?:local|[a-z]+Stack)_([0-9a-f]+))\s*(\[\s*(\d+)\s*\])?\s*;\s*$",
    re.M)


def rebuild_stack_frame(body):
    """Ghidra splits the original stack frame into independent locals named by their frame
    offset (local_30 = entry ESP - 0x30). Code that passes &local_30 as an array relies on the
    original layout, so all stack locals become views into one frame buffer at their offsets."""
    decls = []
    for m in STACK_VAR_RE.finditer(body):
        typ = m.group(2).strip()
        if typ in ("return", "goto"):
            continue
        decls.append((m.start(), m.end(), typ, m.group(3), int(m.group(4), 16), m.group(6)))
    if not decls:
        return body, []
    top = max(d[4] for d in decls)
    frame = top + 16
    lines = ["  uint8_t gh_frame[%d] __attribute__((aligned(16))) = {0};\n" % frame]
    macros = []
    for _, _, typ, name, off, arr in decls:
        pos = top - off
        if arr:
            lines.append("#define %s (*(%s (*)[%s])(gh_frame + %d))\n" % (name, typ, arr, pos))
        else:
            lines.append("#define %s (*(%s *)(gh_frame + %d))\n" % (name, typ, pos))
        macros.append(name)
    # drop the original declarations; insert the frame where the first one was
    out = []
    last = 0
    first = True
    for s, e, *_ in decls:
        out.append(body[last:s])
        if first:
            out.append("".join(lines))
            first = False
        last = e + 1 if e < len(body) and body[e:e + 1] == "\n" else e
    out.append(body[last:])
    return "".join(out), macros


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--select", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--overrides", default=None)
    ap.add_argument("--stop", default="", help="comma-separated addresses not to translate")
    args = ap.parse_args()

    funcs = load_functions()
    name_to_addr = {v[0]: k for k, v in funcs.items()}
    protos = {r[0]: r[1] for r in load_tsv("prototypes.tsv") if len(r) >= 2}
    if os.path.exists(os.path.join(RE_OUT, "prototypes_part.tsv")):
        protos.update({r[0]: r[1] for r in load_tsv("prototypes_part.tsv") if len(r) >= 2})
    fglobals = collections.defaultdict(dict)
    for r in load_tsv("func_globals.tsv"):
        if len(r) >= 5:
            fglobals[r[0]][r[1]] = (r[2], r[3], r[4])
    gtypes = {}
    for r in load_tsv("globals.tsv"):
        if len(r) >= 3:
            gtypes[r[0]] = (r[2], r[1])
    callees = collections.defaultdict(set)
    for r in load_tsv("calls.tsv"):
        if len(r) >= 4:
            callees[r[0]].add(r[2])

    # Overrides: functions implemented by hand.
    overridden = set()
    if args.overrides and os.path.isdir(args.overrides):
        for root, _, files in os.walk(args.overrides):
            for fn in files:
                if fn.endswith(".c"):
                    with open(os.path.join(root, fn)) as f:
                        for m in re.finditer(r"^\s*[A-Za-z_][\w \*]*?\b(FUN_[0-9a-f]{8}|[A-Za-z_]\w*)\s*\([^;{]*\)\s*\{",
                                             f.read(), re.M):
                            overridden.add(m.group(1))

    # Selection.
    stop = set(a.zfill(8) for a in args.stop.split(",") if a)
    selected = set()
    excluded = set()
    with open(args.select) as f:
        for line in f:
            line = line.split("#")[0].strip()
            if not line:
                continue
            if line.startswith("-"):
                excluded.add(line[1:].strip().zfill(8))
                continue
            if line.startswith("tree:"):
                parts = line[5:].split(":")
                root = parts[0].zfill(8)
                tstop = set(a.zfill(8) for a in parts[1].split(",")) if len(parts) > 1 and parts[1] else set()
                st = [root]
                visited = set()
                while st:
                    a = st.pop()
                    if a in visited or a in tstop or a in stop:
                        continue
                    visited.add(a)
                    if a not in funcs:
                        continue
                    nm = funcs[a][0]
                    # never pull CRT / Win32 / library code into the translation
                    if not (nm.startswith("FUN_") or nm.startswith("thunk_FUN_")) or int(a, 16) >= 0x51e000:
                        continue
                    selected.add(a)
                    st.extend(callees[a])
                continue
            if "-" in line:
                lo, hi = (int(x, 16) for x in line.split("-"))
                for a in funcs:
                    if lo <= int(a, 16) < hi:
                        selected.add(a)
                continue
            selected.add(line.zfill(8))
    selected -= excluded
    selected -= stop
    selected = sorted(a for a in selected if a in funcs and funcs[a][0] not in overridden)

    out_c = []
    out_c.append("/* Generated by re/tools/decomp2c.py from the Ghidra decompilation of gpl.exe.\n"
                 " * Do not edit: put corrected functions in src/sim/fix/ instead. */\n")
    out_c.append('#include "ghidra.h"\n#include "%s"\n\n' % (os.path.basename(args.out) + ".protos.h"))

    referenced = set()
    gcall = []
    for a in selected:
        name, text = funcs[a]
        body = text
        # strip Ghidra comments that are warnings
        body = re.sub(r"/\* WARNING:.*?\*/\n?", "", body)
        body = body.replace("switchD_", "switchD_")
        # namespace-qualified jump tables: X::switchdataD_ADDR -> switchdataD_ADDR
        body = re.sub(r"\bswitchD_[0-9a-f]{8}::(switchdataD_[0-9a-f]{8})", r"\1", body)
        body = rewrite_indirect_calls(body)
        body, frame_macros = rebuild_stack_frame(body)

        # globals
        macros = {}
        used_globals = set(m.group(1) for m in GLOBAL_RE.finditer(body))
        fg = fglobals.get(a, {})
        local_labels = set(re.findall(r"^\s*([A-Za-z_]\w*):", body, re.M))
        for g in sorted(used_globals):
            if g in local_labels:
                continue
            m = re.search(r"_([0-9a-f]{8})$", g)
            addr = m.group(1)
            if g.startswith(("FUN_", "thunk_FUN_")):
                continue
            if g.startswith("LAB_") or g.startswith("switchdataD_") and False:
                macros[g] = "#define %s (*(code *)0x%s)" % (g, addr)
                continue
            if g.startswith(("param_", "local_", "iVar", "uVar", "fVar", "puVar", "pcVar", "piVar",
                             "pfVar", "bVar", "cVar", "sVar", "lVar", "dVar", "ppuVar", "pbVar",
                             "auStack", "abStack", "in_", "unaff_", "extraout_", "uStack", "iStack",
                             "fStack", "pvVar", "psVar", "ppcVar", "pdVar")):
                continue
            if g in fg:
                tname, size = fg[g][1], fg[g][2]
            elif addr in gtypes:
                tname, size = gtypes[addr]
            elif g.startswith("s_"):
                tname, size = "char[1]", 1
            elif g.startswith("u_"):
                tname, size = "ushort[1]", 2
            elif g.startswith(("PTR_", "switchdataD")):
                tname, size = "undefined *", 4
            elif g.startswith("FLOAT_"):
                tname, size = "float", 4
            elif g.startswith("DOUBLE_"):
                tname, size = "double", 8
            elif g.startswith("WORD_"):
                tname, size = "ushort", 2
            elif g.startswith("DWORD_") or g.startswith("_DAT_"):
                tname, size = "undefined4", 4
            else:
                tname, size = "undefined", 1
            if g.startswith("s_") and tname in ("undefined", "undefined1", "string", "TerminatedCString"):
                tname = "char[1]"
            pre, suf = c_type(tname, size)
            if suf:
                macros[g] = "#define %s (*(%s (*)%s)0x%s)" % (g, pre, suf, addr)
            else:
                macros[g] = "#define %s (*(%s *)0x%s)" % (g, pre, addr)

        # functions used as values -> original addresses
        def fn_value(mo):
            nm = mo.group(1)
            rest = body_ref[0][mo.end():mo.end() + 3]
            if rest.lstrip().startswith("("):
                return nm
            ad = name_to_addr.get(nm)
            if ad:
                return "((code *)0x%s)" % ad
            return nm
        body_ref = [body]
        body = FUNC_NAME_RE.sub(fn_value, body)

        # called functions
        for mo in re.finditer(r"\b([A-Za-z_][A-Za-z0-9_@?]*)\s*\(", body):
            nm = mo.group(1)
            if nm in name_to_addr and nm != name:
                referenced.add(nm)
        referenced.add(name)

        out_c.append("/* %s @ %s */\n" % (name, a))
        for g in sorted(macros):
            out_c.append(macros[g] + "\n")
        out_c.append(body.strip() + "\n")
        for g in sorted(macros):
            out_c.append("#undef %s\n" % g)
        for g in frame_macros:
            out_c.append("#undef %s\n" % g)
        out_c.append("\n")
        gcall.append((a, name))

    # prototypes
    proto_lines = ["/* Generated prototypes. */\n#pragma once\n#include \"ghidra.h\"\n\n"]
    translated_names = set(funcs[a][0] for a in selected)
    missing = []
    for nm in sorted(referenced):
        ad = name_to_addr[nm]
        sig = protos.get(ad)
        s2 = sanitize_signature(sig) if sig else None
        if not s2:
            s2 = "undefined4 %s()" % nm
        # names that clash with C library symbols are prefixed by the CRT shim
        proto_lines.append(s2 + ";\n")
        if nm not in translated_names and nm not in overridden:
            missing.append((ad, nm, s2))

    with open(args.out, "w") as f:
        f.write("".join(out_c))
    with open(args.out + ".protos.h", "w") as f:
        f.write("".join(proto_lines))
    with open(args.out + ".missing.txt", "w") as f:
        for ad, nm, s2 in missing:
            f.write("%s\t%s\t%s\n" % (ad, nm, s2))
    with open(args.out + ".gcall.inc", "w") as f:
        for ad, nm in gcall:
            f.write("    {0x%s, (code *)%s},\n" % (ad, nm))
    print("translated %d functions, %d referenced-but-missing" % (len(selected), len(missing)),
          file=sys.stderr)


if __name__ == "__main__":
    main()
