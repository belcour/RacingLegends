#!/bin/sh
# Re-export (ExportDecompC) the functions of the current sim selection plus their callers into
# re/out/gpl_rc_part.c, and refresh prototypes. Usage: re/tools/reexport.sh
set -e
cd "$(dirname "$0")/../.."
python3 - <<'PY'
import re
gen=open('src/sim/gen/sim_gen.c').read()
addrs=set(re.findall(r'^/\* \S+ @ ([0-9a-f]{8}) \*/',gen,re.M))
for l in open('src/sim/gen/sim_gen.c.missing.txt'): addrs.add(l.split('\t')[0])
for l in open('re/signatures.txt'):
    l=l.strip()
    if l and not l.startswith('#'): addrs.add(l.split('\t')[0])
import os
if os.path.exists('re/out/reexport_extra.txt'):
    addrs |= set(l.strip() for l in open('re/out/reexport_extra.txt') if l.strip())
open('re/out/reexport.txt','w').write('\n'.join(sorted(addrs))+'\n')
print(len(addrs),'functions to re-export')
PY
export JAVA_HOME=$PWD/tools/jdk
tools/ghidra_12.2_PUBLIC/support/analyzeHeadless re/ghidra_proj gpl -process gpl.exe -noanalysis -readOnly \
  -scriptPath re/ghidra_scripts -postScript ExportDecompC.java $PWD/re/out @$PWD/re/out/reexport.txt \
  > re/out/reexport.log 2>&1
grep -E "rc done|ERROR" re/out/reexport.log
