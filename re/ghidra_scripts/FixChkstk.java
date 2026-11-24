// 0x51f4c0 is MSVC's __chkstk/_alloca_probe (moves ESP down by EAX). Without the cspec call
// fixup Ghidra mis-tracks the stack of every function with a frame over 4 KB and invents dozens
// of stack parameters. Install the "alloca_probe" fixup, then re-commit those functions'
// prototypes (unless user-defined).
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.pcode.HighFunctionDBUtil;
import ghidra.program.model.symbol.SourceType;
import java.util.*;

public class FixChkstk extends GhidraScript {
    @Override
    public void run() throws Exception {
        Function probe = getFunctionAt(toAddr(0x51f4c0L));
        probe.setName("__alloca_probe", SourceType.USER_DEFINED);
        probe.setCallFixup("alloca_probe");
        Set<Function> callers = probe.getCallingFunctions(monitor);
        DecompInterface ifc = new DecompInterface();
        ifc.setOptions(new DecompileOptions());
        ifc.openProgram(currentProgram);
        int ok = 0;
        for (Function f : callers) {
            if (f.getSignatureSource() == SourceType.USER_DEFINED) continue;
            // drop the bogus parameters first so the decompiler re-derives them
            f.replaceParameters(new ArrayList<>(), Function.FunctionUpdateType.DYNAMIC_STORAGE_ALL_PARAMS,
                    true, SourceType.DEFAULT);
            f.setSignatureSource(SourceType.DEFAULT);
        }
        for (Function f : callers) {
            if (f.getSignatureSource() == SourceType.USER_DEFINED) continue;
            DecompileResults r = ifc.decompileFunction(f, 60, monitor);
            if (r == null || r.getHighFunction() == null) continue;
            try {
                HighFunctionDBUtil.commitParamsToDatabase(r.getHighFunction(), true,
                        HighFunctionDBUtil.ReturnCommitOption.COMMIT, SourceType.ANALYSIS);
                ok++;
                println(f.getName() + ": " + f.getPrototypeString(false, false));
            } catch (Exception e) {
                println("failed " + f.getName() + ": " + e);
            }
        }
        println("alloca_probe fixup installed; re-committed " + ok + " of " + callers.size() + " callers");
    }
}
