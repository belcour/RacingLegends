// Commits each function's decompiler-recovered parameters and return type to the database so
// call sites use real prototypes (needed for __thiscall "this" arguments to appear).
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.pcode.HighFunctionDBUtil;
import ghidra.program.model.symbol.SourceType;

public class CommitParams extends GhidraScript {
    @Override
    public void run() throws Exception {
        DecompInterface ifc = new DecompInterface();
        ifc.setOptions(new DecompileOptions());
        ifc.openProgram(currentProgram);
        int ok = 0, fail = 0;
        for (Function f : currentProgram.getFunctionManager().getFunctions(true)) {
            if (monitor.isCancelled()) break;
            if (f.isThunk() || f.isExternal()) continue;
            if (f.getSignatureSource() == SourceType.USER_DEFINED || f.getSignatureSource() == SourceType.IMPORTED) continue;
            DecompileResults r = ifc.decompileFunction(f, 30, monitor);
            if (r == null || r.getHighFunction() == null) { fail++; continue; }
            try {
                HighFunctionDBUtil.commitParamsToDatabase(r.getHighFunction(), true,
                        HighFunctionDBUtil.ReturnCommitOption.COMMIT, SourceType.ANALYSIS);
                ok++;
            } catch (Exception e) {
                fail++;
            }
        }
        println("committed " + ok + " prototypes, " + fail + " failed");
    }
}
