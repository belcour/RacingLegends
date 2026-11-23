// Marks functions whose decompilation reads an unbound ECX ("in_ECX") as __thiscall so that
// call sites show the object argument. Iterates because callers change once callees are fixed.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.symbol.SourceType;

public class FixThiscall extends GhidraScript {
    @Override
    public void run() throws Exception {
        DecompInterface ifc = new DecompInterface();
        ifc.setOptions(new DecompileOptions());
        if (!ifc.openProgram(currentProgram)) { println("decompiler open failed: " + ifc.getLastMessage()); return; }
        FunctionManager fm = currentProgram.getFunctionManager();
        for (int pass = 0; pass < 2; pass++) {
            int changed = 0, failed = 0;
            for (Function f : fm.getFunctions(true)) {
                if (monitor.isCancelled()) return;
                if ("__thiscall".equals(f.getCallingConventionName())) continue;
                if (f.isThunk() || f.isExternal()) continue;
                DecompileResults r = ifc.decompileFunction(f, 30, monitor);
                if (r == null || !r.decompileCompleted()) { failed++; continue; }
                String c = r.getDecompiledFunction().getC();
                if (c.contains("in_ECX")) {
                    f.setCallingConvention("__thiscall");
                    changed++;
                }
            }
            println("pass " + pass + ": marked " + changed + " functions __thiscall, " + failed + " failed");
            if (changed == 0) break;
        }
    }
}
