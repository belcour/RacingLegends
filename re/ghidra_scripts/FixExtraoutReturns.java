// Callers read EAX after calling functions Ghidra typed "void" (extraout_EAX): typically C++
// constructors returning `this`, or helpers whose result is left in EAX. Give those callees an
// int return type, then re-commit their callers. Repeats until stable (max 3 passes).
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.address.Address;
import ghidra.program.model.data.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.pcode.*;
import ghidra.program.model.symbol.SourceType;
import java.util.*;

public class FixExtraoutReturns extends GhidraScript {
    @Override
    public void run() throws Exception {
        DecompInterface ifc = new DecompInterface();
        ifc.setOptions(new DecompileOptions());
        ifc.openProgram(currentProgram);
        ghidra.program.model.lang.Register eax = currentProgram.getRegister("EAX");
        for (int pass = 0; pass < 3; pass++) {
            Set<Function> fixed = new HashSet<>();
            for (Function f : currentProgram.getFunctionManager().getFunctions(true)) {
                if (monitor.isCancelled()) return;
                DecompileResults r = ifc.decompileFunction(f, 30, monitor);
                if (r == null || r.getHighFunction() == null) continue;
                Iterator<PcodeOpAST> it = r.getHighFunction().getPcodeOps();
                while (it.hasNext()) {
                    PcodeOpAST op = it.next();
                    if (op.getOpcode() != PcodeOp.INDIRECT) continue;
                    Varnode out = op.getOutput();
                    if (out == null || !out.isRegister() || out.getAddress().getOffset() != eax.getAddress().getOffset()) continue;
                    if (out.getDescendants() == null || !out.getDescendants().hasNext()) continue;
                    // input(1) is the iop: the call that may have changed EAX
                    PcodeOp call = currentProgram.getListing() == null ? null
                            : r.getHighFunction().getOpRef((int) op.getInput(1).getOffset());
                    if (call == null || call.getOpcode() != PcodeOp.CALL) continue;
                    Varnode tgt = call.getInput(0);
                    if (!tgt.isAddress()) continue;
                    Function callee = getFunctionAt(tgt.getAddress());
                    if (callee == null || callee.isExternal() || callee.isThunk()) continue;
                    if (!(callee.getReturnType() instanceof VoidDataType)) continue;
                    if (callee.getEntryPoint().getOffset() >= 0x51e000L) continue; // CRT
                    fixed.add(callee);
                }
            }
            for (Function c : fixed) {
                c.setReturnType(IntegerDataType.dataType, SourceType.USER_DEFINED);
            }
            println("pass " + pass + ": " + fixed.size() + " callees now return int");
            if (fixed.isEmpty()) break;
            Set<Function> callers = new HashSet<>();
            for (Function c : fixed) callers.addAll(c.getCallingFunctions(monitor));
            for (Function f : callers) {
                if (f.getSignatureSource() == SourceType.USER_DEFINED) continue;
                DecompileResults r = ifc.decompileFunction(f, 30, monitor);
                if (r == null || r.getHighFunction() == null) continue;
                try {
                    HighFunctionDBUtil.commitParamsToDatabase(r.getHighFunction(), true,
                            HighFunctionDBUtil.ReturnCommitOption.COMMIT, SourceType.ANALYSIS);
                } catch (Exception e) { }
            }
        }
    }
}
