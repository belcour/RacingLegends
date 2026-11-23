// Functions ending in "jmp __ftol" return __ftol's integer result in EAX, but Ghidra types them
// void. Give them an int return (keeping parameters) and re-commit their callers.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.data.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.pcode.HighFunctionDBUtil;
import ghidra.program.model.symbol.*;
import java.util.*;

public class FixFtolTailcalls extends GhidraScript {
    @Override
    public void run() throws Exception {
        Function ftol = getGlobalFunctions("__ftol").get(0);
        Set<Function> fixed = new HashSet<>();
        for (Reference r : getReferencesTo(ftol.getEntryPoint())) {
            Instruction ins = getInstructionAt(r.getFromAddress());
            if (ins == null || !ins.getMnemonicString().equals("JMP")) continue;
            Function f = getFunctionContaining(r.getFromAddress());
            if (f == null || f == ftol) continue;
            if (!(f.getReturnType() instanceof VoidDataType)) continue;
            f.setReturnType(IntegerDataType.dataType, SourceType.USER_DEFINED);
            f.setSignatureSource(SourceType.USER_DEFINED);
            fixed.add(f);
        }
        Set<Function> callers = new HashSet<>();
        for (Function f : fixed) callers.addAll(f.getCallingFunctions(monitor));
        DecompInterface ifc = new DecompInterface();
        ifc.setOptions(new DecompileOptions());
        ifc.openProgram(currentProgram);
        int c = 0;
        for (Function f : callers) {
            if (f.getSignatureSource() == SourceType.USER_DEFINED) continue;
            DecompileResults res = ifc.decompileFunction(f, 30, monitor);
            if (res == null || res.getHighFunction() == null) continue;
            try {
                HighFunctionDBUtil.commitParamsToDatabase(res.getHighFunction(), true,
                        HighFunctionDBUtil.ReturnCommitOption.COMMIT, SourceType.ANALYSIS);
                c++;
            } catch (Exception e) { }
        }
        println("ftol tail calls: fixed " + fixed.size() + " functions, recommitted " + c + " callers");
        for (Function f : fixed) println("  " + f.getName());
    }
}
