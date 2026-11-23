// Gives MSVC x87 runtime helpers their real register-based signatures, then re-commits the
// prototypes of their callers so the argument appears at call sites.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.data.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.listing.Function.FunctionUpdateType;
import ghidra.program.model.lang.Register;
import ghidra.program.model.pcode.HighFunctionDBUtil;
import ghidra.program.model.symbol.SourceType;
import java.util.*;

public class FixCrtSignatures extends GhidraScript {
    private Function fixFloatToInt(String name) throws Exception {
        List<Function> fs = getGlobalFunctions(name);
        if (fs.isEmpty()) { println("not found: " + name); return null; }
        Function f = fs.get(0);
        Register st0 = currentProgram.getRegister("ST0");
        Register eax = currentProgram.getRegister("EAX");
        Register edx = currentProgram.getRegister("EDX");
        ParameterImpl p = new ParameterImpl("x", Float10DataType.dataType,
                new VariableStorage(currentProgram, st0), currentProgram);
        ReturnParameterImpl ret = new ReturnParameterImpl(LongLongDataType.dataType,
                new VariableStorage(currentProgram, edx, eax), currentProgram);
        f.updateFunction("__cdecl", ret, Arrays.asList((Variable) p),
                FunctionUpdateType.CUSTOM_STORAGE, true, SourceType.USER_DEFINED);
        println("fixed " + name);
        return f;
    }

    @Override
    public void run() throws Exception {
        Function ftol = fixFloatToInt("__ftol");
        if (ftol == null) return;
        Set<Function> callers = ftol.getCallingFunctions(monitor);
        DecompInterface ifc = new DecompInterface();
        ifc.setOptions(new DecompileOptions());
        ifc.openProgram(currentProgram);
        int n = 0;
        for (Function f : callers) {
            if (f.getSignatureSource() == SourceType.USER_DEFINED) continue;
            DecompileResults r = ifc.decompileFunction(f, 30, monitor);
            if (r == null || r.getHighFunction() == null) continue;
            try {
                HighFunctionDBUtil.commitParamsToDatabase(r.getHighFunction(), true,
                        HighFunctionDBUtil.ReturnCommitOption.COMMIT, SourceType.ANALYSIS);
                n++;
            } catch (Exception e) { }
        }
        println("recommitted " + n + " callers of __ftol");
    }
}
