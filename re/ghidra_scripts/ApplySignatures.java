// Applies hand-written prototypes from re/signatures.txt ("address<TAB>C prototype" per line)
// and re-commits the prototypes of the callers so call sites pick up the change.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.cmd.function.ApplyFunctionSignatureCmd;
import ghidra.app.decompiler.*;
import ghidra.app.util.parser.FunctionSignatureParser;
import ghidra.program.model.data.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.pcode.HighFunctionDBUtil;
import ghidra.program.model.symbol.SourceType;
import java.nio.file.*;
import java.util.*;

public class ApplySignatures extends GhidraScript {
    /** x87 code returns floating values in ST0; make the return storage say so. */
    void fixFloatReturn(Function f) throws Exception {
        DataType rt = f.getReturnType();
        if (rt instanceof Pointer && f.getParameterCount() > 0 && f.getParameter(0).isAutoParameter()) {
            // hidden return-storage pointer: rebuild from the declared type in the file instead
        }
        String n = rt.getName();
        boolean isFloat = rt instanceof AbstractFloatDataType || n.equals("float10");
        java.util.List<Variable> ps = new java.util.ArrayList<>();
        int stackOff = 4;
        for (Parameter p : f.getParameters()) {
            if (p.isAutoParameter()) continue;
            ps.add(new ParameterImpl(p.getName(), p.getDataType(),
                    new VariableStorage(currentProgram, stackOff, p.getDataType().getLength()), currentProgram));
            stackOff += Math.max(4, (p.getDataType().getLength() + 3) & ~3);
        }
        if (!isFloat && !(rt instanceof Pointer && ((Pointer) rt).getDataType().getName().equals("float10")))
            return;
        DataType frt = isFloat ? rt : ((Pointer) rt).getDataType();
        ReturnParameterImpl ret = new ReturnParameterImpl(frt,
                new VariableStorage(currentProgram, currentProgram.getRegister("ST0")), currentProgram);
        f.updateFunction("__cdecl", ret, ps, Function.FunctionUpdateType.CUSTOM_STORAGE, true, SourceType.USER_DEFINED);
    }

    @Override
    public void run() throws Exception {
        String file = getScriptArgs()[0];
        FunctionSignatureParser parser = new FunctionSignatureParser(currentProgram.getDataTypeManager(), null);
        Set<Function> callers = new HashSet<>();
        int n = 0;
        for (String line : Files.readAllLines(Path.of(file))) {
            line = line.trim();
            if (line.isEmpty() || line.startsWith("#")) continue;
            String[] p = line.split("\t", 2);
            Function f = getFunctionAt(toAddr(p[0]));
            if (f == null) { println("no function at " + p[0]); continue; }
            String proto = p[1].replaceAll("\\bFUN_[0-9a-f]{8}\\b", f.getName()).replaceAll(";\\s*$", "");
            String conv = null;
            java.util.regex.Matcher cm = java.util.regex.Pattern.compile("\\b(__thiscall|__cdecl|__stdcall|__fastcall)\\b").matcher(proto);
            if (cm.find()) {
                conv = cm.group(1);
                proto = proto.replace(conv, "").replaceAll("\\s+", " ");
                if (conv.equals("__thiscall"))  // 'this' is implicit for __thiscall
                    proto = proto.replaceFirst("\\(\\s*void\\s*\\*\\s*this\\s*,?\\s*", "(");
            }
            FunctionDefinitionDataType sig = parser.parse(f.getSignature(), proto);
            ApplyFunctionSignatureCmd cmd = new ApplyFunctionSignatureCmd(f.getEntryPoint(), sig, SourceType.USER_DEFINED);
            if (!cmd.applyTo(currentProgram, monitor)) { println("failed " + p[0] + ": " + cmd.getStatusMsg()); continue; }
            if (conv != null) f.setCallingConvention(conv);
            fixFloatReturn(f);
            callers.addAll(f.getCallingFunctions(monitor));
            n++;
        }
        DecompInterface ifc = new DecompInterface();
        ifc.setOptions(new DecompileOptions());
        ifc.openProgram(currentProgram);
        int c = 0;
        for (Function f : callers) {
            if (f.getSignatureSource() == SourceType.USER_DEFINED) continue;
            DecompileResults r = ifc.decompileFunction(f, 30, monitor);
            if (r == null || r.getHighFunction() == null) continue;
            try {
                HighFunctionDBUtil.commitParamsToDatabase(r.getHighFunction(), true,
                        HighFunctionDBUtil.ReturnCommitOption.COMMIT, SourceType.ANALYSIS);
                c++;
            } catch (Exception e) { }
        }
        println("applied " + n + " signatures, recommitted " + c + " callers");
    }
}
