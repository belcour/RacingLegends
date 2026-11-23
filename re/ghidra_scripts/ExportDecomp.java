// Exports decompiled C for every function, plus a function index and string xrefs.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.symbol.*;
import ghidra.program.model.address.*;
import ghidra.program.model.data.*;
import java.io.*;

public class ExportDecomp extends GhidraScript {
    @Override
    public void run() throws Exception {
        String outDir = getScriptArgs().length > 0 ? getScriptArgs()[0] : "/tmp/opencode/decomp";
        new File(outDir).mkdirs();
        DecompInterface ifc = new DecompInterface();
        DecompileOptions opts = new DecompileOptions();
        ifc.setOptions(opts);
        ifc.openProgram(currentProgram);

        PrintWriter all = new PrintWriter(new FileWriter(outDir + "/gpl_all.c"));
        PrintWriter idx = new PrintWriter(new FileWriter(outDir + "/functions.tsv"));
        FunctionIterator it = currentProgram.getFunctionManager().getFunctions(true);
        int n = 0;
        while (it.hasNext() && !monitor.isCancelled()) {
            Function f = it.next();
            idx.printf("%s\t%s\t%d\t%s%n", f.getEntryPoint(), f.getName(),
                    f.getBody().getNumAddresses(), f.getCallingConventionName());
            DecompileResults r = ifc.decompileFunction(f, 60, monitor);
            all.printf("%n/* ==== %s @ %s ==== */%n", f.getName(), f.getEntryPoint());
            if (r != null && r.decompileCompleted()) {
                all.print(r.getDecompiledFunction().getC());
            } else {
                all.println("/* decompile failed */");
            }
            if (++n % 500 == 0) println("decompiled " + n);
        }
        all.close();
        idx.close();

        PrintWriter sx = new PrintWriter(new FileWriter(outDir + "/strings_xrefs.tsv"));
        DataIterator di = currentProgram.getListing().getDefinedData(true);
        ReferenceManager rm = currentProgram.getReferenceManager();
        FunctionManager fm = currentProgram.getFunctionManager();
        while (di.hasNext()) {
            Data d = di.next();
            if (!(d.getValue() instanceof String)) continue;
            String s = ((String) d.getValue()).replace("\t", "\\t").replace("\n", "\\n").replace("\r", "\\r");
            for (Reference ref : rm.getReferencesTo(d.getAddress())) {
                Function f = fm.getFunctionContaining(ref.getFromAddress());
                sx.printf("%s\t%s\t%s\t%s%n", d.getAddress(), ref.getFromAddress(),
                        f == null ? "-" : f.getName(), s);
            }
        }
        sx.close();
        println("done: " + n + " functions");
    }
}
