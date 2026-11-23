// Exports the call graph (calls.tsv) and global data references (datarefs.tsv).
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.program.model.listing.*;
import ghidra.program.model.symbol.*;
import ghidra.program.model.address.*;
import java.io.*;
import java.util.*;

public class ExportGraph extends GhidraScript {
    @Override
    public void run() throws Exception {
        String outDir = getScriptArgs().length > 0 ? getScriptArgs()[0] : "/tmp/opencode/decomp";
        PrintWriter calls = new PrintWriter(new FileWriter(outDir + "/calls.tsv"));
        PrintWriter drefs = new PrintWriter(new FileWriter(outDir + "/datarefs.tsv"));
        FunctionManager fm = currentProgram.getFunctionManager();
        ReferenceManager rm = currentProgram.getReferenceManager();
        for (Function f : fm.getFunctions(true)) {
            Set<String> seen = new HashSet<>();
            for (Function c : f.getCalledFunctions(monitor)) {
                calls.printf("%s\t%s\t%s\t%s%n", f.getEntryPoint(), f.getName(), c.getEntryPoint(), c.getName());
            }
            AddressIterator ai = rm.getReferenceSourceIterator(f.getBody(), true);
            while (ai.hasNext()) {
                Address from = ai.next();
                for (Reference r : rm.getReferencesFrom(from)) {
                    if (!r.getReferenceType().isData()) continue;
                    Address to = r.getToAddress();
                    if (!to.isMemoryAddress()) continue;
                    String k = to.toString() + (r.getReferenceType().isWrite() ? "W" : "R");
                    if (seen.add(k))
                        drefs.printf("%s\t%s\t%s\t%s%n", f.getEntryPoint(), f.getName(), to,
                                r.getReferenceType().isWrite() ? "W" : "R");
                }
            }
        }
        calls.close();
        drefs.close();
        println("graph exported");
    }
}
