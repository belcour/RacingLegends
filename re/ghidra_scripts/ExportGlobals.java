// Exports defined data (address, size, data type, symbol) for the global-memory header.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.program.model.listing.*;
import ghidra.program.model.symbol.*;
import java.io.*;

public class ExportGlobals extends GhidraScript {
    @Override
    public void run() throws Exception {
        String outDir = getScriptArgs().length > 0 ? getScriptArgs()[0] : "/tmp/opencode/decomp";
        PrintWriter w = new PrintWriter(new FileWriter(outDir + "/globals.tsv"));
        DataIterator it = currentProgram.getListing().getDefinedData(true);
        while (it.hasNext()) {
            Data d = it.next();
            Symbol s = currentProgram.getSymbolTable().getPrimarySymbol(d.getAddress());
            w.printf("%s\t%d\t%s\t%s%n", d.getAddress(), d.getLength(), d.getDataType().getName(),
                    s == null ? "" : s.getName());
        }
        w.close();
        println("globals exported");
    }
}
