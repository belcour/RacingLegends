// Removes the functions at the addresses listed in a file (undoes bad function splits).
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.program.model.listing.Function;
import java.nio.file.*;
import ghidra.app.cmd.function.CreateFunctionCmd;
import ghidra.program.model.address.*;
public class RemoveFunctionsAt extends GhidraScript {
    public void run() throws Exception {
        int n = 0;
        for (String l : Files.readAllLines(Path.of(getScriptArgs()[0]))) {
            l = l.trim();
            if (l.isEmpty()) continue;
            Function f = getFunctionAt(toAddr(l));
            if (f != null) { removeFunction(f); n++; }
            // regrow the function this label belongs to
            Address a = toAddr(l);
            for (int back = 1; back < 0x2000; back++) {
                Function g = getFunctionContaining(a.subtract(back));
                if (g != null) { CreateFunctionCmd.fixupFunctionBody(currentProgram, g, monitor); break; }
            }
        }
        println("removed " + n + " functions");
    }
}
