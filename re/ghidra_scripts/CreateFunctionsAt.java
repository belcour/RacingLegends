// Creates functions at the addresses listed in a file (one hex address per line), e.g. code
// labels that translated code uses as callbacks.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.cmd.disassemble.DisassembleCommand;
import ghidra.app.cmd.function.CreateFunctionCmd;
import ghidra.program.model.address.Address;
import java.nio.file.*;

public class CreateFunctionsAt extends GhidraScript {
    @Override
    public void run() throws Exception {
        int n = 0;
        for (String l : Files.readAllLines(Path.of(getScriptArgs()[0]))) {
            l = l.trim();
            if (l.isEmpty()) continue;
            Address a = toAddr(l);
            if (getFunctionAt(a) != null) continue;
            if (getInstructionAt(a) == null) new DisassembleCommand(a, null, true).applyTo(currentProgram, monitor);
            if (new CreateFunctionCmd(a).applyTo(currentProgram, monitor)) n++;
        }
        println("created " + n + " functions");
    }
}
