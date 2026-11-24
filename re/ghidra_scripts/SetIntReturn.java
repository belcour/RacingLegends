// Give the listed functions an int return type (keeping their parameters): functions that end
// with "call X; ret" and pass X's EAX result through, but are typed void because no direct
// caller reads it (virtual methods). Argument: file with one hex address per line.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.program.model.data.IntegerDataType;
import ghidra.program.model.listing.Function;
import ghidra.program.model.symbol.SourceType;
import java.nio.file.*;

public class SetIntReturn extends GhidraScript {
    @Override
    public void run() throws Exception {
        int n = 0;
        for (String line : Files.readAllLines(Paths.get(getScriptArgs()[0]))) {
            line = line.split("#")[0].trim();
            if (line.isEmpty()) continue;
            Function f = getFunctionAt(toAddr(Long.parseLong(line, 16)));
            if (f == null) { println("no function at " + line); continue; }
            f.setReturnType(IntegerDataType.dataType, SourceType.USER_DEFINED);
            n++;
        }
        println("set int return on " + n + " functions");
    }
}
