// Debug: dump the C token tree of one function with p-code op names.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.listing.*;
public class DumpTokens extends GhidraScript {
    void dump(ClangNode n, int d, StringBuilder sb) {
        String op = "";
        if (n instanceof ClangToken && ((ClangToken) n).getPcodeOp() != null) op = ((ClangToken) n).getPcodeOp().getMnemonic();
        String txt = (n instanceof ClangToken) ? ((ClangToken) n).getText() : "";
        sb.append("  ".repeat(d)).append(n.getClass().getSimpleName()).append(" '").append(txt).append("' ").append(op).append("\n");
        if (n instanceof ClangTokenGroup) for (int i = 0; i < n.numChildren(); i++) dump(n.Child(i), d + 1, sb);
    }
    public void run() throws Exception {
        Function f = getFunctionAt(toAddr(getScriptArgs()[0]));
        DecompInterface ifc = new DecompInterface(); ifc.setOptions(new DecompileOptions()); ifc.openProgram(currentProgram);
        DecompileResults r = ifc.decompileFunction(f, 60, monitor);
        StringBuilder sb = new StringBuilder(); dump(r.getCCodeMarkup(), 0, sb);
        java.nio.file.Files.writeString(java.nio.file.Path.of("/tmp/opencode/tokens.txt"), sb.toString());
    }
}
