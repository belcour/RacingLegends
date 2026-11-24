// Exports decompiled C with explicit bit-reinterpretation markers so it can be recompiled with
// the original semantics (re/out/gpl_rc.c).
//
// Ghidra's C output treats same-size type changes as free: "(float)x" may be INT2FLOAT (numeric)
// or CAST (same bits), and assigning a float to an undefined4 lvalue copies bits. A C compiler
// converts numerically in all these cases. This printer walks the token stream with p-code and
// variable types and wraps every same-size float<->integer reinterpretation:
//   GH_RF(x)  : 4 bytes reinterpreted as float      GH_TB(x) : float bits as uint32
//   GH_RD(x)  : 8 bytes reinterpreted as double     GH_TB8(x): double bits as uint64
// Indirect-call arguments of float class are passed as GH_TB bits (4-byte stack slots).
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.data.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.pcode.*;
import java.io.*;
import java.util.*;

public class ExportDecompC extends GhidraScript {

    static final int C_NONE = 0, C_INT = 1, C_FLOAT = 2;

    static int typeClass(DataType dt) {
        if (dt == null) return C_NONE;
        if (dt instanceof TypeDef) dt = ((TypeDef) dt).getBaseDataType();
        if (dt instanceof AbstractFloatDataType) return C_FLOAT;
        String n = dt.getName().toLowerCase();
        if (n.equals("float") || n.equals("double") || n.equals("float10") || n.equals("longdouble")) return C_FLOAT;
        if (dt instanceof Pointer || dt instanceof AbstractIntegerDataType || dt instanceof Undefined
                || dt instanceof BooleanDataType || dt instanceof ghidra.program.model.data.Enum || dt instanceof DefaultDataType
                || n.startsWith("undefined") || n.equals("char") || n.equals("byte"))
            return C_INT;
        return C_NONE;
    }

    static int vnClass(Varnode v) {
        if (v == null) return C_NONE;
        if (v.isConstant()) return C_NONE; // literals adapt
        HighVariable h = v.getHigh();
        if (h == null) return C_NONE;
        return typeClass(h.getDataType());
    }

    static int opResultClass(PcodeOp op) {
        if (op == null) return C_NONE;
        switch (op.getOpcode()) {
            case PcodeOp.FLOAT_ADD: case PcodeOp.FLOAT_SUB: case PcodeOp.FLOAT_MULT:
            case PcodeOp.FLOAT_DIV: case PcodeOp.FLOAT_NEG: case PcodeOp.FLOAT_ABS:
            case PcodeOp.FLOAT_SQRT: case PcodeOp.FLOAT_INT2FLOAT: case PcodeOp.FLOAT_FLOAT2FLOAT:
            case PcodeOp.FLOAT_CEIL: case PcodeOp.FLOAT_FLOOR: case PcodeOp.FLOAT_ROUND:
                return C_FLOAT;
            case PcodeOp.FLOAT_TRUNC: case PcodeOp.FLOAT_EQUAL: case PcodeOp.FLOAT_NOTEQUAL:
            case PcodeOp.FLOAT_LESS: case PcodeOp.FLOAT_LESSEQUAL: case PcodeOp.FLOAT_NAN:
            case PcodeOp.INT_ADD: case PcodeOp.INT_SUB: case PcodeOp.INT_MULT: case PcodeOp.INT_DIV:
            case PcodeOp.INT_SDIV: case PcodeOp.INT_REM: case PcodeOp.INT_SREM: case PcodeOp.INT_AND:
            case PcodeOp.INT_OR: case PcodeOp.INT_XOR: case PcodeOp.INT_LEFT: case PcodeOp.INT_RIGHT:
            case PcodeOp.INT_SRIGHT: case PcodeOp.INT_NEGATE: case PcodeOp.INT_2COMP:
            case PcodeOp.INT_ZEXT: case PcodeOp.INT_SEXT: case PcodeOp.INT_EQUAL:
            case PcodeOp.INT_NOTEQUAL: case PcodeOp.INT_LESS: case PcodeOp.INT_SLESS:
            case PcodeOp.INT_LESSEQUAL: case PcodeOp.INT_SLESSEQUAL: case PcodeOp.BOOL_AND:
            case PcodeOp.BOOL_OR: case PcodeOp.BOOL_XOR: case PcodeOp.BOOL_NEGATE:
            case PcodeOp.PTRADD: case PcodeOp.PTRSUB: case PcodeOp.POPCOUNT:
                return C_INT;
            default:
                return C_NONE;
        }
    }

    /** Value class of what the C text for varnode v evaluates to (op that defines it, else type). */
    static int exprClass(Varnode v) {
        if (v == null || v.isConstant()) return C_NONE;
        PcodeOp def = v.getDef();
        int c = opResultClass(def);
        if (c != C_NONE) {
            // A defining op is printed inline only if v has no named high variable of its own.
            HighVariable h = v.getHigh();
            if (h == null || h instanceof HighOther || h.getName() == null || h.getName().equals("UNNAMED"))
                return c;
        }
        return vnClass(v);
    }

    // ---- token stream ----------------------------------------------------------------------

    List<ClangNode> toks;
    StringBuilder out;
    Map<Integer, String> before = new HashMap<>(); // insertions before token i
    Map<Integer, String> after = new HashMap<>();  // insertions after token i
    Map<Integer, String> replace = new HashMap<>();

    void ins(Map<Integer, String> m, int i, String s) { m.merge(i, s, (a, b) -> m == before ? b + a : a + b); }

    String text(int i) {
        ClangNode n = toks.get(i);
        return (n instanceof ClangToken) ? ((ClangToken) n).getText() : "";
    }

    boolean empty(int i) { return text(i).trim().isEmpty() && !(toks.get(i) instanceof ClangBreak); }

    int nextTok(int i) { // next non-empty token index after i
        for (int j = i + 1; j < toks.size(); j++) if (!empty(j) && !(toks.get(j) instanceof ClangBreak)) return j;
        return -1;
    }

    int matchClose(int i) { // toks[i] is '(' or '[' ; return matching close
        String o = text(i), c = o.equals("(") ? ")" : "]";
        int d = 0;
        for (int j = i; j < toks.size(); j++) {
            String t = text(j);
            if (t.equals("(") || t.equals("[")) d++;
            else if (t.equals(")") || t.equals("]")) { d--; if (d == 0) return j; }
        }
        return -1;
    }

    /** End index (inclusive) of the unary/postfix expression starting at token i. */
    int exprEnd(int i) {
        String t = text(i);
        int j;
        if (t.equals("(")) {
            int c = matchClose(i);
            int n = nextTok(c);
            // cast: "(" type ")" operand
            if (n >= 0 && i + 1 < toks.size() && isCastAt(i)) return exprEnd(n);
            j = c;
        } else if (t.equals("*") || t.equals("-") || t.equals("!") || t.equals("~") || t.equals("&")) {
            return exprEnd(nextTok(i));
        } else {
            j = i;
        }
        // postfix
        while (true) {
            int n = nextTok(j);
            if (n < 0) return j;
            String nt = text(n);
            if (nt.equals("[") || nt.equals("(")) {
                j = matchClose(n);
            } else if (nt.equals("->") || nt.equals(".")) {
                j = nextTok(n);
            } else return j;
        }
    }

    boolean isCastAt(int i) { // "(" TypeToken [*...] ")"
        if (!text(i).equals("(")) return false;
        int j = nextTok(i);
        if (j < 0 || !(toks.get(j) instanceof ClangTypeToken)) return false;
        int k = nextTok(j);
        while (k >= 0 && text(k).equals("*")) k = nextTok(k);
        return k >= 0 && text(k).equals(")");
    }

    static boolean isConv(PcodeOp o) {
        return o != null && (o.getOpcode() == PcodeOp.FLOAT_INT2FLOAT || o.getOpcode() == PcodeOp.FLOAT_FLOAT2FLOAT);
    }

    /** Is the cast "(float)operand" at token i a numeric conversion (INT2FLOAT) rather than a
     *  reinterpretation? Looks at the operand tokens, then at the operators around the cast:
     *  the op consuming the cast result has an input defined by INT2FLOAT when it is numeric. */
    boolean castIsNumeric(int i, int opStart, int opEnd) {
        for (int j = opStart; j <= opEnd; j++) {
            ClangNode m = toks.get(j);
            if (m instanceof ClangToken && isConv(((ClangToken) m).getPcodeOp())) return true;
        }
        int before = -1;
        for (int j = i - 1; j >= 0; j--) {
            if (!empty(j) && !(toks.get(j) instanceof ClangBreak)) { before = j; break; }
        }
        int after = nextTok(opEnd);
        for (int j : new int[]{after, before}) {
            if (j < 0 || !(toks.get(j) instanceof ClangToken)) continue;
            PcodeOp p = ((ClangToken) toks.get(j)).getPcodeOp();
            if (p == null) continue;
            if (p.getOpcode() == PcodeOp.FLOAT_INT2FLOAT) return true;
            if (p.getOpcode() == PcodeOp.CAST || p.getOpcode() == PcodeOp.COPY) continue;
            for (int k = 0; k < p.getNumInputs(); k++) {
                Varnode v = p.getInput(k);
                PcodeOp d = (v != null) ? v.getDef() : null;
                if (d == null) continue;
                if (d.getOpcode() == PcodeOp.FLOAT_INT2FLOAT) return true;
                // look through one widening (float -> float10)
                if (d.getOpcode() == PcodeOp.FLOAT_FLOAT2FLOAT && d.getInput(0).getDef() != null
                        && d.getInput(0).getDef().getOpcode() == PcodeOp.FLOAT_INT2FLOAT) return true;
            }
        }
        return false;
    }

    /** True if the tokens s..e contain a floating-point operation or a float-typed variable. */
    boolean operandHasFloat(int s, int e) {
        for (int j = s; j <= e; j++) {
            ClangNode m = toks.get(j);
            if (!(m instanceof ClangToken)) continue;
            PcodeOp o = ((ClangToken) m).getPcodeOp();
            if (o != null && opResultClass(o) == C_FLOAT) return true;
            if (m instanceof ClangVariableToken) {
                HighVariable hv = ((ClangVariableToken) m).getHighVariable();
                if (hv != null && typeClass(hv.getDataType()) == C_FLOAT) return true;
            }
            String t = ((ClangToken) m).getText();
            if (m instanceof ClangTypeToken && (t.equals("float") || t.equals("double") || t.equals("float10"))) return true;
        }
        return false;
    }

    void wrap(int s, int e, String macro) {
        ins(before, s, macro + "(");
        ins(after, e, ")");
    }

    String macroFor(int target, int size) {
        if (target == C_FLOAT) return size == 8 ? "GH_RD" : "GH_RF";
        return size == 8 ? "GH_TB8" : "GH_TB";
    }

    void process(HighFunction hf) {
        for (int i = 0; i < toks.size(); i++) {
            ClangNode n = toks.get(i);
            if (!(n instanceof ClangToken)) continue;
            ClangToken t = (ClangToken) n;
            PcodeOp op = t.getPcodeOp();

            // 1. casts to float/double that are not numeric conversions
            if (t.getText().equals("(") && isCastAt(i)) {
                int ty = nextTok(i);
                String tn = text(ty);
                int k = nextTok(ty);
                boolean ptr = text(k).equals("*");
                int close = k;
                while (text(close).equals("*")) close = nextTok(close);
                int opStart = nextTok(close);
                if (opStart < 0) continue;
                int opEnd = exprEnd(opStart);
                if (!ptr && (tn.equals("float") || tn.equals("double"))) {
                    boolean numeric = castIsNumeric(i, opStart, opEnd);
                    if (!numeric) {
                        // drop the cast tokens, wrap the operand
                        for (int j = i; j <= close; j++) replace.put(j, "");
                        wrap(opStart, opEnd, tn.equals("double") ? "GH_RD" : "GH_RF");
                    }
                } else if (ptr && operandHasFloat(opStart, opEnd)) {
                    // float bits reinterpreted as a pointer: keep the cast, pass the bits
                    wrap(opStart, opEnd, "GH_TB");
                } else if (!ptr && (tn.equals("int") || tn.equals("uint") || tn.equals("undefined4")
                        || tn.equals("long") || tn.equals("ulong") || tn.equals("dword"))) {
                    // MSVC converts float->int through __ftol, so an integer cast of a float-valued
                    // operand in Ghidra's C is a bit reinterpretation (unless it is an explicit trunc).
                    boolean trunc = false;
                    for (int j = opStart; j <= opEnd; j++) {
                        PcodeOp o = (toks.get(j) instanceof ClangToken) ? ((ClangToken) toks.get(j)).getPcodeOp() : null;
                        if (o != null && (o.getOpcode() == PcodeOp.FLOAT_TRUNC || o.getOpcode() == PcodeOp.FLOAT_ROUND)) { trunc = true; break; }
                    }
                    if (!trunc && operandHasFloat(opStart, opEnd)) {
                        for (int q = i; q <= close; q++) replace.put(q, "");
                        wrap(opStart, opEnd, "GH_TB");
                    }
                }
                continue;
            }

            // 2. assignments
            if (t instanceof ClangOpToken && t.getText().equals("=") && op != null) {
                int lhsClass = C_NONE, rhsClass = C_NONE, size = 0;
                int opc = op.getOpcode();
                if (opc == PcodeOp.STORE) {
                    Varnode ptrv = op.getInput(1), val = op.getInput(2);
                    DataType pt = (ptrv.getHigh() != null) ? ptrv.getHigh().getDataType() : null;
                    if (pt instanceof Pointer) lhsClass = typeClass(((Pointer) pt).getDataType());
                    rhsClass = exprClass(val);
                    size = val.getSize();
                } else if (op.getOutput() != null) {
                    Varnode outv = op.getOutput();
                    lhsClass = vnClass(outv);
                    size = outv.getSize();
                    if (opc == PcodeOp.COPY || opc == PcodeOp.CAST || opc == PcodeOp.LOAD
                            || opc == PcodeOp.INDIRECT || opc == PcodeOp.MULTIEQUAL) {
                        rhsClass = (opc == PcodeOp.LOAD) ? C_NONE : exprClass(op.getInput(0));
                        if (opc == PcodeOp.LOAD) {
                            Varnode ptrv = op.getInput(1);
                            DataType pt = (ptrv.getHigh() != null) ? ptrv.getHigh().getDataType() : null;
                            if (pt instanceof Pointer) rhsClass = typeClass(((Pointer) pt).getDataType());
                        }
                    } else {
                        rhsClass = opResultClass(op);
                    }
                }
                if (lhsClass != C_NONE && rhsClass != C_NONE && lhsClass != rhsClass && (size == 4 || size == 8)) {
                    int s = nextTok(i);
                    // RHS runs to the ';' (or ',' / ')' in for-headers) at depth 0
                    int d = 0, e = s;
                    for (int j = s; j < toks.size(); j++) {
                        String x = text(j);
                        if (x.equals("(") || x.equals("[")) d++;
                        else if (x.equals(")") || x.equals("]")) { if (d == 0) { e = j - 1; break; } d--; }
                        else if ((x.equals(";") || x.equals(",")) && d == 0) { e = j - 1; break; }
                        e = j;
                    }
                    while (e > s && (empty(e) || toks.get(e) instanceof ClangBreak)) e--;
                    wrap(s, e, macroFor(lhsClass, size));
                }
                continue;
            }

            // 3. call arguments
            if (t instanceof ClangFuncNameToken && op != null
                    && (op.getOpcode() == PcodeOp.CALL || op.getOpcode() == PcodeOp.CALLIND)) {
                int lp = nextTok(i);
                if (lp < 0 || !text(lp).equals("(")) continue;
                fixArgs(op, lp, null);
                continue;
            }
            // GCALL-style indirect call: "(*expr)(" handled where the '(' of args has CALLIND op
            if (t.getText().equals("(") && op != null && op.getOpcode() == PcodeOp.CALLIND && !(toks.get(Math.max(0, i - 1)) instanceof ClangFuncNameToken)) {
                fixArgs(op, i, "ind");
            }

            // 4. return values
            if (t.getText().equals("return") && op != null && op.getOpcode() == PcodeOp.RETURN && op.getNumInputs() > 1) {
                Varnode v = op.getInput(1);
                int rc = typeClass(hf.getFunctionPrototype().getReturnType());
                int vc = exprClass(v);
                if (rc != C_NONE && vc != C_NONE && rc != vc && (v.getSize() == 4 || v.getSize() == 8)) {
                    int s = nextTok(i);
                    int e = s;
                    int d = 0;
                    for (int j = s; j < toks.size(); j++) {
                        String x = text(j);
                        if (x.equals("(")) d++;
                        else if (x.equals(")")) d--;
                        else if (x.equals(";") && d == 0) { e = j - 1; break; }
                        e = j;
                    }
                    wrap(s, e, macroFor(rc, v.getSize()));
                }
            }
        }
    }

    void fixArgs(PcodeOp op, int lp, String kind) {
        int rp = matchClose(lp);
        if (rp < 0) return;
        List<int[]> args = new ArrayList<>();
        int d = 0, s = nextTok(lp);
        if (s < 0 || s >= rp) return;
        for (int j = lp + 1; j < rp; j++) {
            String x = text(j);
            if (x.equals("(") || x.equals("[")) d++;
            else if (x.equals(")") || x.equals("]")) d--;
            else if (x.equals(",") && d == 0) { args.add(new int[]{s, j - 1}); s = nextTok(j); }
        }
        args.add(new int[]{s, rp - 1});
        boolean indirect = op.getOpcode() == PcodeOp.CALLIND;
        Function callee = null;
        if (!indirect) {
            Varnode tgt = op.getInput(0);
            if (tgt.isAddress()) callee = getFunctionAt(tgt.getAddress());
        }
        int ninputs = op.getNumInputs() - 1;
        for (int a = 0; a < args.size() && a < ninputs; a++) {
            Varnode v = op.getInput(a + 1);
            int vc = exprClass(v);
            int e = args.get(a)[1];
            while (e > args.get(a)[0] && (empty(e) || toks.get(e) instanceof ClangBreak)) e--;
            if (indirect) {
                if (vc == C_FLOAT && v.getSize() == 4) wrap(args.get(a)[0], e, "GH_TB");
                continue;
            }
            if (callee == null) continue;
            Parameter p = (a < callee.getParameterCount()) ? callee.getParameter(a) : null;
            if (p == null) continue;
            int pc = typeClass(p.getDataType());
            if (pc != C_NONE && vc != C_NONE && pc != vc && (v.getSize() == 4 || v.getSize() == 8))
                wrap(args.get(a)[0], e, macroFor(pc, v.getSize()));
        }
    }

    String render() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < toks.size(); i++) {
            ClangNode n = toks.get(i);
            if (before.containsKey(i)) sb.append(before.get(i));
            if (n instanceof ClangBreak) {
                sb.append("\n");
                int ind = ((ClangBreak) n).getIndent();
                for (int k = 0; k < ind; k++) sb.append(' ');
            } else if (n instanceof ClangToken) {
                sb.append(replace.containsKey(i) ? replace.get(i) : ((ClangToken) n).getText());
            }
            if (after.containsKey(i)) sb.append(after.get(i));
        }
        return sb.toString();
    }

    @Override
    public void run() throws Exception {
        String outDir = getScriptArgs().length > 0 ? getScriptArgs()[0] : "/tmp/opencode/decomp";
        String only = getScriptArgs().length > 1 ? getScriptArgs()[1] : null;
        Set<String> list = null;
        if (only != null && only.startsWith("@")) {
            list = new HashSet<>();
            for (String l : java.nio.file.Files.readAllLines(java.nio.file.Path.of(only.substring(1))))
                if (!l.trim().isEmpty()) list.add(l.trim());
        }
        DecompInterface ifc = new DecompInterface();
        DecompileOptions opts = new DecompileOptions();
        ifc.setOptions(opts);
        ifc.openProgram(currentProgram);
        String outName = list != null ? "/gpl_rc_part.c" : (only != null ? "/gpl_rc_one.c" : "/gpl_rc.c");
        PrintWriter w = new PrintWriter(new FileWriter(outDir + outName));
        PrintWriter pw = new PrintWriter(new FileWriter(outDir + (list != null ? "/prototypes_part.tsv" : "/prototypes_rc.tsv")));
        int n = 0;
        for (Function f : currentProgram.getFunctionManager().getFunctions(true)) {
            if (monitor.isCancelled()) break;
            if (list != null) { if (!list.contains(f.getEntryPoint().toString())) continue; }
            else if (only != null && !f.getEntryPoint().toString().equals(only)) continue;
            DecompileResults r = ifc.decompileFunction(f, 60, monitor);
            w.printf("%n/* ==== %s @ %s ==== */%n", f.getName(), f.getEntryPoint());
            if (r == null || !r.decompileCompleted()) { w.println("/* decompile failed */"); continue; }
            pw.printf("%s\t%s%n", f.getEntryPoint(), r.getDecompiledFunction().getSignature().replace("\n", " ").replace("\t", " "));
            toks = new ArrayList<>();
            r.getCCodeMarkup().flatten(toks);
            before.clear(); after.clear(); replace.clear();
            try {
                process(r.getHighFunction());
                w.println(render());
            } catch (Exception e) {
                w.println("/* rc printer failed: " + e + " */");
                w.print(r.getDecompiledFunction().getC());
            }
            if (++n % 1000 == 0) println("rc " + n);
        }
        w.close();
        pw.close();
        println("rc done: " + n);
    }
}
