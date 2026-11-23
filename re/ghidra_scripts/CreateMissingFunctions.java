// Creates functions Ghidra's auto-analysis missed: targets of direct calls and code pointers
// stored in data (vtables, callback tables) that are not inside an existing function.
// @category GPL
import ghidra.app.script.GhidraScript;
import ghidra.app.cmd.disassemble.DisassembleCommand;
import ghidra.app.cmd.function.CreateFunctionCmd;
import ghidra.program.model.address.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.mem.*;
import java.util.*;

public class CreateMissingFunctions extends GhidraScript {
    private MemoryBlock text;

    private boolean inText(long v) {
        return v >= text.getStart().getOffset() && v < text.getEnd().getOffset();
    }

    @Override
    public void run() throws Exception {
        Memory mem = currentProgram.getMemory();
        text = mem.getBlock(".text");
        Listing listing = currentProgram.getListing();
        FunctionManager fm = currentProgram.getFunctionManager();
        TreeSet<Long> candidates = new TreeSet<>();

        // Code pointers in data sections.
        for (MemoryBlock b : mem.getBlocks()) {
            if (b == text || !b.isInitialized()) continue;
            Address a = b.getStart();
            long end = b.getEnd().getOffset();
            for (long off = a.getOffset(); off + 4 <= end; off += 4) {
                int v = mem.getInt(toAddr(off));
                long uv = v & 0xffffffffL;
                if (inText(uv)) candidates.add(uv);
            }
        }
        // Direct call targets (E8 rel32) anywhere in .text.
        byte[] code = new byte[(int) text.getSize()];
        mem.getBytes(text.getStart(), code);
        long base = text.getStart().getOffset();
        for (int i = 0; i + 5 <= code.length; i++) {
            if ((code[i] & 0xff) != 0xe8) continue;
            int rel = (code[i + 1] & 0xff) | (code[i + 2] & 0xff) << 8 | (code[i + 3] & 0xff) << 16 | (code[i + 4] << 24);
            long t = base + i + 5 + rel;
            if (inText(t)) candidates.add(t);
        }

        int created = 0;
        for (long c : candidates) {
            if (monitor.isCancelled()) break;
            Address addr = toAddr(c);
            if (fm.getFunctionContaining(addr) != null) continue;
            // Only accept plausible entry points: preceded by padding or a return.
            byte prev = mem.getByte(addr.subtract(1));
            int p = prev & 0xff;
            if (p != 0x90 && p != 0xcc && p != 0xc3 && p != 0x00) {
                byte p3 = mem.getByte(addr.subtract(3));
                if ((p3 & 0xff) != 0xc2) continue; /* ret imm16 */
            }
            if (listing.getInstructionAt(addr) == null) {
                DisassembleCommand dc = new DisassembleCommand(addr, null, true);
                if (!dc.applyTo(currentProgram, monitor)) continue;
            }
            CreateFunctionCmd cf = new CreateFunctionCmd(addr);
            if (cf.applyTo(currentProgram, monitor)) created++;
        }
        println("created " + created + " functions from " + candidates.size() + " candidates");
    }
}
