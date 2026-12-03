// -*- mode: C++; c-file-style: "cc-mode" -*-
//*************************************************************************
// DESCRIPTION: Verilator: Emit structural (primitive-netlist) Verilog
//
// Port of the System-Verilog-suite "structural" backend
// (sv_parse.ml -> sv_transform.ml -> sv_tran_struct.ml -> sv_gen.ml and
// the sv_gen_xilinx_rtl.ml relabeling pass) onto Verilator's own AST.
//
// Before any module, interfaces are lowered to plain signals and ports
// (StructIfaceLower).  Then, per module, in this order:
//
//   1. Declaration pass.  Every AstVar becomes a port / localparam / wire
//      declaration.  Indexed generate scopes ("blk[3]") prefix the names
//      they declare, exactly like sv_parse.qualify_genblock.  Unpacked
//      arrays above the 128-bit threshold are memory candidates
//      (sv_memory.detect_memories); smaller ones are split into one
//      register per element.
//   2. Lowering pass.  Continuous assigns and always blocks are lowered
//      by symbolic execution: every expression node becomes a primitive
//      cell (adder, bitwise_and, mux2, ...) driving a fresh wire_N, and a
//      per-block environment tracks blocking (=) and non-blocking (<=)
//      values so that if/case become mux2 trees (sv_tran_struct
//      structural_if_as_mux / structural_case) and loops are unrolled
//      with constant-folded induction variables (sv_transform
//      unroll_for_loop).  Function and task calls are inlined
//      (sv_transform inline_function / inline_task).  An always block is
//      classified purely from its sensitivity list and the body's
//      top-level if/else-if reset chain (sv_tran_struct
//      classify_always_block); each register becomes a dff_en / dffn_en
//      cell, with `if (en) q <= d` folded onto the EN pin.
//   3. Memory primitives.  Memory candidates with recorded read/write
//      ports become memory_sp / memory_1w2r / memory_2w2r instances.
//   4. Dead-cell elimination (sv_tran_struct.module_dce): primitive cells
//      and assigns whose outputs nobody consumes are dropped to a fixed
//      point, then orphaned wire declarations.
//   5. Optional Vivado RTL_* relabeling (sv_gen_xilinx_rtl).
//   6. Text emission (sv_gen.generate_sv for a Netlist of structural
//      modules).
//
// Everything is streamed one module at a time with O(module) scratch
// state, which is the point of the exercise: the old path dumped the full
// --json-only tree to disk (hundreds of MB for a core) and then rebuilt
// it twice in OCaml (Yojson tree + sv_ast + the transformed copy).
//
//*************************************************************************
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of either the GNU Lesser General Public License Version 3
// or the Perl Artistic License Version 2.0.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: LGPL-3.0-only OR Artistic-2.0
//
//*************************************************************************

#include "V3PchAstNoMT.h"  // VL_MT_DISABLED_CODE_UNIT

#include "V3EmitStruct.h"

#include "V3Global.h"
#include "V3Os.h"

#include <algorithm>
#include <bitset>
#include <deque>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// The greatest common divisor, not std::gcd: that is C++17's, and some of the compilers the
// synthesis backend is built with (macOS CI) compile the C++14 dialect
static long long gcdLL(long long a, long long b) {
    if (a < 0) a = -a;
    if (b < 0) b = -b;
    while (b) {
        const long long t = a % b;
        a = b;
        b = t;
    }
    return a;
}

// Verilator after 5.050 splits VL_RESTORER (trivially copyable only) from
// VL_RESTORER_COPY; the same source builds against both
#ifndef VL_RESTORER_COPY
#define VL_RESTORER_COPY(var) VL_RESTORER(var)
#endif

VL_DEFINE_DEBUG_FUNCTIONS;

namespace {

//######################################################################
// Small value types

// A lowered expression: a piece of Verilog text (an identifier, a literal,
// or a bit/part select on an identifier) plus what we know about it.
struct SExpr final {
    std::string text;  // Verilog expression text
    int width = 1;  // bit width
    bool isIdent = false;  // plain identifier (wire or variable name)
    bool isConst = false;  // literal
    bool hasVal = false;  // constant value known (width <= 64, no X/Z)
    uint64_t val = 0;  // value when hasVal (masked to width)
    bool isSigned = false;
    std::vector<std::string> refs;  // identifiers read by this expression
};

struct SPin final {
    std::string name;
    std::string expr;
};

// One emitted module item: a primitive cell, a user-module instance, an
// assign, or a comment line.
struct SItem final {
    enum Kind : uint8_t { CELL, USERCELL, ASSIGN, COMMENT };
    Kind kind = CELL;
    std::string prim;  // primitive / module name
    std::string inst;  // instance name
    std::vector<std::pair<std::string, std::string>> params;
    std::vector<SPin> pins;
    std::string lhs;  // ASSIGN
    std::string rhs;  // ASSIGN
    std::vector<std::string> reads;  // identifiers consumed
    std::vector<std::string> writes;  // identifiers driven (root names)
    bool keep = false;  // never removed by DCE (memories, user cells)
    std::string text;  // COMMENT
};

struct SDecl final {
    std::string name;
    int width = 1;
    bool isSigned = false;
    std::string unpacked;  // " [0:3]" for array-typed nets kept as arrays
    VDirection dir;  // NONE for internal
    bool isParam = false;
    std::string paramValue;
};

// A lowered assignment target
struct SLVal final {
    bool ok = false;
    std::string key;  // environment key ("x", "x[4+:4]", "mem__3")
    std::string text;  // Verilog lvalue text
    int width = 1;
    std::vector<std::string> refs;  // identifiers read by the lvalue (indexes)
    // Memory element write (big memory)
    const AstVar* memVarp = nullptr;
    SExpr idx;
    int memLo = 0, memW = 0;  // memVarp: bits [memLo +: memW] of the element (memW 0: all of it)
    bool memDynamic = false;  // small array with dynamic index
    const AstVar* memSmallVarp = nullptr;
    std::vector<SExpr> dimIdx;  // memDynamic, several dimensions: the indexes, outermost first
    bool sliceDynamic = false;  // vector[idx +: w] with a non-constant idx
    std::string baseKey;  // sliceDynamic: the vector's key
    int baseWidth = 0;  // sliceDynamic: the vector's width
    int baseOff = 0;  // sliceDynamic: where in baseKey's variable those bits start
    long long slotMin = 0, slotMax = -1;  // sliceDynamic: the values idx can take
    long long slotStep = 1;  // sliceDynamic: idx is a multiple of this
    // sliceDynamic, when the places are listed: where the index puts the slice for each value
    // of idx (then the low bits of the index's variable that decide it), -1: outside the vector
    std::vector<long long> places;
};

// Memory candidate (sv_memory.memory_info)
struct SMem final {
    std::string name;
    int depth = 0;
    int dataWidth = 0;
    int addrWidth = 0;
    int lo = 0;  // lowest declared index
    bool asRegs = false;  // below threshold: one register per element
    bool isPort = false;  // asRegs: a port array, its elements x[k] of the declared array
    std::vector<std::string> regNames;  // asRegs: element wire names
    std::vector<SExpr> readIdx;  // primitive: read ports (dedup by index text)
    struct Write final {
        SExpr idx, data, en, clk;
        int lo = 0, width = 0;  // writes bits [lo +: width] of the word (width 0: all of it)
        // the if-conditions it is under, outermost first: (condition, in the else branch)
        std::vector<std::pair<std::string, bool>> path;
    };
    std::vector<Write> writes;  // primitive: write ports
    bool anyWrite = false;
    std::string initFile;  // $readmemh file from an initial block
    std::vector<uint64_t> initWords;  // `initial mem[i] = CONST;` image
    bool hasInitWords = false;
    SExpr clk;  // clock of the block(s) accessing it
    struct SyncRead final {  // read port absorbed into a BRAM output register
        bool used = false;
        SExpr en;
        std::string q;
        std::vector<std::string> qRefs;
        SExpr clk;
        // the if-conditions its enable is under, outermost first: (condition, in the else branch)
        std::vector<std::pair<std::string, bool>> path;
    };
    std::vector<SyncRead> sync;
};
// A register whose D came straight from a memory read port: kept aside so it
// can be re-emitted if the memory cannot be made synchronous after all.
struct SDeferredDff final {
    std::string q;
    std::vector<std::string> qRefs;
    SExpr d, en, clk;
    int width;
    bool negedge;
};

// Per-block symbolic-execution environment (sv_transform SSA + the
// sv_tran_struct block_substitutions map, generalised).
struct Env final {
    std::map<std::string, SExpr> cur;  // key -> value visible to later reads
    std::map<std::string, SExpr> next;  // key -> value driven at block end
    std::vector<std::string> order;  // insertion order of `next` keys
    bool halted = false;  // a JumpGo ended this path
    const AstJumpBlock* haltTarget = nullptr;
    struct Pending final {
        SExpr cond;  // condition under which this snapshot applies
        const AstJumpBlock* target;
        std::shared_ptr<Env> env;
    };
    std::vector<Pending> pending;  // halted alternative paths still to fold

    void setNext(const std::string& key, const SExpr& v) {
        if (!next.count(key)) order.push_back(key);
        next[key] = v;
    }
    // Drop `base`'s slices (keys "base[...") from `next`, and from `order`
    // with them: code walking `order` may look each key up in `next`
    void eraseNextSlices(const std::string& base) {
        const std::string pfx = base + "[";
        bool any = false;
        for (auto it = next.lower_bound(pfx);
             it != next.end() && it->first.compare(0, pfx.size(), pfx) == 0;) {
            it = next.erase(it);
            any = true;
        }
        if (any)
            order.erase(std::remove_if(order.begin(), order.end(),
                                       [&](const std::string& k) {
                                           return k.compare(0, pfx.size(), pfx) == 0;
                                       }),
                        order.end());
    }
};

std::string sanitizeName(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (const char c : s) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '$') {
            out += c;
        } else {
            out += '_';
        }
    }
    if (out.empty()) out = "_";
    if (std::isdigit(static_cast<unsigned char>(out[0]))) out = "_" + out;
    return out;
}

uint64_t maskTo(uint64_t v, int width) {
    if (width >= 64) return v;
    if (width <= 0) return 0;
    return v & ((1ULL << width) - 1ULL);
}

int64_t signExt(uint64_t v, int width) {
    if (width >= 64 || width <= 0) return static_cast<int64_t>(v);
    const uint64_t sign = 1ULL << (width - 1);
    if (v & sign) return static_cast<int64_t>(v | ~((sign << 1) - 1ULL));
    return static_cast<int64_t>(v);
}

std::string constText(uint64_t v, int width) {
    if (width == 1) return v ? "1'b1" : "1'b0";
    std::ostringstream os;
    os << width << "'h" << std::hex << maskTo(v, width);
    return os.str();
}

//######################################################################
// Per-module lowering

class StructModule final {
    // STATE
    AstNodeModule* const m_modp;
    const bool m_xilinx;  // --struct-only-xilinx-rtl: Vivado RTL_* cell names
    const bool m_wideMem;  // --struct-only-wide-packed-mem: wide packed vectors are memories
    const bool m_report;  // --struct-only-report: print the inferred-register table
    std::vector<SDecl> m_decls;  // declared vars/ports/params (source order)
    std::vector<SDecl> m_wires;  // generated wires
    // a deque: a cell under construction keeps its reference while its inputs add more items
    std::deque<SItem> m_items;
    std::vector<std::string> m_warnings;  // warnings collected while lowering, printed at the end
    std::unordered_map<std::string, int> m_widths;  // identifier -> width
    std::unordered_map<const AstVar*, std::string> m_varName;
    std::unordered_map<const AstVar*, SMem> m_mems;
    std::unordered_set<const AstVar*> m_declared;
    std::unordered_set<std::string> m_declNames;  // identifiers declared so far, for unique naming
    std::unordered_map<const AstVar*, SExpr> m_bind;  // function formals -> value
    std::unordered_map<const AstVar*, std::vector<SExpr>> m_arrBind;  // array formals -> elements
    std::unordered_map<const AstVar*, SLVal> m_alias;  // task output formals -> lvalue
    std::unordered_map<const AstVar*, std::string> m_localKey;  // inlined locals
    int m_counter = 0;  // numbering of generated wires
    int m_inlineDepth = 0;  // nesting depth of the inlined calls being lowered
    int m_callSeq = 0;  // numbering of inlined calls, for unique local names
    int m_alwaysSeq = 0;  // numbering of always blocks
    int m_sharedOps = 0;  // operators merged by shareOperators()
    std::string m_genPrefix;  // name prefix of the generate scope being lowered
    // mux bookkeeping for enable / reset-value folding
    struct MuxInfo final {
        SExpr sel, in0, in1;
    };
    std::unordered_map<std::string, MuxInfo> m_muxes;
    std::unordered_map<std::string, std::vector<SExpr>> m_concats;  // wire -> its parts, MSB first
    // Operator cells already built, by primitive, width and operand text:
    // nets are single-assignment, so the same key is the same value
    std::unordered_map<std::string, SExpr> m_opCache;
    std::unordered_map<std::string, std::pair<const AstVar*, size_t>>
        m_readPorts;  // rdata ident -> (mem, port)
    std::vector<SDeferredDff> m_deferred;
    // Procedural context
    bool m_seq = false;
    bool m_latch = false;
    bool m_comb = false;  // combinational always block: always_comb or always @*
    bool m_alwaysComb = false;  // ... written as always_comb, which must not need a latch
    const AstAlways* m_alwaysp = nullptr;  // block being lowered
    std::unordered_set<std::string> m_localKeys;  // keys of inlined function locals
    std::unordered_set<std::string> m_loopIdxKeys;  // keys of this block's for loop indices
    std::unordered_set<std::string>
        m_procLocalNames;  // variables declared inside procedural blocks
    std::unordered_set<std::string> m_portElems;  // names of the elements of port arrays (arr[3])
    SExpr m_clk;
    bool m_negedge = false;
    bool m_hasRst = false;
    bool m_rstAsync = false;
    SExpr m_rst;  // lowered reset predicate (active-high)
    SExpr m_rstRaw;  // the predicate as written, before the negation below
    bool m_rstNegated = false;  // reset is the ELSE of m_rstRaw (`if (rst_n) ... else <reset>`)
    const AstVar* m_rstVarp = nullptr;
    AstNodeExpr* m_rstCondp = nullptr;
    std::vector<std::pair<SExpr, bool>> m_pathCond;  // (cond, negated)
    std::vector<const AstJumpBlock*> m_jumpStack;
    std::vector<std::pair<std::string, int>> m_regsInBlock;
    // bits each variable is assigned in the current block, as (lo, width)
    std::map<std::string, std::vector<std::pair<int, int>>> m_blockWrites;

    static constexpr int MEMORY_THRESHOLD_BITS = 128;  // sv_memory.memory_threshold
    // Arrays above the threshold but with more than one write port become
    // registers up to this size; larger ones stay memories
    static constexpr int REGISTER_ARRAY_MAX_BITS = 4096;
    // The write ports unpacked array varp will have: assignments whose target is an
    // element (or a bit range of one) of it, outside initial blocks, with the
    // two branches of one if counted once.  One inside a loop writes as many
    // elements as the array has in a single cycle (a reset clearing a register
    // file), which no memory port does, so it counts as that many.
    // Whether an element (or a bit range of one) of varp is connected to an
    // output or inout port of an instance.  Such an array is written by the
    // instance, which no memory primitive can model: it stays one signal per
    // element whatever its size.
    bool drivenByInstance(const AstVar* varp) const {
        bool found = false;
        m_modp->foreach([&](const AstPin* pinp) {
            if (found || !pinp->modVarp() || !pinp->exprp()) return;
            if (!pinp->modVarp()->direction().isWritable()) return;
            pinp->exprp()->foreach([&](const AstNodeVarRef* rp) {
                if (rp->varp() == varp) found = true;
            });
        });
        return found;
    }
    // The node's parent in the tree.  backp() alone is also the previous sibling, so walking
    // it would pass through every earlier statement of the module.
    static const AstNode* parentOf(const AstNode* np) {
        while (np->backp() && np->backp()->nextp() == np) np = np->backp();
        return np->backp();
    }
    // A block RAM is written on a clock edge and read a word at a time, so an array written
    // by a continuous assign or a combinational block, or used whole outside an initial
    // block, is a bus of wires or registers whatever its size.
    bool arrayCannotBeRam(const AstVar* varp) const {
        const auto inInitial = [](const AstNode* np) {
            for (const AstNode* up = parentOf(np); up && !VN_IS(up, NodeModule);
                 up = parentOf(up)) {
                if (VN_IS(up, Initial) || VN_IS(up, InitialStatic) || VN_IS(up, InitialAutomatic))
                    return true;
            }
            return false;
        };
        bool found = false;
        m_modp->foreach([&](const AstNodeVarRef* rp) {
            if (found || rp->varp() != varp || inInitial(rp)) return;
            const AstNode* top = rp;
            while (const AstArraySel* const sp = VN_CAST(top->backp(), ArraySel)) {
                if (sp->fromp() != top) break;
                top = sp;
            }
            if (top != rp && !VN_IS(top->dtypep()->skipRefp(), UnpackArrayDType)) return;
            if (!VN_IS(top->backp(), NodeReadWriteMem)) found = true;
        });
        m_modp->foreach([&](const AstNodeAssign* ap) {
            if (found) return;
            const AstNode* lhs = ap->lhsp();
            while (VN_IS(lhs, ArraySel) || VN_IS(lhs, Sel)) {
                lhs = VN_IS(lhs, ArraySel) ? VN_AS(lhs, ArraySel)->fromp()
                                           : VN_AS(lhs, Sel)->fromp();
            }
            const AstNodeVarRef* const rp = VN_CAST(lhs, NodeVarRef);
            if (!rp || rp->varp() != varp || inInitial(ap)) return;
            for (const AstNode* up = parentOf(ap); up && !VN_IS(up, NodeModule);
                 up = parentOf(up)) {
                const AstAlways* const alwaysp = VN_CAST(up, Always);
                if (!alwaysp) continue;
                const AstSenTree* const stp = alwaysp->sentreep();
                if (stp) {
                    for (const AstSenItem* ip = stp->sensesp(); ip;
                         ip = VN_AS(ip->nextp(), SenItem)) {
                        if (ip->edgeType() == VEdgeType::ET_POSEDGE
                            || ip->edgeType() == VEdgeType::ET_NEGEDGE) {
                            return;
                        }
                    }
                }
                break;
            }
            found = true;
        });
        return found;
    }
    // Whether one-dimensional unpacked array varp is read a whole array at a time: every
    // element at a constant index, or an element indexed by the counter of a loop the read is
    // in (a TLB or other content-addressed table, all of whose entries are compared in one
    // cycle).  A memory primitive reads one word per port, so as a memory such an array is
    // replicated once per element -- 8 x 44 bits came out as 352 RAM64X1D -- where as
    // registers it is a flop per bit.
    bool arrayReadInParallel(const AstVar* varp, int depth) const {
        const auto inInitial = [](const AstNode* np) {
            for (const AstNode* up = parentOf(np); up && !VN_IS(up, NodeModule);
                 up = parentOf(up)) {
                if (VN_IS(up, Initial) || VN_IS(up, InitialStatic) || VN_IS(up, InitialAutomatic))
                    return true;
            }
            return false;
        };
        // a loop counter: an int / integer / genvar, not a signal of the design
        const auto isCounter = [](const AstVar* vp) {
            const AstBasicDType* const bp = VN_CAST(vp->dtypep()->skipRefp(), BasicDType);
            if (!bp) return false;
            const VBasicDTypeKwd k = bp->keyword();
            return k == VBasicDTypeKwd::INT || k == VBasicDTypeKwd::INTEGER
                   || k == VBasicDTypeKwd::LONGINT || k == VBasicDTypeKwd::SHORTINT
                   || k == VBasicDTypeKwd::BYTE;
        };
        std::set<int> constIdx;
        bool byCounter = false;
        m_modp->foreach([&](const AstArraySel* sp) {
            if (byCounter) return;
            const AstNodeVarRef* const rp = VN_CAST(sp->fromp(), NodeVarRef);
            if (!rp || rp->varp() != varp || !rp->access().isReadOrRW() || inInitial(sp)) return;
            if (const AstConst* const cp = VN_CAST(sp->bitp(), Const)) {
                constIdx.insert(cp->toSInt());
                return;
            }
            bool underLoop = false;
            for (const AstNode* up = parentOf(sp); up && !VN_IS(up, NodeModule);
                 up = parentOf(up)) {
                if (VN_IS(up, Loop) || VN_IS(up, Repeat)) underLoop = true;
            }
            if (!underLoop) return;
            // the index is made of loop counters only
            bool counters = true, any = false;
            sp->bitp()->foreach([&](const AstNodeVarRef* ip) {
                any = true;
                if (!isCounter(ip->varp())) counters = false;
            });
            if (any && counters) byCounter = true;
        });
        return byCounter || static_cast<int>(constIdx.size()) >= depth;
    }
    int arrayWriteSites(const AstVar* varp, int depth, bool* twoBlocksp = nullptr) const {
        int n = 0;
        std::vector<BranchPath> ports;  // one per write port: the path it is under
        std::vector<const AstNode*> procs;  // and the block it is written in
        m_modp->foreach([&](const AstNodeAssign* ap) {
            const AstNode* lhs = ap->lhsp();
            for (;;) {
                if (const AstArraySel* const sp = VN_CAST(lhs, ArraySel)) {
                    lhs = sp->fromp();
                } else if (const AstSel* const bp = VN_CAST(lhs, Sel)) {
                    lhs = bp->fromp();
                } else {
                    break;
                }
            }
            const AstNodeVarRef* const rp = VN_CAST(lhs, NodeVarRef);
            if (!rp || rp->varp() != varp) return;
            bool inLoop = false, initial = false;
            const AstNode* procp = nullptr;
            for (const AstNode* up = parentOf(ap); up && !VN_IS(up, NodeModule);
                 up = parentOf(up)) {
                if (VN_IS(up, Loop) || VN_IS(up, Repeat)) inLoop = true;
                if (!procp && VN_IS(up, NodeProcedure)) procp = up;
                // an initial block sets the contents, it is not a write port (a ROM's table)
                if (VN_IS(up, Initial) || VN_IS(up, InitialStatic) || VN_IS(up, InitialAutomatic))
                    initial = true;
            }
            if (initial) return;
            if (inLoop) {
                n += depth;
                return;
            }
            // Two writes in the two branches of one if are one write port once
            // lowered (assignTo merges them, keeping what their paths have in
            // common); count them the same way, so an exclusive pair still
            // becomes a memory and a genuine second write port does not.
            const BranchPath w = branchPath(ap);
            for (BranchPath& o : ports) {
                size_t split = 0;
                bool exclusive = false;
                for (; split < std::min(o.size(), w.size()); ++split) {
                    if (o[split].first != w[split].first) break;
                    if (o[split].second != w[split].second) {
                        exclusive = true;
                        break;
                    }
                }
                if (exclusive) {
                    o.resize(split);
                    return;
                }
            }
            ports.push_back(w);
            procs.push_back(procp);
        });
        // two ports, one in each of two blocks: the true dual port idiom
        if (twoBlocksp) *twoBlocksp = n == 0 && ports.size() == 2 && procs[0] != procs[1];
        return n + static_cast<int>(ports.size());
    }
    // The branches a statement sits in, outermost first, as lowering sees them
    // (m_pathCond): (if, in its else), and for a case arm the chain lowerCase
    // builds -- the else of every earlier arm, then the then of its own; the
    // default arm is in the else of them all.
    using BranchPath = std::vector<std::pair<const AstNode*, bool>>;
    static BranchPath branchPath(const AstNode* np) {
        BranchPath path;  // innermost first until the reverse
        const AstNode* headp = np;
        while (true) {
            // back to the head of this statement list; its backp is the parent
            while (headp->backp() && headp->backp()->nextp() == headp) headp = headp->backp();
            const AstNode* const upp = headp->backp();
            if (!upp || VN_IS(upp, NodeModule)) break;
            if (const AstIf* const ifp = VN_CAST(upp, If)) {
                if (headp == ifp->thensp())
                    path.emplace_back(ifp, false);
                else if (headp == ifp->elsesp())
                    path.emplace_back(ifp, true);
            } else if (const AstCaseItem* const itemp = VN_CAST(upp, CaseItem)) {
                if (headp == itemp->stmtsp()) {
                    const AstNode* listp = itemp;
                    while (listp->backp() && listp->backp()->nextp() == listp)
                        listp = listp->backp();
                    if (const AstCase* const cp = VN_CAST(listp->backp(), Case)) {
                        BranchPath arms;  // outermost first
                        for (const AstCaseItem* ip = cp->itemsp(); ip && ip != itemp;
                             ip = VN_AS(ip->nextp(), CaseItem)) {
                            if (!ip->isDefault()) arms.emplace_back(ip, true);
                        }
                        if (!itemp->isDefault()) {
                            arms.emplace_back(itemp, false);
                        } else {
                            for (const AstCaseItem* ip = VN_AS(itemp->nextp(), CaseItem); ip;
                                 ip = VN_AS(ip->nextp(), CaseItem)) {
                                arms.emplace_back(ip, true);
                            }
                        }
                        path.insert(path.end(), arms.rbegin(), arms.rend());
                    }
                }
            }
            headp = upp;
        }
        std::reverse(path.begin(), path.end());
        return path;
    }
    static constexpr int MAX_UNROLL = 1024;  // sv_transform.max_unroll_iterations
    static constexpr int MAX_INLINE_DEPTH = 16;
    static constexpr int MAX_ELEMENT_MUX
        = 256;  // arr[i] on a packed array: mux chain up to this many elements
    static constexpr int MAX_SLICE_SLOTS
        = 1024;  // dynamic slice writes expanded to per-slot enables up to this

public:
    StructModule(AstNodeModule* modp, bool xilinx, bool wideMem, bool report)
        : m_modp{modp}
        , m_xilinx{xilinx}
        , m_wideMem{wideMem}
        , m_report{report} {}

    void run(std::ostream& os) {
        declarePass(m_modp->stmtsp());
        lowerPass(m_modp->stmtsp());
        emitMemories();
        fillStaticInits();
        shareOperators();
        dce();
        if (m_xilinx) xilinxRelabel();
        print(os);
    }

private:
    // ---- diagnostics ----
    void warn(const std::string& msg) {
        m_warnings.push_back(msg);
        UINFO(4, "struct warning: " << msg);
    }
    // A construct synthesis does not understand: stop rather than emit a
    // netlist that silently differs from the source
    void errNode(const AstNode* nodep, const std::string& msg) {
        nodep->v3error("Synthesis: " << msg);
    }
    static void errMsg(const std::string& msg) { v3error("Synthesis: " << msg); }
    void warnNode(const AstNode* nodep, const std::string& msg) {
        warn(msg + " (" + nodep->prettyTypeNameQ() + " at " + nodep->fileline()->ascii() + ")");
    }

    // ---- naming ----
    std::string newName(const std::string& prefix) {
        ++m_counter;
        return prefix + "_" + std::to_string(m_counter);
    }
    std::string varName(const AstVar* varp) {
        const auto it = m_varName.find(varp);
        if (it != m_varName.end()) return it->second;
        const auto lit = m_localKey.find(varp);
        if (lit != m_localKey.end()) return lit->second;
        // Not declared in this module (package var, hierarchical, etc.)
        return sanitizeName(varp->prettyName());
    }
    int widthOf(const std::string& ident) const {
        const auto it = m_widths.find(ident);
        return it == m_widths.end() ? 1 : it->second;
    }
    SExpr newWire(int width) {
        SExpr e;
        e.text = newName("wire");
        e.width = width;
        e.isIdent = true;
        e.refs = {e.text};
        SDecl d;
        d.name = e.text;
        d.width = width;
        d.dir = VDirection::NONE;
        m_wires.push_back(d);
        m_widths[e.text] = width;
        return e;
    }
    static SExpr identExpr(const std::string& name, int width) {
        SExpr e;
        e.text = name;
        e.width = width;
        e.isIdent = true;
        e.refs = {name};
        return e;
    }
    static SExpr constExpr(uint64_t v, int width, bool isSigned = false) {
        SExpr e;
        e.width = width;
        e.isConst = true;
        e.hasVal = width <= 64;
        e.val = maskTo(v, width);
        e.isSigned = isSigned;
        e.text = constText(v, width);
        return e;
    }
    static void addRefs(std::vector<std::string>& into, const std::vector<std::string>& from) {
        into.insert(into.end(), from.begin(), from.end());
    }

    // ---- item construction ----
    void addAssign(const std::string& lhs, const SExpr& rhs,
                   const std::vector<std::string>& lhsRefs = {}) {
        SItem it;
        it.kind = SItem::ASSIGN;
        it.lhs = lhs;
        it.rhs = rhs.text;
        it.reads = rhs.refs;
        addRefs(it.reads, lhsRefs);
        it.writes = {rootIdent(lhs)};
        m_items.push_back(it);
    }
    static std::string rootIdent(const std::string& lvalText) {
        const size_t p = lvalText.find_first_of("[ ");
        return p == std::string::npos ? lvalText : lvalText.substr(0, p);
    }
    SItem& addCell(const std::string& prim, const std::string& inst) {
        SItem it;
        it.kind = SItem::CELL;
        it.prim = prim;
        it.inst = inst;
        m_items.push_back(it);
        return m_items.back();
    }
    static void pinIn(SItem& it, const std::string& name, const SExpr& e) {
        it.pins.push_back({name, e.text});
        addRefs(it.reads, e.refs);
    }
    static void pinOut(SItem& it, const std::string& name, const std::string& text,
                       const std::vector<std::string>& refs = {}) {
        it.pins.push_back({name, text});
        it.writes.push_back(rootIdent(text));
        addRefs(it.reads, refs);
    }

    // Ensure an expression is a plain identifier or literal (so that it can be
    // bit-selected or used as a mux/dff operand without re-evaluation).
    SExpr materialize(const SExpr& e) {
        if (e.isIdent || e.isConst) return e;
        const SExpr w = newWire(e.width);
        addAssign(w.text, e);
        return w;
    }

    // ---- primitives (sv_tran_struct gen_binary_op / gen_unary_op / gen_mux / gen_dff_en) ----
    static bool commutative(const std::string& prim) {
        return prim == "adder" || prim == "multiplier" || prim == "multiplier_signed"
               || prim == "bitwise_and" || prim == "bitwise_or" || prim == "bitwise_xor"
               || prim == "comparator_eq" || prim == "comparator_neq";
    }
    SExpr genBinary(const std::string& prim, const SExpr& a, const SExpr& b, int opWidth,
                    int outWidth) {
        const bool swap = commutative(prim) && b.text < a.text;
        const std::string key = prim + "|" + std::to_string(opWidth) + "|"
                                + std::to_string(outWidth) + "|" + (swap ? b.text : a.text) + "|"
                                + (swap ? a.text : b.text);
        const auto cit = m_opCache.find(key);
        if (cit != m_opCache.end()) return cit->second;
        const SExpr out = newWire(outWidth);
        m_opCache.emplace(key, out);
        SItem& it = addCell(prim, newName("op"));
        it.params = {{"WIDTH", std::to_string(opWidth)}};
        pinIn(it, "a", a);
        pinIn(it, "b", b);
        pinOut(it, "out", out.text);
        return out;
    }
    SExpr genUnary(const std::string& prim, const SExpr& a, int opWidth, int outWidth) {
        const std::string key
            = prim + "|" + std::to_string(opWidth) + "|" + std::to_string(outWidth) + "|" + a.text;
        const auto cit = m_opCache.find(key);
        if (cit != m_opCache.end()) return cit->second;
        const SExpr out = newWire(outWidth);
        m_opCache.emplace(key, out);
        SItem& it = addCell(prim, newName("op"));
        if (prim != "logical_not") it.params = {{"WIDTH", std::to_string(opWidth)}};
        pinIn(it, "in", a);
        pinOut(it, "out", out.text);
        return out;
    }
    SExpr genMux(const SExpr& sel, const SExpr& in0, const SExpr& in1, int width) {
        if (in0.text == in1.text) return in0;
        if (sel.hasVal) return sel.val ? in1 : in0;
        const std::string key
            = "mux2|" + std::to_string(width) + "|" + sel.text + "|" + in0.text + "|" + in1.text;
        const auto cit = m_opCache.find(key);
        if (cit != m_opCache.end()) return cit->second;
        const SExpr out = newWire(width);
        m_opCache.emplace(key, out);
        SItem& it = addCell("mux2", newName("mux"));
        it.params = {{"WIDTH", std::to_string(width)}};
        pinIn(it, "sel", sel);
        pinIn(it, "in0", in0);
        pinIn(it, "in1", in1);
        pinOut(it, "out", out.text);
        m_muxes[out.text] = {sel, in0, in1};
        return out;
    }
    void genDff(const std::string& q, const std::vector<std::string>& qRefs, const SExpr& d,
                const SExpr& en, int width, uint64_t resetVal, bool useRst,
                const SExpr* ownRstp = nullptr) {
        if (m_seq) m_regsInBlock.emplace_back(q, width);
        SItem& it = addCell(m_negedge ? "dffn_en" : "dff_en", newName("dff"));
        it.params = {{"WIDTH", std::to_string(width)},
                     {"RESET_VAL", std::to_string(resetVal)},
                     {"IS_ASYNC", (useRst && !ownRstp && m_rstAsync) ? "1" : "0"}};
        pinIn(it, "clk", m_clk);
        if (ownRstp) {
            pinIn(it, "rst", *ownRstp);
        } else if (useRst) {
            pinIn(it, "rst", m_rst);
        } else {
            it.pins.push_back({"rst", "1'b0"});
        }
        pinIn(it, "en", en);
        pinIn(it, "d", d);
        pinOut(it, "q", q, qRefs);
    }
    // A free-running flip-flop on a given clock, for logic made after the clocked blocks are done
    void plainDff(const std::string& q, const std::vector<std::string>& qRefs, const SExpr& d,
                  const SExpr& clk, int width) {
        SItem& it = addCell("dff_en", newName("dff"));
        it.params = {{"WIDTH", std::to_string(width)}, {"RESET_VAL", "0"}, {"IS_ASYNC", "0"}};
        pinIn(it, "clk", clk);
        it.pins.push_back({"rst", "1'b0"});
        pinIn(it, "en", constExpr(1, 1));
        pinIn(it, "d", d);
        pinOut(it, "q", q, qRefs);
    }
    // Is every write of a port also a read of it, from the if-conditions each is under?
    // Conditions that cannot be matched answer no, whose mapping is right whatever they mean.
    static bool writeImpliesRead(const std::vector<std::pair<std::string, bool>>& rd,
                                 const std::vector<std::pair<std::string, bool>>& wr) {
        if (rd.size() > wr.size()) return false;
        for (size_t i = 0; i < rd.size(); ++i)
            if (rd[i] != wr[i]) return false;
        return true;
    }
    void genLatch(const std::string& q, const std::vector<std::string>& qRefs, const SExpr& en,
                  const SExpr& d, int width) {
        SItem& it = addCell("latch_en", newName("latch"));
        it.params = {{"WIDTH", std::to_string(width)}};
        pinIn(it, "en", en);
        pinIn(it, "d", d);
        pinOut(it, "q", q, qRefs);
    }

    // Logical AND of 1-bit expressions (path conditions)
    SExpr andBits(const SExpr& a, const SExpr& b) {
        if (a.hasVal) return a.val ? b : a;
        if (b.hasVal) return b.val ? a : b;
        return genBinary("bitwise_and", a, b, 1, 1);
    }
    SExpr notBit(const SExpr& a) {
        if (a.hasVal) return constExpr(a.val ? 0 : 1, 1);
        return genUnary("logical_not", toBool(a), 1, 1);
    }
    // Reduce a multi-bit value to a 1-bit truth value
    SExpr toBool(const SExpr& a) {
        if (a.width == 1) return a;
        if (a.hasVal) return constExpr(a.val ? 1 : 0, 1);
        return genUnary("reduction_or", a, a.width, 1);
    }
    SExpr eqConst(const SExpr& a, uint64_t v) {
        if (a.hasVal) return constExpr(maskTo(a.val, a.width) == maskTo(v, a.width), 1);
        return genBinary("comparator_eq", a, constExpr(v, a.width), a.width, 1);
    }
    SExpr pathCondition() {
        SExpr acc = constExpr(1, 1);
        for (const auto& c : m_pathCond) acc = andBits(acc, c.second ? notBit(c.first) : c.first);
        return acc;
    }

    //==================================================================
    // 1. Declaration pass

    static const AstNodeDType* unpackedOf(const AstNodeDType* dtp, int& depth, int& lo) {
        // Returns element dtype, depth = product of unpacked dims (1 if none)
        depth = 1;
        lo = 0;
        const AstNodeDType* d = dtp->skipRefp();
        bool first = true;
        while (const AstUnpackArrayDType* const ap = VN_CAST(d, UnpackArrayDType)) {
            depth *= ap->elementsConst();
            if (first) lo = ap->lo();
            first = false;
            d = ap->subDTypep()->skipRefp();
        }
        return d;
    }

    // An unpacked type's dimensions, outermost first.  Elements are stored flat, last index
    // fastest.  An ArraySel's index already counts from the dimension's low bound (V3WidthSel)
    struct ArrayDim final {
        int size;
        bool ascending;
    };
    static std::vector<ArrayDim> arrayDims(const AstNodeDType* dtp) {
        std::vector<ArrayDim> dims;
        const AstNodeDType* d = dtp->skipRefp();
        while (const AstUnpackArrayDType* const ap = VN_CAST(d, UnpackArrayDType)) {
            dims.push_back({ap->elementsConst(), ap->declRange().ascending()});
            d = ap->subDTypep()->skipRefp();
        }
        return dims;
    }
    static bool isUnpacked(const AstNodeExpr* ep) {
        return ep->dtypep() && VN_IS(ep->dtypep()->skipRefp(), UnpackArrayDType);
    }
    // x[i][j]: the variable and its indexes, outermost first (nullptr unless the base is a
    // variable)
    static const AstVarRef* arrayChain(AstNodeExpr* ep, std::vector<AstNodeExpr*>& idx) {
        while (AstArraySel* const ap = VN_CAST(ep, ArraySel)) {
            idx.insert(idx.begin(), ap->bitp());
            ep = ap->fromp();
        }
        return VN_CAST(ep, VarRef);
    }
    // A flat word address is the indexes side by side, so needs power-of-two inner dimensions
    static bool arrayAddressable(const std::vector<ArrayDim>& dims) {
        for (size_t i = 0; i < dims.size(); ++i) {
            if (i && (dims[i].size & (dims[i].size - 1))) return false;
        }
        return true;
    }

    void declareVar(AstVar* varp, bool procedural) {
        if (m_declared.count(varp)) return;
        m_declared.insert(varp);
        if (varp->isGenVar() || varp->isIfaceRef()) return;
        if (varp->varType() == VVarType::GENVAR) return;
        std::string name = sanitizeName(m_genPrefix + varp->prettyName());
        if (varp->isParam()) {
            if (m_declNames.count(name))
                return;  // same localparam in several scopes: folded anyway
        } else {
            // a procedural local shadowing a module-level name gets a scope suffix
            int n = 0;
            const std::string base = name;
            while (m_declNames.count(name)) name = base + "__" + std::to_string(++n);
        }
        m_declNames.insert(name);
        m_varName[varp] = name;
        if (procedural && !varp->isParam()) m_procLocalNames.insert(name);
        SDecl d;
        d.name = name;
        d.dir = procedural ? VDirection{VDirection::NONE} : varp->direction();
        if (varp->isParam()) {
            d.isParam = true;
            if (const AstConst* const cp = VN_CAST(varp->valuep(), Const)) {
                d.paramValue = cp->num().ascii(true, true);
            } else {
                return;  // non-constant parameter (type / unresolved) - nothing to emit
            }
            m_decls.push_back(d);
            return;
        }
        int depth = 1;
        int lo = 0;
        const AstNodeDType* const elemp = unpackedOf(varp->dtypep(), depth, lo);
        const int elemWidth = elemp->width();
        d.width = elemWidth;
        d.isSigned = elemp->isSigned();
        // A one-element unpacked array (`logic [63:0] x [N]` with N = 1) is still
        // an array: its accesses are element selects, x[0], which as a plain
        // vector would read bit 0
        if (depth > 1 || VN_IS(varp->dtypep()->skipRefp(), UnpackArrayDType)) {
            // Unpacked array (sv_memory.detect_memories)
            const int bits = depth * elemWidth;
            // A block RAM takes one write port, or two as a true dual port
            // (two clocked blocks, each writing and reading its own address);
            // the mapper drops any other 2-write memory.  An array with more
            // (written at two addresses in one block, cleared by a reset loop,
            // or loaded at constant addresses as well as written by the core)
            // is registers, as a small array is, unless it is too big for that
            bool twoBlocks = false;
            const int ports
                = bits > MEMORY_THRESHOLD_BITS ? arrayWriteSites(varp, depth, &twoBlocks) : 0;
            const std::vector<ArrayDim> dims = arrayDims(varp->dtypep());
            if (!varp->isIO() && bits > MEMORY_THRESHOLD_BITS && !drivenByInstance(varp)
                && !arrayCannotBeRam(varp) && (dims.size() < 2 || arrayAddressable(dims))
                && (bits > REGISTER_ARRAY_MAX_BITS || ports <= 1 || twoBlocks)
                // read all at once and written as the design runs: registers, unless too big
                // for that.  (One that is only set in an initial block is a table of constants
                // -- an LFSR's masks, read in a loop over every bit -- and stays a ROM: as
                // registers it would have no driver.)
                && !(bits <= REGISTER_ARRAY_MAX_BITS && dims.size() < 2 && ports >= 1
                     && arrayReadInParallel(varp, depth))) {
                SMem m;
                m.name = name;
                m.depth = depth;
                m.dataWidth = elemWidth;
                m.lo = lo;
                m.addrWidth = 1;
                while ((1 << m.addrWidth) < depth) ++m.addrWidth;
                m_mems[varp] = m;
                return;  // replaced by a memory primitive; no declaration
            }
            if (!varp->isIO()) {
                // Small array: one register / wire per element
                SMem m;
                m.name = name;
                m.depth = depth;
                m.dataWidth = elemWidth;
                m.lo = lo;
                m.asRegs = true;
                for (int i = 0; i < depth; ++i) {
                    SDecl e = d;
                    e.name = name + "__" + std::to_string(i);
                    m.regNames.push_back(e.name);
                    m_decls.push_back(e);
                    m_widths[e.name] = elemWidth;
                }
                m_mems[varp] = m;
                return;
            }
            d.unpacked = " [" + std::to_string(lo) + ":" + std::to_string(lo + depth - 1) + "]";
            SMem m;
            m.name = name;
            m.depth = depth;
            m.dataWidth = elemWidth;
            m.lo = lo;
            m.asRegs = true;
            m.isPort = true;
            for (int i = 0; i < depth; ++i) {
                m.regNames.push_back(name + "[" + std::to_string(lo + i) + "]");
                m_widths[m.regNames.back()] = elemWidth;
                m_portElems.insert(m.regNames.back());
            }
            m_mems[varp] = m;
        } else if (m_wideMem && !varp->isIO() && elemWidth > 512 && elemWidth <= 65536) {
            // sv_memory wide-packed-array heuristic (opt-in): infer
            // DATA_WIDTH from a DATA_WIDTH / DATAWIDTH parameter, else 64/32/16/8
            int dw = 0;
            for (AstNode* sp = m_modp->stmtsp(); sp; sp = sp->nextp()) {
                if (const AstVar* const pv = VN_CAST(sp, Var)) {
                    if (pv->isParam()
                        && (pv->name() == "DATA_WIDTH" || pv->name() == "DATAWIDTH")) {
                        if (const AstConst* const cp = VN_CAST(pv->valuep(), Const)) {
                            dw = cp->toSInt();
                        }
                    }
                }
            }
            if (!(dw > 0 && elemWidth % dw == 0)) {
                dw = 0;
                for (const int w : {64, 32, 16, 8}) {
                    if (elemWidth % w == 0 && elemWidth / w >= 4) {
                        dw = w;
                        break;
                    }
                }
            }
            if (dw > 0) {
                warn("wide packed array " + name + " inferred as memory "
                     + std::to_string(elemWidth / dw) + "x" + std::to_string(dw)
                     + " (--struct-only-wide-packed-mem)");
                SMem m;
                m.name = name;
                m.depth = elemWidth / dw;
                m.dataWidth = dw;
                m.addrWidth = 1;
                while ((1 << m.addrWidth) < m.depth) ++m.addrWidth;
                m_mems[varp] = m;
                return;
            }
        }
        m_widths[name] = elemWidth;
        m_decls.push_back(d);
    }

    void declarePass(AstNode* nodep) {
        for (; nodep; nodep = nodep->nextp()) {
            if (AstVar* const varp = VN_CAST(nodep, Var)) {
                declareVar(varp, false);
            } else if (AstGenBlock* const gp = VN_CAST(nodep, GenBlock)) {
                VL_RESTORER_COPY(m_genPrefix);
                if (gp->prettyName().find('[') != std::string::npos) {
                    // sv_parse.qualify_genblock: unrolled iterations share
                    // scope-local names; prefix with the sanitised block name
                    // (Verilator encodes the brackets as __BRA__/__KET__ in
                    // name(); prettyName() restores them)
                    m_genPrefix += sanitizeName(gp->prettyName()) + "_";
                }
                declarePass(gp->genforp());
                declarePass(gp->itemsp());
            } else if (AstNodeProcedure* const pp = VN_CAST(nodep, NodeProcedure)) {
                declareNested(pp->stmtsp());
            } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
                declareNested(bp->declsp());
                declareNested(bp->stmtsp());
            }
        }
    }
    // Procedural-scope locals (sv_tran_struct collect_vars): declared as
    // internal wires so the Z3 / lint side sees their width.
    void declareNested(AstNode* nodep) {
        for (; nodep; nodep = nodep->nextp()) {
            if (AstVar* const varp = VN_CAST(nodep, Var)) {
                declareVar(varp, true);
            } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
                declareNested(bp->declsp());
                declareNested(bp->stmtsp());
            } else if (AstIf* const ip = VN_CAST(nodep, If)) {
                declareNested(ip->thensp());
                declareNested(ip->elsesp());
            } else if (AstCase* const cp = VN_CAST(nodep, Case)) {
                for (AstCaseItem* ip = cp->itemsp(); ip; ip = VN_AS(ip->nextp(), CaseItem)) {
                    declareNested(ip->stmtsp());
                }
            } else if (AstLoop* const lp = VN_CAST(nodep, Loop)) {
                declareNested(lp->stmtsp());
                declareNested(lp->contsp());
            } else if (AstJumpBlock* const jp = VN_CAST(nodep, JumpBlock)) {
                declareNested(jp->stmtsp());
            }
        }
    }

    //==================================================================
    // 2. Lowering pass

    void lowerPass(AstNode* nodep) {
        for (; nodep; nodep = nodep->nextp()) {
            if (AstAlways* const ap = VN_CAST(nodep, Always)) {
                lowerAlways(ap);
            } else if (AstAssignW* const ap = VN_CAST(nodep, AssignW)) {
                lowerContAssign(ap);
            } else if (AstCell* const cp = VN_CAST(nodep, Cell)) {
                lowerCell(cp);
            } else if (AstGenBlock* const gp = VN_CAST(nodep, GenBlock)) {
                VL_RESTORER_COPY(m_genPrefix);
                if (gp->prettyName().find('[') != std::string::npos) {
                    m_genPrefix += sanitizeName(gp->prettyName()) + "_";
                }
                lowerPass(gp->itemsp());
            } else if (portDefaultp(nodep)) {
                // the instance's parent connects it to an unconnected port (lowerCell)
            } else if (VN_IS(nodep, Initial) || VN_IS(nodep, InitialStatic)) {
                if (!harvestReadMem(VN_AS(nodep, NodeProcedure)->stmtsp())
                    && !harvestMemInit(VN_AS(nodep, NodeProcedure)->stmtsp())
                    && !harvestNetInit(VN_AS(nodep, NodeProcedure)->stmtsp())
                    && !evalMemInit(VN_AS(nodep, NodeProcedure)->stmtsp())) {
                    if (VN_IS(nodep, InitialStatic)) {
                        noteStaticInit(VN_AS(nodep, NodeProcedure)->stmtsp());
                    } else {
                        warnNode(nodep, "initial block dropped (not synthesisable)");
                    }
                }
            } else if (VN_IS(nodep, Final)) {
                warnNode(nodep, "final block dropped (not synthesisable)");
            } else if (VN_IS(nodep, Var) || VN_IS(nodep, NodeFTask) || VN_IS(nodep, Typedef)
                       || VN_IS(nodep, Comment) || VN_IS(nodep, Pragma) || VN_IS(nodep, Port)) {
                // declarations handled in pass 1; functions inlined at use
            } else if (VN_IS(nodep, NodeCoverOrAssert) || VN_IS(nodep, AlwaysObserved)
                       || VN_IS(nodep, AlwaysReactive)) {
                // verification constructs: no hardware
            } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
                lowerPass(bp->stmtsp());
            } else if (VN_IS(nodep, Class)) {
                // A class declaration is not hardware.  A use of the class
                // in the design's logic is reported where it occurs.
                warnNode(nodep, "class declaration dropped (no hardware)");
            } else {
                warnNode(nodep, "unsupported module item dropped");
            }
        }
    }

    // An input port's declaration value (`input logic a = 1'b0;`) is the port's value only
    // where an instance leaves it unconnected (IEEE 1800-2023 23.2.2.4).  V3LinkParse makes it
    // an initial static block of its own; this returns its assignment, or nullptr.
    static AstAssign* portDefaultp(AstNode* nodep) {
        AstInitialStatic* const ip = VN_CAST(nodep, InitialStatic);
        AstAssign* const asp = ip ? VN_CAST(ip->stmtsp(), Assign) : nullptr;
        const AstVarRef* const refp = asp ? VN_CAST(asp->lhsp(), VarRef) : nullptr;
        if (!refp || !refp->varp()->isInput() || !VN_IS(asp->rhsp(), Const)) return nullptr;
        return asp;
    }

    // `initial $readmemh("file", mem);` -> INIT_FILE on the memory primitive.
    // Returns true if every statement in the block was such an initialiser.
    bool harvestReadMem(AstNode* nodep) {
        bool all = true;
        for (; nodep; nodep = nodep->nextp()) {
            if (AstNodeReadWriteMem* const rp = VN_CAST(nodep, NodeReadWriteMem)) {
                const AstVarRef* const mp = VN_CAST(rp->memp(), VarRef);
                const AstConst* const fp = VN_CAST(rp->filenamep(), Const);
                if (mp && fp && fp->num().isString() && m_mems.count(mp->varp())
                    && VN_IS(rp, ReadMem)) {
                    std::string f = fp->num().ascii(false, false);
                    if (f.size() >= 2 && f.front() == '"' && f.back() == '"')
                        f = f.substr(1, f.size() - 2);
                    m_mems[mp->varp()].initFile = f;
                    continue;
                }
                errNode(nodep, "$readmem/$writemem dropped");
                all = false;
            } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
                all &= harvestReadMem(bp->stmtsp());
            } else if (AstIf* const ip = VN_CAST(nodep, If)) {
                // both branches are harvested whatever the first found
                const bool thenOk = harvestReadMem(ip->thensp());
                const bool elseOk = harvestReadMem(ip->elsesp());
                all = all && thenOk && elseOk;
            } else if (VN_IS(nodep, Comment) || VN_IS(nodep, Var)) {
            } else {
                all = false;
            }
        }
        return all;
    }

    // `initial begin mem[0] = C0; mem[1] = C1; ... end` (LiteX/liteeth
    // inline a ROM's image this way): the words become the memory's image
    bool harvestMemInit(AstNode* stmtsp) {
        if (!stmtsp) return false;
        const AstVar* memVarp = nullptr;
        for (AstNode* sp = stmtsp; sp; sp = sp->nextp()) {
            if (VN_IS(sp, Comment)) continue;
            const AstNodeAssign* const ap = VN_CAST(sp, NodeAssign);
            if (!ap) return false;
            const AstArraySel* const selp = VN_CAST(ap->lhsp(), ArraySel);
            if (!selp) return false;
            const AstVarRef* const refp = VN_CAST(selp->fromp(), VarRef);
            if (!refp || !VN_IS(selp->bitp(), Const) || !VN_IS(ap->rhsp(), Const)) return false;
            if (!m_mems.count(refp->varp())) return false;
            if (memVarp && memVarp != refp->varp()) return false;
            memVarp = refp->varp();
            if (VN_AS(ap->rhsp(), Const)->num().width() > 64) return false;
        }
        if (!memVarp) return false;
        SMem& m = m_mems[memVarp];
        m.initWords.assign(m.depth, 0);
        for (AstNode* sp = stmtsp; sp; sp = sp->nextp()) {
            const AstNodeAssign* const ap = VN_CAST(sp, NodeAssign);
            if (!ap) continue;
            const AstArraySel* const selp = VN_AS(ap->lhsp(), ArraySel);
            const long long idx = VN_AS(selp->bitp(), Const)->num().toSQuad();
            if (idx < 0 || idx >= m.depth) continue;
            m.initWords[idx] = VN_AS(ap->rhsp(), Const)->num().toUQuad();
        }
        m.hasInitWords = true;
        return true;
    }

    // An `initial` block that computes ROM tables with loops (verilog-ethernet's
    // lfsr.v builds its CRC masks this way) is run here by a small interpreter
    // over the width-resolved AST: integers and vectors up to 64 bits, arrays,
    // blocking assigns to scalars / elements / bit slices, if, loops.  Anything
    // else gives up (and the block is reported as dropped).  Memories it wrote
    // get their image; scalars it wrote are left alone.
    struct InitEval final {
        StructModule& sm;
        std::unordered_map<const AstVar*, uint64_t> scalars;
        std::unordered_map<const AstVar*, std::vector<uint64_t>> arrays;
        std::unordered_set<const AstVar*> written;
        long long steps = 0;
        int depth = 0;
        bool failed = false;
        const AstNode* lastp = nullptr;  // the node being interpreted (for the give-up report)
        uint64_t fail() {
            failed = true;
            return 0;
        }
        explicit InitEval(StructModule& s)
            : sm{s} {}
        static uint64_t mask(uint64_t v, int w) {
            return w >= 64 ? v : (v & ((uint64_t{1} << w) - 1));
        }
        static int64_t sext(uint64_t v, int w) {
            if (w >= 64 || w <= 0) return static_cast<int64_t>(v);
            const uint64_t m = uint64_t{1} << (w - 1);
            return static_cast<int64_t>((v ^ m) - m);
        }
        std::vector<uint64_t>& arrayOf(const AstVar* varp) {
            auto it = arrays.find(varp);
            if (it == arrays.end()) {
                int depth = 1;
                int lo = 0;
                unpackedOf(varp->dtypep(), depth, lo);
                it = arrays.emplace(varp, std::vector<uint64_t>(depth, 0)).first;
            }
            return it->second;
        }
        int arrayLo(const AstVar* varp) {
            int depth = 1;
            int lo = 0;
            unpackedOf(varp->dtypep(), depth, lo);
            return lo;
        }
        uint64_t eval(AstNodeExpr* ep) {
            if (!failed) lastp = ep;
            if (++steps > 20000000) return fail();
            if (ep->width() > 64) return fail();
            const int w = ep->width();
            if (AstConst* const cp = VN_CAST(ep, Const)) {
                // A string or real literal has no bit value to interpret
                if (!cp->num().isNumber() || cp->num().isFourState() || cp->num().width() > 64) {
                    return fail();
                }
                return mask(cp->num().toUQuad(), w);
            }
            if (AstVarRef* const vp = VN_CAST(ep, VarRef)) {
                const auto it = scalars.find(vp->varp());
                if (it == scalars.end()) {
                    // never written here: its declaration value, else 0
                    if (const AstConst* const ip = VN_CAST(vp->varp()->valuep(), Const)) {
                        if (ip->num().isNumber() && !ip->num().isFourState()
                            && ip->num().width() <= 64) {
                            return mask(ip->num().toUQuad(), w);
                        }
                    }
                    return 0;
                }
                return mask(it->second, w);
            }
            if (AstArraySel* const ap = VN_CAST(ep, ArraySel)) {
                AstVarRef* const vp = VN_CAST(ap->fromp(), VarRef);
                if (!vp) return fail();
                std::vector<uint64_t>& arr = arrayOf(vp->varp());
                const long long i = static_cast<long long>(eval(ap->bitp())) - arrayLo(vp->varp());
                if (i < 0 || i >= static_cast<long long>(arr.size())) return 0;
                return mask(arr[i], w);
            }
            if (AstSel* const sp = VN_CAST(ep, Sel)) {
                const uint64_t from = eval(sp->fromp());
                const uint64_t lsb = eval(sp->lsbp());
                if (lsb >= 64) return 0;
                return mask(from >> lsb, sp->widthConst());
            }
            if (AstCond* const cp = VN_CAST(ep, Cond))
                return mask(eval(cp->condp()) ? eval(cp->thenp()) : eval(cp->elsep()), w);
            if (VN_IS(ep, CReset)) return 0;
            if (AstFuncRef* const fp = VN_CAST(ep, FuncRef)) {
                // a function call: bind the arguments to the formals, run the
                // body, read the return variable; the callee's variables are
                // saved and restored so recursion and nesting work
                AstNodeFTask* const taskp = fp->taskp();
                if (!taskp || taskp->dpiImport() || taskp->prototype() || ++depth > 64)
                    return fail();
                std::vector<AstVar*> formals, locals;
                sm.collectFtaskVars(taskp->declsp(), formals,
                                    locals);  // formals and locals live here
                sm.collectFtaskVars(taskp->stmtsp(), formals, locals);
                AstVar* const retp = taskp->fvarp();
                std::vector<uint64_t> argv(formals.size(), 0);
                size_t pos = 0;
                for (AstArg* ap = fp->argsp(); ap; ap = VN_AS(ap->nextp(), Arg)) {
                    size_t idx = pos++;
                    if (!ap->name().empty())
                        for (size_t i = 0; i < formals.size(); ++i)
                            if (formals[i]->name() == ap->name()) idx = i;
                    if (idx < argv.size() && ap->exprp()) argv[idx] = eval(ap->exprp());
                }
                std::vector<std::pair<const AstVar*, std::pair<bool, uint64_t>>> saved;
                auto save = [&](const AstVar* v) {
                    const auto it = scalars.find(v);
                    saved.push_back(
                        {v, {it != scalars.end(), it != scalars.end() ? it->second : 0}});
                };
                for (AstVar* v : formals) save(v);
                for (AstVar* v : locals) save(v);
                if (retp) save(retp);
                for (size_t i = 0; i < formals.size(); ++i)
                    scalars[formals[i]] = mask(argv[i], formals[i]->width());
                for (AstVar* v : locals) scalars[v] = 0;
                if (retp) scalars[retp] = 0;
                run(taskp->stmtsp());
                const uint64_t r = retp ? scalars[retp] : 0;
                for (const auto& sv : saved) {
                    if (sv.second.first)
                        scalars[sv.first] = sv.second.second;
                    else
                        scalars.erase(sv.first);
                }
                --depth;
                return failed ? 0 : mask(r, w);
            }
            if (AstConcat* const cp = VN_CAST(ep, Concat)) {
                const uint64_t l = eval(cp->lhsp());
                const uint64_t r = eval(cp->rhsp());
                return mask((l << cp->rhsp()->width()) | r, w);
            }
            if (AstReplicate* const rp = VN_CAST(ep, Replicate)) {
                const uint64_t v = eval(rp->srcp());
                const uint64_t n = eval(rp->countp());
                const int vw = rp->srcp()->width();
                uint64_t out = 0;
                for (uint64_t i = 0; i < n && i * vw < 64; ++i) out |= v << (i * vw);
                return mask(out, w);
            }
            if (AstNodeUniop* const up = VN_CAST(ep, NodeUniop)) {
                const uint64_t a = eval(up->lhsp());
                const int aw = up->lhsp()->width();
                if (VN_IS(up, Not)) return mask(~a, w);
                if (VN_IS(up, LogNot)) return a == 0;
                if (VN_IS(up, Negate)) return mask(~a + 1, w);
                if (VN_IS(up, RedOr)) return a != 0;
                if (VN_IS(up, RedAnd)) return mask(a, aw) == mask(~uint64_t{0}, aw);
                if (VN_IS(up, RedXor)) return (std::bitset<64>(a).count() & 1);
                if (VN_IS(up, Extend) || VN_IS(up, CCast)) return mask(a, w);
                if (VN_IS(up, ExtendS)) return mask(static_cast<uint64_t>(sext(a, aw)), w);
                return fail();
            }
            if (AstNodeBiop* const bp = VN_CAST(ep, NodeBiop)) {
                const uint64_t a = eval(bp->lhsp());
                const uint64_t b = eval(bp->rhsp());
                const int aw = bp->lhsp()->width();
                const int bw = bp->rhsp()->width();
                if (VN_IS(bp, And)) return mask(a & b, w);
                if (VN_IS(bp, Or)) return mask(a | b, w);
                if (VN_IS(bp, Xor)) return mask(a ^ b, w);
                if (VN_IS(bp, Add)) return mask(a + b, w);
                if (VN_IS(bp, Sub)) return mask(a - b, w);
                if (VN_IS(bp, Mul) || VN_IS(bp, MulS)) return mask(a * b, w);
                if (VN_IS(bp, ShiftL)) return b >= 64 ? 0 : mask(a << b, w);
                if (VN_IS(bp, ShiftR)) return b >= 64 ? 0 : mask(a >> b, w);
                if (VN_IS(bp, ShiftRS))
                    return b >= 64 ? mask(static_cast<uint64_t>(sext(a, aw) < 0 ? -1 : 0), w)
                                   : mask(static_cast<uint64_t>(sext(a, aw) >> b), w);
                if (VN_IS(bp, Eq) || VN_IS(bp, EqCase)) return a == b;
                if (VN_IS(bp, Neq) || VN_IS(bp, NeqCase)) return a != b;
                if (VN_IS(bp, Lt)) return a < b;
                if (VN_IS(bp, Lte)) return a <= b;
                if (VN_IS(bp, Gt)) return a > b;
                if (VN_IS(bp, Gte)) return a >= b;
                if (VN_IS(bp, LtS)) return sext(a, aw) < sext(b, bw);
                if (VN_IS(bp, LteS)) return sext(a, aw) <= sext(b, bw);
                if (VN_IS(bp, GtS)) return sext(a, aw) > sext(b, bw);
                if (VN_IS(bp, GteS)) return sext(a, aw) >= sext(b, bw);
                if (VN_IS(bp, LogAnd)) return (a != 0) && (b != 0);
                if (VN_IS(bp, LogOr)) return (a != 0) || (b != 0);
                if (VN_IS(bp, Div)) return b ? mask(a / b, w) : 0;
                if (VN_IS(bp, ModDiv)) return b ? mask(a % b, w) : 0;
                return fail();
            }
            return fail();
        }
        void assign(AstNodeExpr* lhsp, uint64_t val) {
            if (AstVarRef* const vp = VN_CAST(lhsp, VarRef)) {
                scalars[vp->varp()] = mask(val, lhsp->width());
                written.insert(vp->varp());
                return;
            }
            if (AstArraySel* const ap = VN_CAST(lhsp, ArraySel)) {
                AstVarRef* const vp = VN_CAST(ap->fromp(), VarRef);
                if (!vp) {
                    failed = true;
                    return;
                }
                std::vector<uint64_t>& arr = arrayOf(vp->varp());
                const long long i = static_cast<long long>(eval(ap->bitp())) - arrayLo(vp->varp());
                if (i >= 0 && i < static_cast<long long>(arr.size()))
                    arr[i] = mask(val, lhsp->width());
                written.insert(vp->varp());
                return;
            }
            if (AstSel* const sp = VN_CAST(lhsp, Sel)) {
                const uint64_t lsb = eval(sp->lsbp());
                const int sw = sp->widthConst();
                if (lsb >= 64) return;
                const uint64_t old = eval(sp->fromp());
                const uint64_t m = (sw >= 64 ? ~uint64_t{0} : ((uint64_t{1} << sw) - 1)) << lsb;
                assign(sp->fromp(), (old & ~m) | ((val << lsb) & m));
                return;
            }
            {
                failed = true;
                return;
            }
        }
        void run(AstNode* nodep) {
            for (; nodep; nodep = nodep->nextp()) {
                if (!failed) lastp = nodep;
                if (failed || ++steps > 20000000) {
                    failed = true;
                    return;
                }
                if (VN_IS(nodep, Comment)) continue;
                if (AstNodeAssign* const ap = VN_CAST(nodep, NodeAssign)) {
                    assign(ap->lhsp(), eval(ap->rhsp()));
                } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
                    run(bp->stmtsp());
                } else if (AstInitialStaticStmt* const sp = VN_CAST(nodep, InitialStaticStmt)) {
                    run(sp->stmtsp());  // a local's declaration-time value
                } else if (AstInitialAutomaticStmt* const sp
                           = VN_CAST(nodep, InitialAutomaticStmt)) {
                    run(sp->stmtsp());
                } else if (AstIf* const ip = VN_CAST(nodep, If)) {
                    run(eval(ip->condp()) ? ip->thensp() : ip->elsesp());  // whole branch list
                } else if (AstLoop* const lp = VN_CAST(nodep, Loop)) {
                    for (long long iter = 0;; ++iter) {
                        if (failed || iter > 1000000) {
                            failed = true;
                            return;
                        }
                        bool stop = false;
                        for (AstNode* sp = lp->stmtsp(); sp; sp = sp->nextp()) {
                            if (AstLoopTest* const tp = VN_CAST(sp, LoopTest)) {
                                if (!eval(tp->condp())) {
                                    stop = true;
                                    break;
                                }
                            } else {
                                runOne(sp);
                            }
                        }
                        if (stop) break;
                    }
                } else if (VN_IS(nodep, Var)) {
                } else {
                    {
                        failed = true;
                        return;
                    }
                }
            }
        }
        void runOne(AstNode* nodep) {  // one statement, not its siblings
            if (VN_IS(nodep, Comment) || VN_IS(nodep, Var)) return;
            if (AstNodeAssign* const ap = VN_CAST(nodep, NodeAssign)) {
                assign(ap->lhsp(), eval(ap->rhsp()));
            } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
                run(bp->stmtsp());
            } else if (AstInitialStaticStmt* const sp = VN_CAST(nodep, InitialStaticStmt)) {
                run(sp->stmtsp());
            } else if (AstInitialAutomaticStmt* const sp = VN_CAST(nodep, InitialAutomaticStmt)) {
                run(sp->stmtsp());
            } else if (AstIf* const ip = VN_CAST(nodep, If)) {
                run(eval(ip->condp()) ? ip->thensp() : ip->elsesp());
            } else if (VN_IS(nodep, Loop)) {
                AstNode* const nextp = nodep->nextp();
                if (!nextp) {
                    run(nodep);
                    return;
                }
                // run the loop alone: temporarily its own list
                struct Detach final {
                    AstNode* n;
                    AstNode* next;
                };
                // simplest: interpret the loop node directly
                AstLoop* const lp = VN_AS(nodep, Loop);
                for (long long iter = 0;; ++iter) {
                    if (iter > 1000000) {
                        failed = true;
                        return;
                    }
                    bool stop = false;
                    for (AstNode* sp = lp->stmtsp(); sp; sp = sp->nextp()) {
                        if (AstLoopTest* const tp = VN_CAST(sp, LoopTest)) {
                            if (!eval(tp->condp())) {
                                stop = true;
                                break;
                            }
                        } else {
                            runOne(sp);
                        }
                    }
                    if (stop) break;
                }
            } else {
                {
                    failed = true;
                    return;
                }
            }
        }
    };
    bool evalMemInit(AstNode* stmtsp) {
        if (!stmtsp) return false;
        InitEval ev{*this};
        ev.run(stmtsp);
        if (ev.failed) {
            if (std::getenv("STRUCT_DEBUG_INIT") && ev.lastp)
                std::cerr << "struct: initial-block interpreter gave up at "
                          << ev.lastp->typeName() << " " << ev.lastp->fileline()->ascii() << "\n";
            return false;
        }
        bool any = false;
        for (const AstVar* varp : ev.written) {
            const auto mit = m_mems.find(varp);
            if (mit == m_mems.end()) continue;
            SMem& m = mit->second;
            const std::vector<uint64_t>& arr = ev.arrayOf(varp);
            m.initWords.assign(m.depth, 0);
            for (int i = 0; i < m.depth && i < static_cast<int>(arr.size()); ++i)
                m.initWords[i] = arr[i];
            m.hasInitWords = true;
            any = true;
        }
        return any;
    }

    // `reg r = CONST;` with no other driver (a configuration knob only a
    // testbench would poke) is the constant: `initial static` values are
    // remembered here and emitted as assigns for variables nothing drives.
    std::vector<std::pair<std::string, AstConst*>> m_staticInits;
    void noteStaticInit(AstNode* stmtsp) {
        for (AstNode* sp = stmtsp; sp; sp = sp->nextp()) {
            const AstAssign* const asp = VN_CAST(sp, Assign);
            if (!asp) continue;
            const AstVarRef* const refp = VN_CAST(asp->lhsp(), VarRef);
            AstConst* const cp = VN_CAST(asp->rhsp(), Const);
            if (!refp || !cp || refp->varp()->isNet()) continue;
            if (!VN_IS(refp->varp()->dtypep()->skipRefp(), BasicDType)) continue;
            m_staticInits.emplace_back(sanitizeName(m_genPrefix + refp->varp()->prettyName()), cp);
        }
    }
    void fillStaticInits() {
        std::unordered_set<std::string> written;
        for (const SItem& it : m_items) {
            for (const std::string& w : it.writes) written.insert(w);
        }
        // A register with a declaration value (`reg [3:0] n = 4'd12;`) powers
        // up there on an FPGA: the value goes onto its register cells as
        // INIT_VAL (the slice a cell holds, when the register was split)
        const auto powerUp = [&](const std::string& name, const uint64_t v) {
            for (SItem& it : m_items) {
                if (it.kind != SItem::CELL || (it.prim != "dff_en" && it.prim != "dffn_en"))
                    continue;
                for (const SPin& pin : it.pins) {
                    if (pin.name != "q") continue;
                    const std::string& e = pin.expr;
                    int lo = -1;
                    int w = -1;
                    if (e == name) {
                        lo = 0;
                    } else if (e.compare(0, name.size() + 1, name + "[") == 0) {
                        int a = 0, b = 0;
                        const char* rest = e.c_str() + name.size() + 1;
                        if (std::sscanf(rest, "%d +: %d]", &a, &b) == 2) {
                            lo = a;
                            w = b;
                        } else if (std::sscanf(rest, "%d:%d]", &a, &b) == 2) {
                            lo = std::min(a, b);
                            w = std::abs(a - b) + 1;
                        } else if (std::sscanf(rest, "%d]", &a) == 1) {
                            lo = a;
                            w = 1;
                        }
                    }
                    if (lo < 0) continue;
                    uint64_t part = lo >= 64 ? 0 : (v >> lo);
                    if (w > 0 && w < 64) part &= (uint64_t{1} << w) - 1;
                    if (part) it.params.emplace_back("INIT_VAL", std::to_string(part));
                }
            }
        };
        for (const auto& kv : m_staticInits) {
            if (!written.count(kv.first) || kv.second->num().width() > 64
                || kv.second->num().isFourState())
                continue;
            const uint64_t v = kv.second->num().toUQuad();
            if (v) powerUp(kv.first, v);
        }
        // Likewise an array kept as registers that an initial block fills
        for (const auto& kv : m_mems) {
            const SMem& m = kv.second;
            if (!m.asRegs || !m.hasInitWords) continue;
            for (size_t k = 0; k < m.regNames.size() && k < m.initWords.size(); ++k) {
                if (m.initWords[k]) powerUp(m.regNames[k], m.initWords[k]);
            }
        }
        for (const auto& kv : m_staticInits) {
            if (written.count(kv.first)) continue;
            Env env;
            warn("variable " + kv.first
                 + " is only assigned by its declaration; treated as the constant "
                 + kv.second->num().ascii(true, true));
            addAssign(kv.first, lowerExpr(kv.second, env));
            written.insert(kv.first);
        }
    }

    // `wire w = expr;` reaches us as `initial w = expr;` (an AstInitial whose
    // statements all assign nets): that is a continuous assignment.  So does
    // `assign o = CONST;` onto an output port with no net type: Verilator
    // makes the port [CONST] and the assign an initial (VexRiscv's bridges
    // tie off outputs this way; dropped, they were undriven nets)
    bool harvestNetInit(AstNode* stmtsp) {
        if (!stmtsp) return false;
        for (AstNode* sp = stmtsp; sp; sp = sp->nextp()) {
            const AstAssign* const asp = VN_CAST(sp, Assign);
            if (!asp) return false;
            const AstVarRef* const refp = VN_CAST(asp->lhsp(), VarRef);
            if (!refp || !(refp->varp()->isNet() || refp->varp()->isConst())) return false;
        }
        for (AstNode* sp = stmtsp; sp; sp = sp->nextp()) {
            const AstAssign* const asp = VN_AS(sp, Assign);
            lowerContAssign(asp, asp->lhsp(), asp->rhsp());
        }
        return true;
    }

    // ---- continuous assign ----
    void lowerContAssign(AstAssignW* ap) { lowerContAssign(ap, ap->lhsp(), ap->rhsp()); }
    void lowerContAssign(const AstNode* ap, AstNodeExpr* lhsp, AstNodeExpr* rhsp) {
        Env env;
        if (isUnpacked(lhsp)) {
            std::vector<SLVal> dst;
            std::vector<SExpr> src;
            if (!arrayAssignParts(lhsp, rhsp, env, dst, src)) return;
            for (size_t k = 0; k < dst.size(); ++k) {
                const SExpr rhs = materialize(resize(src[k], dst[k].width, false));
                if (dst[k].memVarp || dst[k].memDynamic) {
                    errNode(ap, "continuous assign with dynamic array index unsupported");
                    return;
                }
                if (rhs.text != dst[k].text) addAssign(dst[k].text, rhs, dst[k].refs);
            }
            return;
        }
        const SLVal lv = lowerLValue(lhsp, env);
        if (!lv.ok) return;
        const SExpr rhs = lowerExpr(rhsp, env);
        if (lv.memVarp) {
            errNode(ap, "continuous assign into memory array unsupported");
            return;
        }
        if (lv.memDynamic) {
            errNode(ap, "continuous assign with dynamic array index unsupported");
            return;
        }
        if (rhs.text != lv.text) addAssign(lv.text, rhs, lv.refs);
    }

    // A parameter value as Verilog text: a string literal keeps its quotes
    // (Verilator packs "7SERIES" into a 56-bit number but remembers where it
    // came from), everything else as Verilator prints it (256'h.., 20.0, 32'sh1)
    static std::string paramText(const AstConst* kp) {
        const V3Number& num = kp->num();
        if (num.isString()) return num.ascii(true, true);
        if (num.isFromString() && num.width() % 8 == 0 && !num.isFourState()) {
            std::string str;
            for (int b = num.width() - 8; b >= 0; b -= 8) {
                int ch = 0;
                for (int k = 0; k < 8; ++k)
                    if (num.bitIs1(b + k)) ch |= 1 << k;
                if (ch) str += static_cast<char>(ch);
            }
            return "\"" + str + "\"";
        }
        return num.ascii(true, true);
    }

    // ---- user module instance ----
    void lowerCell(AstCell* cp) {
        if (VN_IS(cp->modp(), Iface)) return;  // lowered to plain vars (StructIfaceLower)
        Env env;
        SItem it;
        it.kind = SItem::USERCELL;
        it.keep = true;
        it.prim
            = cp->modp() ? V3EmitStruct::cellTypeName(cp->modp()) : sanitizeName(cp->modName());
        it.inst = sanitizeName(m_genPrefix + cp->prettyName());
        // A black box keeps its parameters (RAMB INIT_*, MMCM settings): after
        // V3Param they live on the specialised module as parameter vars
        if (cp->modp() && V3EmitStruct::isBlackbox(cp->modp())) {
            for (AstNode* sp = cp->modp()->stmtsp(); sp; sp = sp->nextp()) {
                const AstVar* const vp = VN_CAST(sp, Var);
                if (!vp || !vp->isGParam()) continue;
                const AstConst* const kp = VN_CAST(vp->valuep(), Const);
                if (!kp) continue;
                it.params.emplace_back(vp->prettyName(), paramText(kp));
            }
        }
        for (AstPin* pinp = cp->pinsp(); pinp; pinp = VN_AS(pinp->nextp(), Pin)) {
            // positional connections are named __pinNumberN; the port is modVarp
            // sanitised as the port's own declaration is (declareVar)
            const std::string pinName
                = sanitizeName(pinp->modVarp() ? pinp->modVarp()->prettyName() : pinp->name());
            if (!pinp->exprp()) {
                SExpr dflt;
                for (AstNode* sp = cp->modp() ? cp->modp()->stmtsp() : nullptr; sp;
                     sp = sp->nextp()) {
                    AstAssign* const asp = portDefaultp(sp);
                    if (asp && VN_AS(asp->lhsp(), VarRef)->varp() == pinp->modVarp())
                        dflt = lowerExpr(asp->rhsp(), env);
                }
                pinIn(it, pinName, dflt);
                continue;
            }
            AstNodeExpr* const ep = VN_CAST(pinp->exprp(), NodeExpr);
            if (!ep) continue;
            const bool isOut = pinp->modVarp() && pinp->modVarp()->direction().isWritable();
            if (isUnpacked(ep) && pinp->modVarp()
                && !arraysAlign(ep->dtypep(), pinp->modVarp()->dtypep())) {
                errNode(pinp, "array on pin " + pinName + " has another shape or direction");
                continue;
            }
            if (const AstVarRef* const pvp = VN_CAST(ep, VarRef)) {
                // a port array goes straight on to the child's
                const auto pit = m_mems.find(pvp->varp());
                if (pit != m_mems.end() && pit->second.isPort) {
                    if (isOut) {
                        pinOut(it, pinName, pit->second.name, {});
                    } else {
                        pinIn(it, pinName, identExpr(pit->second.name, pit->second.dataWidth));
                    }
                    continue;
                }
            }
            if (isUnpacked(ep)) {
                // .PIN(x) or .PIN(x[i]) with an array: an array of wires for the pin, joined to
                // its elements
                std::vector<ArrayDim> dims = arrayDims(ep->dtypep());
                int n = 1;
                for (const ArrayDim& d : dims) n *= d.size;
                int ew = 0;
                {
                    int depth, lo;
                    ew = unpackedOf(ep->dtypep(), depth, lo)->width();
                }
                SDecl d;
                d.name = newName("pinarr");
                d.width = ew;
                d.dir = VDirection::NONE;
                d.unpacked = " [0:" + std::to_string(n - 1) + "]";
                m_decls.push_back(d);
                m_widths[d.name] = ew;
                const auto el = [&](int k) { return d.name + "[" + std::to_string(k) + "]"; };
                if (isOut) {
                    std::vector<SLVal> dst;
                    if (!arrayTargets(ep, env, dst) || static_cast<int>(dst.size()) != n) {
                        errNode(pinp, "unsupported output pin connection");
                        continue;
                    }
                    pinOut(it, pinName, d.name, {});
                    for (int k = 0; k < n; ++k) {
                        if (dst[k].memVarp || dst[k].memDynamic) {
                            errNode(pinp, "unsupported output pin connection");
                            break;
                        }
                        SExpr e;
                        e.text = el(k);
                        e.width = ew;
                        e.refs = {d.name};
                        addAssign(dst[k].text, e, dst[k].refs);
                    }
                } else {
                    std::vector<SExpr> src;
                    if (!arrayElems(ep, env, src) || static_cast<int>(src.size()) != n) {
                        errNode(pinp, "unsupported input pin connection");
                        continue;
                    }
                    for (int k = 0; k < n; ++k) addAssign(el(k), materialize(src[k]), {d.name});
                    SExpr e;
                    e.text = d.name;
                    e.width = ew;
                    e.refs = {d.name};
                    pinIn(it, pinName, e);
                }
                continue;
            }
            if (isOut) {
                SLVal lv;
                if (!VN_IS(ep, Concat)) lv = lowerLValue(ep, env);
                if (lv.ok && !lv.memVarp && !lv.memDynamic) {
                    pinOut(it, pinName, lv.text, lv.refs);
                } else if (VN_IS(ep, Concat)) {
                    // .PIN({a[9], b[3:0]}): the pin drives a wire, the parts take slices
                    std::vector<AstNodeExpr*> parts;
                    flattenConcat(ep, parts);
                    const SExpr w = newWire(ep->width());
                    pinOut(it, pinName, w.text, {});
                    int lo = ep->width();
                    for (AstNodeExpr* const pp : parts) {
                        lo -= pp->width();
                        const SLVal plv = lowerLValue(pp, env);
                        if (!plv.ok || plv.memVarp || plv.memDynamic) {
                            errNode(pp, "unsupported output pin connection part");
                            continue;
                        }
                        addAssign(plv.text, sliceOf(w, lo, pp->width()), plv.refs);
                    }
                } else {
                    errNode(pinp, "unsupported output pin connection");
                }
            } else {
                const SExpr e = lowerExpr(ep, env);
                pinIn(it, pinName, e);
            }
        }
        m_items.push_back(it);
    }

    //------------------------------------------------------------------
    // Always-block classification (sv_tran_struct classify_always_block)

    // predicate_signal: v | !v | v == K | v != K  -> v
    static const AstVar* predicateVar(AstNodeExpr* condp) {
        if (const AstVarRef* const vp = VN_CAST(condp, VarRef)) return vp->varp();
        if (const AstNodeUniop* const up = VN_CAST(condp, NodeUniop)) {
            if (VN_IS(up, Not) || VN_IS(up, LogNot)) {
                if (const AstVarRef* const vp = VN_CAST(up->lhsp(), VarRef)) return vp->varp();
            }
        }
        if (const AstNodeBiop* const bp = VN_CAST(condp, NodeBiop)) {
            if (VN_IS(bp, Eq) || VN_IS(bp, Neq)) {
                if (VN_IS(bp->rhsp(), Const)) {
                    if (const AstVarRef* const vp = VN_CAST(bp->lhsp(), VarRef)) return vp->varp();
                }
                if (VN_IS(bp->lhsp(), Const)) {
                    if (const AstVarRef* const vp = VN_CAST(bp->rhsp(), VarRef)) return vp->varp();
                }
            }
        }
        return nullptr;
    }
    static bool assignsOnlyConstants(AstNode* nodep) {
        if (!nodep) return false;
        bool any = false;
        for (; nodep; nodep = nodep->nextp()) {
            if (const AstNodeAssign* const ap = VN_CAST(nodep, NodeAssign)) {
                if (!VN_IS(ap->rhsp(), Const)) return false;
                any = true;
            } else if (const AstBegin* const bp = VN_CAST(nodep, Begin)) {
                if (!assignsOnlyConstants(bp->stmtsp())) return false;
                any = true;
            } else {
                return false;
            }
        }
        return any;
    }
    // Walk the top-level if/else-if chain (or the folded ternary form) and
    // collect (reset var, condition expr) pairs in source order.
    struct ResetLink final {
        const AstVar* varp;
        AstNodeExpr* condp;
        bool negated;  // reset branch is the ELSE of condp (V3Const swapped `if (!rst)`)
    };
    // `r & x`, `~r & x`, `r | x` or `~r | x` (either operand order), 1 bit wide:
    // what V3Const leaves of a 1-bit register's `if (r) q <= C; else q <= x;`.
    // rvp is r, rneg whether it appears inverted, xp the other operand.
    static bool foldedResetGate(AstNodeExpr* ep, AstVarRef*& rvp, bool& rneg, bool& isAnd,
                                AstNodeExpr** xpp = nullptr) {
        if (!ep || ep->width() != 1 || !(VN_IS(ep, And) || VN_IS(ep, Or))) return false;
        AstNodeBiop* const bp = VN_AS(ep, NodeBiop);
        isAnd = VN_IS(ep, And);
        for (int side = 0; side < 2; ++side) {
            AstNodeExpr* const rp = side ? bp->rhsp() : bp->lhsp();
            rneg = false;
            rvp = VN_CAST(rp, VarRef);
            if (!rvp && (VN_IS(rp, Not) || VN_IS(rp, LogNot))) {
                rvp = VN_CAST(VN_AS(rp, NodeUniop)->lhsp(), VarRef);
                rneg = true;
            }
            if (rvp && rvp->width() == 1) {
                if (xpp) *xpp = side ? bp->lhsp() : bp->rhsp();
                return true;
            }
        }
        return false;
    }
    static void collectResetChain(AstNode* nodep, std::vector<ResetLink>& out) {
        if (!nodep) return;
        if (const AstBegin* const bp = VN_CAST(nodep, Begin)) {
            collectResetChain(bp->stmtsp(), out);
            return;
        }
        if (AstIf* const ip = VN_CAST(nodep, If)) {
            const AstVar* const v = predicateVar(ip->condp());
            if (!v) return;
            if (assignsOnlyConstants(ip->thensp())) {
                out.push_back({v, ip->condp(), false});
                collectResetChain(ip->elsesp(), out);
            } else if (assignsOnlyConstants(ip->elsesp())) {
                out.push_back({v, ip->condp(), true});
                collectResetChain(ip->thensp(), out);
            }
            return;
        }
        if (const AstNodeAssign* const ap = VN_CAST(nodep, NodeAssign)) {
            AstNodeExpr* ep = ap->rhsp();
            // a 1-bit `if (!rst) q <= C; else q <= x;` that V3Const folded to a gate
            AstVarRef* rvp = nullptr;
            bool rneg = false, isAnd = false;
            if (foldedResetGate(ep, rvp, rneg, isAnd)) {
                // And(r, x) / Or(~r, x) reset while r is 0: the else of `r`
                out.push_back({rvp->varp(), rvp, isAnd != rneg});
                return;
            }
            while (AstCond* const cp = VN_CAST(ep, Cond)) {
                const AstVar* const v = predicateVar(cp->condp());
                if (!v) break;
                if (VN_IS(cp->thenp(), Const)) {
                    out.push_back({v, cp->condp(), false});
                    ep = cp->elsep();
                } else if (VN_IS(cp->elsep(), Const)) {
                    out.push_back({v, cp->condp(), true});
                    ep = cp->thenp();
                } else {
                    break;
                }
            }
        }
    }

    enum class BlockKind : uint8_t { COMB, SEQ, LATCH, CONT, UNSYNTH };

    struct Classification final {
        BlockKind kind = BlockKind::UNSYNTH;
        const AstVar* clockp = nullptr;
        AstNodeExpr* clockExprp = nullptr;  // clock that is not a plain signal (posedge v[k])
        bool negedge = false;
        bool hasRst = false;
        bool rstAsync = false;
        const AstVar* rstVarp = nullptr;
        AstNodeExpr* rstCondp = nullptr;
        bool rstNegated = false;
        std::string reason;
        bool neverFires = false;  // an edge on a constant: the block can be dropped safely
    };

    // posedge v[k]: a one-bit constant select of a signal, as V3Const leaves a
    // generate loop's lane_clk[g] or a vector's bit
    static bool isBitOfSignal(const AstNodeExpr* ep) {
        if (!ep || ep->width() != 1) return false;
        if (const AstSel* const sp = VN_CAST(ep, Sel)) {
            return VN_IS(sp->fromp(), VarRef) && VN_IS(sp->lsbp(), Const);
        }
        if (const AstArraySel* const ap = VN_CAST(ep, ArraySel)) {
            return VN_IS(ap->fromp(), VarRef) && VN_IS(ap->bitp(), Const);
        }
        return false;
    }

    Classification classify(AstAlways* ap) {
        Classification c;
        switch (ap->keyword()) {
        case VAlwaysKwd::CONT_ASSIGN: c.kind = BlockKind::CONT; return c;
        case VAlwaysKwd::ALWAYS_COMB: c.kind = BlockKind::COMB; return c;
        case VAlwaysKwd::ALWAYS_LATCH: c.kind = BlockKind::LATCH; return c;
        default: break;
        }
        // An edge is a plain signal (var set) or a one-bit select of one,
        // posedge v[k] (var null, the select in exprs): a bit of a vector or
        // array can clock a register but is never matched as a reset.
        std::vector<std::pair<const AstVar*, bool>> edges;  // (var, negedge)
        std::vector<AstNodeExpr*>
            edgeExprs;  // parallel to edges: the item when not a plain signal
        size_t constEdges = 0;
        if (AstSenTree* const stp = ap->sentreep()) {
            for (AstSenItem* ip = stp->sensesp(); ip; ip = VN_AS(ip->nextp(), SenItem)) {
                const AstVarRef* const vrp = VN_CAST(ip->sensp(), VarRef);
                if (ip->edgeType() == VEdgeType::ET_POSEDGE
                    || ip->edgeType() == VEdgeType::ET_NEGEDGE) {
                    const bool neg = ip->edgeType() == VEdgeType::ET_NEGEDGE;
                    if (vrp) {
                        edges.emplace_back(vrp->varp(), neg);
                        edgeExprs.push_back(nullptr);
                    } else if (isBitOfSignal(ip->sensp())) {
                        edges.emplace_back(nullptr, neg);
                        edgeExprs.push_back(ip->sensp());
                    } else if (VN_IS(ip->sensp(), Const)) {
                        // a tied-off clock: no edge ever comes from it, but an async
                        // set/reset beside it still acts (an RS flip-flop), so it is
                        // kept as a clock tied to its constant
                        edges.emplace_back(nullptr, neg);
                        edgeExprs.push_back(ip->sensp());
                        ++constEdges;
                    } else {
                        c.reason = "edge-sensitive item that is not a signal or a bit of one";
                        return c;
                    }
                }  // a level-sensitive item is not an edge
            }
        }
        const bool isFf = ap->keyword() == VAlwaysKwd::ALWAYS_FF;
        if (edges.empty()) {
            if (!isFf) {
                c.kind = BlockKind::COMB;  // always @(a or b), always @*
            } else {
                c.reason = "always_ff with no edge-triggered signal";
            }
            return c;
        }
        if (constEdges == edges.size()) {
            // every edge is a constant: nothing can ever trigger the block
            c.reason = "every edge is of a constant (the block never fires)";
            c.neverFires = true;
            return c;
        }
        std::vector<ResetLink> bodyResets;
        collectResetChain(ap->stmtsp(), bodyResets);
        if (edges.size() == 1) {
            c.kind = BlockKind::SEQ;
            c.clockp = edges[0].first;
            c.clockExprp = edgeExprs[0];
            c.negedge = edges[0].second;
            // One edge: reset (if any) is synchronous, taken from the body chain
            for (const ResetLink& r : bodyResets) {
                if (!c.clockp || r.varp != c.clockp) {
                    c.hasRst = true;
                    c.rstAsync = false;
                    c.rstVarp = r.varp;
                    c.rstCondp = r.condp;
                    c.rstNegated = r.negated;
                    break;
                }
            }
            return c;
        }
        // Two or more edges: async controls are the body-chain signals that
        // are also edges; the clock is the single remaining edge.
        std::vector<ResetLink> asyncResets;
        for (const ResetLink& r : bodyResets) {
            for (const auto& e : edges) {
                if (e.first && e.first == r.varp) {
                    asyncResets.push_back(r);
                    break;
                }
            }
        }
        std::vector<std::pair<const AstVar*, bool>> clocks;
        std::vector<AstNodeExpr*> clockExprs;
        for (size_t i = 0; i < edges.size(); ++i) {
            bool isRst = false;
            for (const ResetLink& r : asyncResets)
                isRst |= edges[i].first && r.varp == edges[i].first;
            if (!isRst) {
                clocks.push_back(edges[i]);
                clockExprs.push_back(edgeExprs[i]);
            }
        }
        if (clocks.size() == 1 && !asyncResets.empty()) {
            c.kind = BlockKind::SEQ;
            c.clockp = clocks[0].first;
            c.clockExprp = clockExprs[0];
            c.negedge = clocks[0].second;
            c.hasRst = true;
            c.rstAsync = true;
            c.rstVarp = asyncResets[0].varp;
            c.rstCondp = asyncResets[0].condp;
            c.rstNegated = asyncResets[0].negated;
            for (size_t i = 1; i < asyncResets.size(); ++i) {
                warn("set/reset FF: secondary async control '" + varName(asyncResets[i].varp)
                     + "' recognised but not wired into the register cell");
            }
            return c;
        }
        c.reason = "multi-edge always block but body has no reset-style chain";
        return c;
    }

    //------------------------------------------------------------------
    // Always block lowering

    void lowerAlways(AstAlways* ap) {
        const Classification cls = classify(ap);
        if (cls.kind == BlockKind::CONT) {
            for (AstNode* sp = ap->stmtsp(); sp; sp = sp->nextp()) {
                if (AstAssignW* const wp = VN_CAST(sp, AssignW)) {
                    lowerContAssign(wp);
                } else {
                    warnNode(sp, "unexpected statement in continuous assign");
                }
            }
            return;
        }
        if (cls.kind == BlockKind::UNSYNTH) {
            if (cls.neverFires) {
                // Nothing can trigger the block, so its registers keep the
                // declaration values the declaration pass already emitted.
                // The netlist is complete: a note, not a loss.
                warnNode(ap, "always block dropped: " + cls.reason);
                std::cerr << "%Warning-STRUCT: " << ap->fileline()->ascii()
                          << ": always block dropped: " << cls.reason << "\n";
            } else {
                warnNode(ap, "unsynthesizable always block: " + cls.reason);
                // The block's registers would be dropped and their loads left
                // floating: stop here rather than hand a gutted netlist to P&R.
                ap->v3error("Synthesis would drop this always block: " << cls.reason);
            }
            SItem it;
            it.kind = SItem::COMMENT;
            it.text = std::string{"/* "}
                      + (cls.neverFires ? "always block never fires: "
                                        : "unsynthesizable always block: ")
                      + cls.reason + " */";
            it.keep = true;
            m_items.push_back(it);
            return;
        }
        VL_RESTORER(m_seq);
        VL_RESTORER(m_latch);
        VL_RESTORER(m_comb);
        VL_RESTORER(m_alwaysComb);
        VL_RESTORER(m_alwaysp);
        VL_RESTORER_COPY(m_clk);
        VL_RESTORER(m_negedge);
        VL_RESTORER(m_hasRst);
        VL_RESTORER(m_rstAsync);
        VL_RESTORER_COPY(m_rst);
        VL_RESTORER_COPY(m_rstRaw);
        VL_RESTORER(m_rstNegated);
        VL_RESTORER(m_rstVarp);
        VL_RESTORER(m_rstCondp);
        m_seq = cls.kind == BlockKind::SEQ;
        m_latch = cls.kind == BlockKind::LATCH;
        m_comb = cls.kind == BlockKind::COMB;
        m_alwaysComb = ap->keyword() == VAlwaysKwd::ALWAYS_COMB;
        m_alwaysp = ap;
        m_hasRst = false;
        m_rstAsync = false;
        m_rstVarp = nullptr;
        m_rstCondp = nullptr;
        m_pathCond.clear();
        m_regsInBlock.clear();
        m_blockWrites.clear();
        m_loopIdxKeys.clear();
        ++m_alwaysSeq;
        Env env;
        if (m_seq) {
            m_clk = cls.clockExprp ? materialize(lowerExpr(cls.clockExprp, env))
                                   : identExpr(varName(cls.clockp), 1);
            m_negedge = cls.negedge;
            if (cls.hasRst) {
                m_hasRst = true;
                m_rstAsync = cls.rstAsync;
                m_rstVarp = cls.rstVarp;
                m_rstCondp = cls.rstCondp;
                SExpr r = toBool(lowerExpr(cls.rstCondp, env));
                m_rstRaw = materialize(r);
                m_rstNegated = cls.rstNegated;
                if (cls.rstNegated) r = notBit(r);
                m_rst = materialize(r);
            }
        }
        lowerStmts(ap->stmtsp(), env);
        finishBlock(env);
        if (m_seq && m_report) reportRegisters(cls);
    }

    // The bits of `key` this block assigned, coalesced, as (lo, hi); all of
    // them when nothing was recorded (keys set outside setKey)
    std::vector<std::pair<int, int>> writtenIntervals(const std::string& key, int width) const {
        const auto it = m_blockWrites.find(key);
        if (it == m_blockWrites.end()) return {{0, width}};
        std::vector<std::pair<int, int>> v = it->second;
        std::sort(v.begin(), v.end());
        std::vector<std::pair<int, int>> out;
        for (const auto& lw : v) {
            const int lo = lw.first;
            const int hi = std::min(width, lw.first + lw.second);
            if (!out.empty() && lo <= out.back().second) {
                out.back().second = std::max(out.back().second, hi);
            } else {
                out.emplace_back(lo, hi);
            }
        }
        return out;
    }

    // `q <= d` where d is a memory read port the register can be the synchronous output of:
    // record it as that port's register (re-emitted from m_deferred if it cannot be)
    bool absorbSyncRead(const std::string& q, const std::vector<std::string>& qRefs,
                        const SExpr& d, const SExpr& en,
                        const std::vector<std::pair<std::string, bool>>& enPath, int width) {
        const auto rp = d.isIdent ? m_readPorts.find(d.text) : m_readPorts.end();
        if (rp == m_readPorts.end()) return false;
        SMem& m = m_mems.at(rp->second.first);
        if (m.sync.size() < m.readIdx.size()) m.sync.resize(m.readIdx.size());
        SMem::SyncRead& sr = m.sync[rp->second.second];
        if (sr.used) return false;
        sr.used = true;
        sr.en = en;
        sr.path = enPath;
        sr.q = q;
        sr.qRefs = qRefs;
        sr.clk = m_clk;
        m.clk = m_clk;
        m_deferred.push_back({q, qRefs, d, en, m_clk, width, m_negedge});
        return true;
    }

    // Emit the block's final values as registers / latches / assigns
    void finishBlock(Env& env) {
        foldPending(env, nullptr);
        // A variable written both whole and in slices gets one register
        std::unordered_set<std::string> absorbedSlices;
        for (const std::string& key : env.order) {
            if (key.find('[') != std::string::npos || !env.next.count(key)) continue;
            const std::string pfx = key + "[";
            bool any = false;
            for (auto it = env.next.lower_bound(pfx);
                 it != env.next.end() && it->first.compare(0, pfx.size(), pfx) == 0; ++it) {
                absorbedSlices.insert(it->first);
                any = true;
            }
            if (any) env.next[key] = assembleFromMap(key, env.next[key], env.next);
        }
        for (const std::string& key : env.order) {
            if (!env.next.count(key) || absorbedSlices.count(key)) continue;
            const SExpr val = env.next[key];
            if (val.text == key) continue;  // hold
            const int width = widthOfKey(key);
            const std::vector<std::string> qRefs = keyRefs(key);
            // Overlapping slice writes were folded into the whole variable
            // (setKey), the bits it did not write read back from the net.
            // The block still drives only the bits it wrote: the rest have
            // their own drivers (one lane per generate iteration)
            if (!m_latch && key.find('[') == std::string::npos) {
                const std::vector<std::pair<int, int>> cov = writtenIntervals(key, width);
                if (!(cov.size() == 1 && cov[0].first == 0 && cov[0].second == width)) {
                    SExpr d = val;
                    SExpr en = constExpr(1, 1);
                    if (m_seq) {  // `if (en) q <= d;` over the whole: keep the enable
                        const auto mit = m_muxes.find(d.text);
                        if (mit != m_muxes.end() && mit->second.in0.text == key
                            && mit->second.sel.isIdent) {
                            en = mit->second.sel;
                            d = mit->second.in1;
                        }
                    }
                    const SExpr whole = materialize(d);
                    for (const auto& lh : cov) {
                        const int lo = lh.first;
                        const int w = lh.second - lh.first;
                        const std::string sub
                            = key + "[" + std::to_string(lo) + "+:" + std::to_string(w) + "]";
                        const SExpr part = sliceOf(whole, lo, w);
                        if (m_seq) {
                            genDff(sub, keyRefs(sub), part, en, w, 0, false);
                        } else {
                            addAssign(sub, part, keyRefs(sub));
                        }
                    }
                    continue;
                }
            }
            if (m_seq) {
                SExpr d = val;
                SExpr en = constExpr(1, 1);
                std::vector<std::pair<std::string, bool>> enPath;
                // `q <= rst ? C : x`  -> the register's reset pin / RESET_VAL
                uint64_t resetVal = 0;
                bool useRst = false;
                bool haveEn = false;
                if (m_hasRst) {
                    const auto rit = m_muxes.find(d.text);
                    if (rit != m_muxes.end() && rit->second.sel.text == m_rst.text
                        && rit->second.in1.hasVal) {
                        resetVal = rit->second.in1.val;
                        d = rit->second.in0;
                        useRst = true;
                    } else if (rit != m_muxes.end() && rit->second.sel.text == m_rst.text
                               && rit->second.in1.text == key) {
                        // The reset branch does not assign this register, so it
                        // holds while the reset is active: no reset pin, but the
                        // write must still be gated by !rst (spimemio's obuffer).
                        d = rit->second.in0;
                        en = materialize(notBit(m_rst));
                        enPath.emplace_back(m_rst.text, true);
                        haveEn = true;
                    } else if (rit != m_muxes.end() && m_rstNegated
                               && rit->second.sel.text == m_rstRaw.text
                               && rit->second.in0.hasVal) {
                        // `q <= rst_n ? x : C`: the reset is the mux's other arm
                        resetVal = rit->second.in0.val;
                        d = rit->second.in1;
                        useRst = true;
                    } else if (rit != m_muxes.end() && m_rstNegated
                               && rit->second.sel.text == m_rstRaw.text
                               && rit->second.in0.text == key) {
                        d = rit->second.in1;
                        en = m_rstRaw;
                        enPath.emplace_back(m_rstRaw.text, false);
                        haveEn = true;
                    }
                }
                // `if (en) q <= d;` -> dff_en with EN; nested holds
                // (`if (en) if (we) ... else q <= d;`) fold into one enable
                for (int level = 0; level < 4; ++level) {
                    const auto mit = m_muxes.find(d.text);
                    if (mit == m_muxes.end()) break;
                    SExpr lvlEn;
                    if (mit->second.in0.text == key
                        && (level > 0 || haveEn || mit->second.sel.isIdent)) {
                        lvlEn = mit->second.sel;
                        enPath.emplace_back(mit->second.sel.text, false);
                        d = mit->second.in1;
                    } else if (mit->second.in1.text == key) {
                        // hold in the taken branch: enable is the inverted select
                        lvlEn = materialize(notBit(mit->second.sel));
                        enPath.emplace_back(mit->second.sel.text, true);
                        d = mit->second.in0;
                    } else {
                        break;
                    }
                    en = !haveEn ? lvlEn : materialize(andBits(en, lvlEn));
                    haveEn = true;
                }
                // A synchronous reset the block's classification did not take as
                // its reset: one written after the assignments (`q <= x; ...
                // if (rst) q <= 0;`, Vivado's macc example) or on a condition of
                // its own.  `q <= c ? K : x` goes on the register's reset pin
                // (FDRE / FDSE have one for free; a mux costs a LUT per bit).
                // Inside an enable the reset only fires with it: rst = c & en.
                // Not when the other arm is a block RAM read, which the read
                // port absorbs below.
                SExpr ownRst;
                bool useOwnRst = false;
                if (!useRst && !m_rstAsync) {
                    const auto mit = m_muxes.find(d.text);
                    if (mit != m_muxes.end()) {
                        const MuxInfo mx = mit->second;
                        const auto isRead = [&](const SExpr& e) {
                            if (e.isIdent && m_readPorts.count(e.text)) return true;
                            const auto it2 = m_muxes.find(e.text);
                            return it2 != m_muxes.end()
                                   && ((it2->second.in0.isIdent
                                        && m_readPorts.count(it2->second.in0.text))
                                       || (it2->second.in1.isIdent
                                           && m_readPorts.count(it2->second.in1.text)));
                        };
                        if (mx.in1.hasVal && !mx.in0.hasVal && mx.in0.text != key
                            && !isRead(mx.in0)) {
                            resetVal = mx.in1.val;
                            ownRst = mx.sel;
                            d = mx.in0;
                            useOwnRst = true;
                        } else if (mx.in0.hasVal && !mx.in1.hasVal && mx.in1.text != key
                                   && !isRead(mx.in1)) {
                            resetVal = mx.in0.val;
                            ownRst = materialize(notBit(mx.sel));
                            d = mx.in1;
                            useOwnRst = true;
                        }
                        if (useOwnRst) {
                            if (!(en.hasVal && en.val)) ownRst = materialize(andBits(ownRst, en));
                            useRst = true;
                        }
                    }
                }
                // `if (we) q <= wd; else q <= mem[a];` -- a write-first port (LiteX's
                // L2 cache, LiteEth's buffers).  Nonblocking, mem[a] is the old word,
                // so the read is a read-first synchronous port with the same enable,
                // and the other arm goes back outside it from registered copies of
                // the select and its value.
                if (!useRst) {
                    const auto mit = m_muxes.find(d.text);
                    const bool isMux = mit != m_muxes.end();
                    const bool rd0 = isMux && mit->second.in0.isIdent
                                     && m_readPorts.count(mit->second.in0.text);
                    const bool rd1 = isMux && mit->second.in1.isIdent
                                     && m_readPorts.count(mit->second.in1.text);
                    if (rd0 != rd1) {
                        const SExpr sel = mit->second.sel;
                        const SExpr rd = rd0 ? mit->second.in0 : mit->second.in1;
                        const SExpr other = rd0 ? mit->second.in1 : mit->second.in0;
                        const auto& port = m_readPorts.at(rd.text);
                        SMem& m = m_mems.at(port.first);
                        if (m.sync.size() < m.readIdx.size()) m.sync.resize(m.readIdx.size());
                        SMem::SyncRead& sr = m.sync[port.second];
                        if (!sr.used) {
                            const std::string raw = sanitizeName(key) + "__rd";
                            declWire(raw, width);
                            sr.used = true;
                            sr.en = en;
                            sr.path = enPath;
                            sr.q = raw;
                            sr.qRefs = {raw};
                            sr.clk = m_clk;
                            m.clk = m_clk;
                            m_deferred.push_back({raw, {raw}, rd, en, m_clk, width, m_negedge});
                            const SExpr selQ = newWire(1);
                            genDff(selQ.text, {selQ.text}, sel, en, 1, 0, false);
                            const SExpr otherQ = newWire(width);
                            genDff(otherQ.text, {otherQ.text}, other, en, width, 0, false);
                            SExpr rawE = identExpr(raw, width);
                            rawE.refs = {raw};
                            addAssign(
                                key, genMux(selQ, rd0 ? rawE : otherQ, rd0 ? otherQ : rawE, width),
                                qRefs);
                            continue;
                        }
                    }
                }
                // `if (re) q <= {m1[a], m0[a]};`: a register per part, so that each
                // memory read in it can be its memory's synchronous read port
                const auto cit = d.isIdent ? m_concats.find(d.text) : m_concats.end();
                if (!useRst && cit != m_concats.end() && key.find('[') == std::string::npos
                    && std::any_of(cit->second.begin(), cit->second.end(),
                                   [&](const SExpr& p) { return m_readPorts.count(p.text); })) {
                    int lo = width;
                    for (const SExpr& part : cit->second) {
                        lo -= part.width;
                        const std::string sub = key + "[" + std::to_string(lo)
                                                + "+:" + std::to_string(part.width) + "]";
                        if (!absorbSyncRead(sub, keyRefs(sub), part, en, enPath, part.width))
                            genDff(sub, keyRefs(sub), part, en, part.width, 0, false);
                    }
                    continue;
                }
                // `if (re) q <= mem[a];` with no reset -> a synchronous read
                // port whose output register is the BRAM's own
                if (!useRst && absorbSyncRead(key, qRefs, d, en, enPath, width)) continue;
                genDff(key, qRefs, d, en, width, resetVal, useRst, useOwnRst ? &ownRst : nullptr);
            } else if (m_latch || m_comb) {
                std::map<std::string, HoldSplit> memo;
                const HoldSplit hs = splitHold(val, key, memo);
                if (m_loopIdxKeys.count(key)) {
                    // A loop index only assigned on some paths (a loop under an if, or
                    // inside another loop) holds nothing: its uses are already unrolled
                    addAssign(key, hs.d, qRefs);
                } else if (hs.holds && m_alwaysComb && m_procLocalNames.count(rootIdent(key))) {
                    // A variable declared in a begin block inside the always_comb and
                    // assigned only where that block runs is a temporary of that block:
                    // nothing outside can read it, so the paths that skip the block hold
                    // nothing that matters
                    addAssign(key, hs.d, qRefs);
                } else if (!hs.holds) {
                    if (m_latch) {
                        warnNode(m_alwaysp, "always_latch assigns " + key
                                                + " on every path; no latch needed, emitted"
                                                  " as combinational logic");
                    }
                    addAssign(key, val, qRefs);
                } else if (m_alwaysComb) {
                    m_alwaysp->v3error("always_comb does not assign '"
                                       << key << "' on every path, so it would need a latch"
                                       << " (IEEE 1800-2023 9.2.2.2)\n"
                                       << m_alwaysp->warnMore()
                                       << "... Suggest assigning it on every path, or using"
                                          " always_latch");
                    addAssign(key, hs.d, qRefs);  // keep the netlist well formed
                } else {
                    if (m_comb) {
                        warnNode(m_alwaysp, "latch inferred for " + key
                                                + ": not assigned on every path of a"
                                                  " combinational always block");
                    }
                    genLatch(key, qRefs, materialize(hs.en), hs.d, width);
                }
            } else {
                addAssign(key, val, qRefs);
            }
        }
        m_blockWrites.clear();
    }

    // A combinational or latch block's final value for `key` split into where
    // the block assigns it (en) and what it assigns there (d).  The paths that
    // hold are the mux-tree leaves that are `key` itself (priorNext).
    struct HoldSplit final {
        SExpr en;  // 1 where the block assigns `key`
        SExpr d;  // value assigned where en is 1
        bool holds = false;  // some path keeps the old value
    };
    HoldSplit splitHold(const SExpr& v, const std::string& key,
                        std::map<std::string, HoldSplit>& memo) {
        if (v.text == key) return {constExpr(0, 1), v, true};
        const auto mit = m_muxes.find(v.text);
        if (mit == m_muxes.end()) return {constExpr(1, 1), v, false};
        const auto cit = memo.find(v.text);  // mux trees are DAGs
        if (cit != memo.end()) return cit->second;
        const MuxInfo mux = mit->second;  // copied: genMux below inserts into m_muxes
        const HoldSplit a = splitHold(mux.in0, key, memo);
        const HoldSplit b = splitHold(mux.in1, key, memo);
        HoldSplit r{constExpr(1, 1), v, false};
        if (a.holds || b.holds) {
            r.holds = true;
            if (a.en.hasVal && b.en.hasVal) {
                // Arms both const and different (equal would have merged): sel or !sel
                r.en = b.en.val ? mux.sel : notBit(mux.sel);
            } else {
                r.en = genMux(mux.sel, a.en, b.en, 1);
            }
            // Where an arm only holds, d is don't-care there: take the other arm
            const bool aOnlyHolds = a.en.hasVal && !a.en.val;
            const bool bOnlyHolds = b.en.hasVal && !b.en.val;
            r.d = aOnlyHolds ? b.d : bOnlyHolds ? a.d : genMux(mux.sel, a.d, b.d, v.width);
        }
        memo.emplace(v.text, r);
        return r;
    }

    // ---- memory transformations ahead of emission ----
    void declWire(const std::string& name, int width) {
        SDecl d;
        d.name = name;
        d.width = width;
        d.dir = VDirection::NONE;
        m_wires.push_back(d);
        m_widths[name] = width;
    }
    static std::string memRdName(const std::string& mem, size_t i) {
        return mem + "_rdata" + std::to_string(i + 1);
    }
    // A memory written in parts (byte lanes) becomes one memory per lane:
    // the boundaries of every write, each lane with its slice of each write
    // that covers it and of the initial image, and the read ports put back
    // together.  Returns true if `m` was replaced.
    bool splitLanes(SMem& m, std::vector<SMem*>& mems, std::deque<SMem>& store,
                    std::unordered_map<std::string, int>& rdUses) {
        bool partial = false;
        for (const SMem::Write& w : m.writes) {
            if (w.width && (w.lo != 0 || w.width != m.dataWidth)) partial = true;
        }
        if (!partial) return false;
        std::set<int> cuts{0, m.dataWidth};
        for (const SMem::Write& w : m.writes) {
            if (!w.width) continue;
            cuts.insert(w.lo);
            cuts.insert(std::min(w.lo + w.width, m.dataWidth));
        }
        const std::vector<int> b(cuts.begin(), cuts.end());
        std::vector<uint64_t> words;
        bool img = false;
        if (m.hasInitWords) {
            words = m.initWords;
            img = true;
        } else if (!m.initFile.empty()) {
            img = readHexWords(m.initFile, words);
            if (!img)
                v3error("memory " << m.name << ": cannot read " << m.initFile
                                  << " to split it into lanes");
        }
        if (img && m.dataWidth > 64)
            v3error("memory " << m.name << ": lanes of an initialised memory wider than 64 bits");
        const size_t nr = m.readIdx.size();
        // registered-output reads carry over to the lanes only if every lane can keep
        // them; a registered-address read does not stand in the way, as each lane
        // turns it into a synchronous read of its own (registeredAddressReads)
        bool absorb = nr > 0;
        for (size_t i = 0; i < nr && absorb; ++i) {
            const bool sync = i < m.sync.size() && m.sync[i].used;
            absorb = sync ? rdUses[memRdName(m.name, i)] == 0 : registeredAddress(m, i) != nullptr;
        }
        std::vector<SMem*> lanes;
        for (size_t k = 0; k + 1 < b.size(); ++k) {
            const int lo = b[k];
            const int w = b[k + 1] - b[k];
            store.emplace_back();
            SMem& L = store.back();
            L.name = m.name + "_lane" + std::to_string(k);
            L.depth = m.depth;
            L.dataWidth = w;
            L.addrWidth = m.addrWidth;
            L.lo = m.lo;
            L.readIdx = m.readIdx;
            L.clk = m.clk;
            L.anyWrite = m.anyWrite;
            for (const SMem::Write& wr : m.writes) {
                const int wlo = wr.width ? wr.lo : 0;
                const int ww = wr.width ? wr.width : m.dataWidth;
                if (lo < wlo || lo + w > wlo + ww) continue;
                SMem::Write x = wr;
                x.data = sliceOf(wr.data, lo - wlo, w);
                x.lo = 0;
                x.width = 0;
                L.writes.push_back(x);
            }
            if (L.writes.size() > 1) absorb = false;
            if (img) {
                L.hasInitWords = true;
                for (const uint64_t v : words) L.initWords.push_back(maskTo(v >> lo, w));
            }
            for (size_t i = 0; i < nr; ++i)
                rdUses[memRdName(L.name, i)] = rdUses[memRdName(m.name, i)];
            lanes.push_back(&L);
        }
        for (SMem* const lp : lanes) {
            SMem& L = *lp;
            L.sync.clear();
            if (absorb) {
                L.sync = m.sync;
                for (size_t i = 0; i < L.sync.size(); ++i) {
                    if (!L.sync[i].used) continue;
                    L.sync[i].q = L.name + "_q" + std::to_string(i + 1);
                    L.sync[i].qRefs = {L.sync[i].q};
                    declWire(L.sync[i].q, L.dataWidth);
                }
            }
            mems.push_back(lp);
        }
        auto concat = [&](const std::function<std::string(const SMem&)>& part) {
            SExpr e;
            e.text = "{";
            for (size_t k = lanes.size(); k-- > 0;) {
                const std::string t = part(*lanes[k]);
                e.text += t + (k ? ", " : "");
                e.refs.push_back(t);
            }
            e.text += "}";
            e.width = m.dataWidth;
            return e;
        };
        for (size_t i = 0; i < nr; ++i) {
            if (absorb && i < m.sync.size() && m.sync[i].used) {
                addAssign(m.sync[i].q, concat([&](const SMem& L) { return L.sync[i].q; }),
                          m.sync[i].qRefs);
                continue;
            }
            declWire(memRdName(m.name, i), m.dataWidth);
            addAssign(memRdName(m.name, i),
                      concat([&](const SMem& L) { return memRdName(L.name, i); }));
            // the output registers held back for absorption go back in
            if (i < m.sync.size() && m.sync[i].used) {
                for (const SDeferredDff& dd : m_deferred) {
                    if (dd.q != m.sync[i].q) continue;
                    SItem& it = addCell(dd.negedge ? "dffn_en" : "dff_en", newName("dff"));
                    it.params = {{"WIDTH", std::to_string(dd.width)},
                                 {"RESET_VAL", "0"},
                                 {"IS_ASYNC", "0"}};
                    pinIn(it, "clk", dd.clk);
                    it.pins.push_back({"rst", "1'b0"});
                    pinIn(it, "en", dd.en);
                    pinIn(it, "d", dd.d);
                    pinOut(it, "q", dd.q, dd.qRefs);
                }
            }
        }
        return true;
    }
    // `a_q <= a; ... = mem[a_q];` -- a read through an address register that
    // is always enabled and never reset -- is a synchronous read of `a`.  A
    // block RAM port reads the old word when the same cycle writes it, where
    // the registered address reads the new one, so the write-first result is
    // put back with a registered hit flag and write data.
    // The address register of read port `i` if it is a registered-address
    // read (see registeredAddressReads), else null
    const SItem* registeredAddress(const SMem& m, size_t i) const {
        if (i < m.sync.size() && m.sync[i].used) return nullptr;
        const SExpr& a = m.readIdx[i];
        if (!a.isIdent) return nullptr;
        const std::string one = constExpr(1, 1).text;
        for (const SItem& it : m_items) {
            if (it.kind != SItem::CELL || it.prim != "dff_en") continue;
            std::string q, en, rst, clkText;
            for (const SPin& p : it.pins) {
                if (p.name == "q") q = p.expr;
                if (p.name == "en") en = p.expr;
                if (p.name == "rst") rst = p.expr;
                if (p.name == "clk") clkText = p.expr;
            }
            if (q != a.text || en != one || rst != "1'b0") continue;
            for (const SMem::Write& w : m.writes) {
                if (w.clk.text != clkText) return nullptr;
            }
            return &it;
        }
        return nullptr;
    }
    void registeredAddressReads(SMem& m, std::unordered_map<std::string, int>& rdUses) {
        for (size_t i = 0; i < m.readIdx.size(); ++i) {
            const SItem* const dff = registeredAddress(m, i);
            if (!dff) continue;
            // Only into a memory whose reads all end up synchronous: the
            // primitives are all-synchronous or all-asynchronous, and an
            // asynchronous memory would read this port at the unregistered
            // address while `rdata` is also driven from the bypass below
            bool othersSync = true;
            for (size_t j = 0; j < m.readIdx.size(); ++j) {
                if (j != i && !(j < m.sync.size() && m.sync[j].used) && !registeredAddress(m, j))
                    othersSync = false;
            }
            if (!othersSync) continue;
            std::string clkText, dText;
            for (const SPin& p : dff->pins) {
                if (p.name == "clk") clkText = p.expr;
                if (p.name == "d") dText = p.expr;
            }
            SExpr clk = identExpr(clkText, 1);
            clk.refs = {rootIdent(clkText)};
            SExpr d;
            d.text = dText;
            d.width = m.readIdx[i].width;
            d.refs = dff->reads;
            d = materialize(d);
            const std::string q = m.name + "_aq" + std::to_string(i + 1);
            declWire(q, m.dataWidth);
            if (m.sync.size() < m.readIdx.size()) m.sync.resize(m.readIdx.size());
            SMem::SyncRead& sr = m.sync[i];
            sr.used = true;
            sr.en = constExpr(1, 1);
            sr.q = q;
            sr.qRefs = {q};
            sr.clk = clk;
            m.readIdx[i] = d;
            auto reg = [&](const SExpr& in, int width) {
                const SExpr o = newWire(width);
                SItem& it = addCell("dff_en", newName("dff"));
                it.params
                    = {{"WIDTH", std::to_string(width)}, {"RESET_VAL", "0"}, {"IS_ASYNC", "0"}};
                pinIn(it, "clk", clk);
                it.pins.push_back({"rst", "1'b0"});
                pinIn(it, "en", constExpr(1, 1));
                pinIn(it, "d", in);
                pinOut(it, "q", o.text);
                return o;
            };
            SExpr out = identExpr(q, m.dataWidth);
            out.refs = {q};
            for (const SMem::Write& w : m.writes) {
                const SExpr hit = materialize(
                    andBits(w.en, genBinary("comparator_eq", resize(w.idx, m.addrWidth, false),
                                            resize(d, m.addrWidth, false), m.addrWidth, 1)));
                out = genMux(reg(hit, 1), out, reg(w.data, m.dataWidth), m.dataWidth);
            }
            declWire(memRdName(m.name, i), m.dataWidth);
            addAssign(memRdName(m.name, i), out);
            rdUses[memRdName(m.name, i)] = 0;  // the primitive's output is `q` now
        }
    }
    // "base[lo+:w]" with a constant lo -> true
    static bool splitSliceKey(const std::string& key, std::string& base, int& lo, int& w) {
        const size_t b = key.find('[');
        if (b == std::string::npos) return false;
        const size_t p = key.find("+:", b);
        if (p == std::string::npos || key.back() != ']') return false;
        base = key.substr(0, b);
        char* endp = nullptr;
        lo = static_cast<int>(std::strtol(key.c_str() + b + 1, &endp, 10));
        if (endp != key.c_str() + p) return false;
        w = std::atoi(key.c_str() + p + 2);
        return w > 0;
    }
    // bits [lo+:w] of a value (which may need materialising)
    SExpr sliceOf(const SExpr& v, int lo, int w) {
        if (v.hasVal) return constExpr(maskTo(v.val >> lo, w), w);
        if (lo == 0 && w == v.width) return v;  // all of it (a scalar has no bit 0 to name)
        const SExpr m = materialize(v);
        SExpr e;
        e.text = w == 1
                     ? m.text + "[" + std::to_string(lo) + "]"
                     : m.text + "[" + std::to_string(lo + w - 1) + ":" + std::to_string(lo) + "]";
        e.width = w;
        e.refs = m.refs;
        return e;
    }
    // Apply the slice entries of `map` for `name` on top of `whole`
    SExpr assembleFromMap(const std::string& name, const SExpr& whole,
                          const std::map<std::string, SExpr>& map) {
        const std::string pfx = name + "[";
        std::vector<std::pair<int, std::pair<int, SExpr>>> slices;  // (lo, (w, value))
        for (auto it = map.lower_bound(pfx);
             it != map.end() && it->first.compare(0, pfx.size(), pfx) == 0; ++it) {
            std::string base;
            int lo, w;
            if (!splitSliceKey(it->first, base, lo, w)) continue;
            slices.emplace_back(lo, std::make_pair(w, it->second));
        }
        if (slices.empty()) return whole;
        std::sort(slices.begin(), slices.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        const SExpr base = materialize(whole);
        std::string text = "{";
        std::vector<std::string> refs;
        int pos = whole.width;
        bool first = true;
        auto piece = [&](const std::string& t, const std::vector<std::string>& r) {
            if (!first) text += ", ";
            first = false;
            text += t;
            addRefs(refs, r);
        };
        for (auto it = slices.rbegin(); it != slices.rend(); ++it) {
            const int lo = it->first;
            const int w = it->second.first;
            if (lo + w > pos) continue;
            if (lo + w < pos) {
                const SExpr gap = sliceOf(base, lo + w, pos - (lo + w));  // folds a constant base
                piece(gap.text, gap.refs);
            }
            const SExpr v = materialize(it->second.second);
            piece(v.text, v.refs);
            pos = lo;
        }
        if (pos > 0) {
            const SExpr tail = sliceOf(base, 0, pos);
            piece(tail.text, tail.refs);
        }
        text += "}";
        SExpr e;
        e.text = text;
        e.width = whole.width;
        e.refs = refs;
        const SExpr w = newWire(whole.width);
        addAssign(w.text, e);
        return w;
    }

    int widthOfKey(const std::string& key) const {
        // "x[lsb+:w]" -> w ; "x" -> width of x
        const size_t p = key.find("+:");
        if (p != std::string::npos) { return std::atoi(key.c_str() + p + 2); }
        return widthOf(rootIdent(key));
    }
    static std::vector<std::string> keyRefs(const std::string& key) {
        // identifiers inside the key's index expression (dynamic selects)
        std::vector<std::string> out;
        const size_t b = key.find('[');
        if (b == std::string::npos) return out;
        std::string cur;
        for (size_t i = b; i < key.size(); ++i) {
            const char c = key[i];
            if (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '$') {
                cur += c;
            } else {
                if (!cur.empty() && !std::isdigit(static_cast<unsigned char>(cur[0]))
                    && cur.find('\'') == std::string::npos)
                    out.push_back(cur);
                cur.clear();
            }
        }
        return out;
    }

    void reportRegisters(const Classification& cls) {
        if (m_regsInBlock.empty()) return;
        std::vector<std::pair<std::string, int>> regs = m_regsInBlock;
        std::sort(regs.begin(), regs.end());
        int total = 0;
        for (const auto& r : regs) total += r.second;
        std::cerr
            << "\nInferred memory devices in process\n"
            << "    in routine always_seq_" << m_alwaysSeq << " in module '"
            << m_modp->prettyName() << "'.\n"
            << "===============================================================================\n"
            << "| Register Name                | Type  | Width | Bus | MB | AR | AS | SR | SS | "
               "ST |\n"
            << "===============================================================================\n";
        for (const auto& r : regs) {
            std::cerr << "| " << std::left << std::setw(28) << r.first << " | Flop  | "
                      << std::right << std::setw(5) << r.second << " | " << std::setw(3)
                      << (r.second > 1 ? "Y" : "N") << " | -  | "
                      << (cls.hasRst && cls.rstAsync ? "Y" : "N") << "  | N  | "
                      << (cls.hasRst && !cls.rstAsync ? "Y" : "N") << "  | N  | N  |\n";
        }
        std::cerr
            << "===============================================================================\n"
            << "| Total inferred registers: " << std::setw(3) << regs.size()
            << "                                 Bits: " << std::setw(6) << total << " |\n"
            << "==============================================================================="
               "\n\n";
    }

    //------------------------------------------------------------------
    // Statements

    void lowerStmts(AstNode* nodep, Env& env) {
        for (; nodep; nodep = nodep->nextp()) {
            if (env.halted) return;
            lowerStmt(nodep, env);
        }
    }

    void lowerStmt(AstNode* nodep, Env& env) {
        if (AstNodeAssign* const ap = VN_CAST(nodep, NodeAssign)) {
            if (VN_IS(ap, AssignForce)) {
                warnNode(nodep, "force/release dropped");
                return;
            }
            const bool blocking = !VN_IS(ap, AssignDly);
            lowerAssign(ap->lhsp(), ap->rhsp(), blocking, env);
        } else if (AstIf* const ip = VN_CAST(nodep, If)) {
            lowerIf(ip, env);
        } else if (AstCase* const cp = VN_CAST(nodep, Case)) {
            lowerCase(cp, env);
        } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
            lowerStmts(bp->stmtsp(), env);
        } else if (AstLoop* const lp = VN_CAST(nodep, Loop)) {
            lowerLoop(lp, env);
        } else if (AstJumpBlock* const jp = VN_CAST(nodep, JumpBlock)) {
            m_jumpStack.push_back(jp);
            lowerStmts(jp->stmtsp(), env);
            m_jumpStack.pop_back();
            if (env.halted && env.haltTarget == jp) {
                env.halted = false;
                env.haltTarget = nullptr;
            }
            foldPending(env, jp);
        } else if (AstJumpGo* const gp = VN_CAST(nodep, JumpGo)) {
            env.halted = true;
            env.haltTarget = gp->blockp();
        } else if (AstStmtExpr* const sp = VN_CAST(nodep, StmtExpr)) {
            if (AstTaskRef* const tp = VN_CAST(sp->exprp(), TaskRef)) {
                inlineTask(tp, env);
            } else if (AstFuncRef* const fp = VN_CAST(sp->exprp(), FuncRef)) {
                inlineCall(fp, env, nullptr);
            } else if (VN_IS(sp->exprp(), CMethodHard) || VN_IS(sp->exprp(), MethodCall)) {
                warnNode(nodep, "method call dropped");
            } else {
                warnNode(nodep, "expression statement dropped");
            }
        } else if (VN_IS(nodep, Var) || VN_IS(nodep, Comment) || VN_IS(nodep, CReset)
                   || VN_IS(nodep, StmtPragma)) {
            // declarations / no-ops
        } else if (AstInitialAutomaticStmt* const iap = VN_CAST(nodep, InitialAutomaticStmt)) {
            lowerStmts(iap->stmtsp(), env);
        } else if (AstInitialStaticStmt* const isp = VN_CAST(nodep, InitialStaticStmt)) {
            // The initialiser of a static variable declared in the block runs once, before
            // time starts.  In a clocked block that variable is a register (reg old; old <= x;
            // if (old & ~x) ...): its default reset is the power-up value, not an assignment
            // of every clock, which would make every read of it a constant and drop the
            // register.
            bool onlyResets = m_seq;
            for (AstNode* sp = isp->stmtsp(); sp && onlyResets; sp = sp->nextp()) {
                const AstAssign* const ap = VN_CAST(sp, Assign);
                onlyResets = ap && VN_IS(ap->rhsp(), CReset);
            }
            if (!onlyResets) lowerStmts(isp->stmtsp(), env);
        } else if (VN_IS(nodep, Display) || VN_IS(nodep, Stop) || VN_IS(nodep, Finish)
                   || VN_IS(nodep, Delay) || VN_IS(nodep, NodeCoverOrAssert)
                   || VN_IS(nodep, PrintTimeScale) || VN_IS(nodep, TimeFormat)
                   || VN_IS(nodep, NodeReadWriteMem) || VN_IS(nodep, SFormat)
                   || VN_IS(nodep, FClose) || VN_IS(nodep, FFlush)) {
            warnNode(nodep, "non-synthesisable statement dropped");
        } else if (AstEventControl* const ep = VN_CAST(nodep, EventControl)) {
            warnNode(nodep, "event control dropped; body kept");
            lowerStmts(ep->stmtsp(), env);
        } else {
            nodep->v3error("Synthesis would drop this statement: unsupported "
                           << nodep->prettyTypeNameQ());
        }
    }

    // ---- assignment ----
    void lowerAssign(AstNodeExpr* lhsp, AstNodeExpr* rhsp, bool blocking, Env& env) {
        if (AstVarRef* const lvp = VN_CAST(lhsp, VarRef)) {
            if (lvp->varp()->isUsedLoopIdx()) m_loopIdxKeys.insert(varName(lvp->varp()));
        }
        if (isUnpacked(lhsp)) {
            std::vector<SLVal> dst;
            std::vector<SExpr> src;
            if (!arrayAssignParts(lhsp, rhsp, env, dst, src)) return;
            // every element is read before any is written: a <= b; with b overlapping a, or a swap
            for (SExpr& e : src) e = materialize(e);
            for (size_t k = 0; k < dst.size(); ++k) {
                assignTo(dst[k], materialize(resize(src[k], dst[k].width, false)), blocking, env);
            }
            return;
        }
        if (AstConcat* const cp = VN_CAST(lhsp, Concat)) {
            // {a, b} = rhs  ->  a = rhs[hi:..]; b = rhs[..:0]
            SExpr rhs = materialize(lowerExpr(rhsp, env));
            std::vector<AstNodeExpr*> parts;
            flattenConcat(cp, parts);
            int lsb = 0;
            for (auto it = parts.rbegin(); it != parts.rend(); ++it) {
                const int w = (*it)->width();
                SExpr slice = rhs;
                slice.text
                    = rhs.text + "[" + std::to_string(lsb) + " +: " + std::to_string(w) + "]";
                slice.width = w;
                slice.isIdent = false;
                slice.isConst = false;
                slice.hasVal = false;
                if (rhs.hasVal) { slice = constExpr(maskTo(rhs.val >> lsb, w), w); }
                const SLVal lv = lowerLValue(*it, env);
                if (lv.ok) assignTo(lv, materialize(slice), blocking, env);
                lsb += w;
            }
            return;
        }
        const SLVal lv = lowerLValue(lhsp, env);
        if (!lv.ok) return;
        const SExpr rhs = lowerExpr(rhsp, env);
        assignTo(lv, rhs, blocking, env);
    }
    // ---- unpacked arrays ----
    // Element `flat` of varp, as a read sees it now
    SExpr arrayLeaf(const AstVar* varp, int flat, Env& env) {
        const auto bit = m_arrBind.find(varp);
        if (bit != m_arrBind.end()) return bit->second[flat];
        return readKey(m_mems.at(varp).regNames[flat], env, true);
    }
    // Whether varp's elements can be taken one at a time
    bool arrayHasElems(const AstVar* varp) const {
        if (m_arrBind.count(varp)) return true;
        const auto mit = m_mems.find(varp);
        return mit != m_mems.end() && mit->second.asRegs;
    }
    // The element at these indexes, then `tail` further on when they stop short of the last
    // dimension: only the elements an index can reach are read, muxed by the index
    SExpr arrayPick(const AstNode* nodep, const AstVar* varp, const std::vector<ArrayDim>& dims,
                    const std::vector<SExpr>& idx, size_t pos, int flat, int tail, int width,
                    Env& env) {
        if (pos >= idx.size()) return arrayLeaf(varp, flat + tail, env);
        int stride = 1;
        for (size_t d = pos + 1; d < dims.size(); ++d) stride *= dims[d].size;
        const ArrayDim& dim = dims[pos];
        if (idx[pos].hasVal) {
            const int64_t k = static_cast<int64_t>(idx[pos].val);
            if (k < 0 || k >= dim.size) {
                warnNode(nodep, "constant index out of range for " + varName(varp));
                return constExpr(0, width);
            }
            return arrayPick(nodep, varp, dims, idx, pos + 1, flat + static_cast<int>(k) * stride,
                             tail, width, env);
        }
        SExpr acc = arrayPick(nodep, varp, dims, idx, pos + 1, flat, tail, width, env);
        for (int k = 1; k < dim.size; ++k) {
            const SExpr hit = eqConst(idx[pos], static_cast<uint64_t>(k));
            const SExpr v
                = arrayPick(nodep, varp, dims, idx, pos + 1, flat + k * stride, tail, width, env);
            acc = genMux(hit, materialize(acc), materialize(v), width);
        }
        return acc;
    }
    // A flat word address: the indexes side by side (see arrayAddressable)
    SExpr arrayFlatIndex(const std::vector<ArrayDim>& dims, const std::vector<SExpr>& idx) {
        SExpr e;
        e.text = "{";
        bool first = true;
        int total = 0;
        for (size_t d = 0; d < dims.size(); ++d) {
            int bits = idx[d].width;
            if (d) {
                bits = 0;
                while ((1 << bits) < dims[d].size) ++bits;
                if (!bits) continue;
            }
            const SExpr part = materialize(resize(idx[d], bits, false));
            e.text += (first ? "" : ", ") + part.text;
            first = false;
            total += bits;
            addRefs(e.refs, part.refs);
        }
        e.text += "}";
        e.width = total;
        const SExpr w = newWire(total);
        addAssign(w.text, e);
        return w;
    }
    // The elements of an array-valued expression, flat.  False if it isn't one this can take apart
    bool arrayElems(AstNodeExpr* ep, Env& env, std::vector<SExpr>& out) {
        int depth, lo;
        const int width = unpackedOf(ep->dtypep(), depth, lo)->width();
        if (VN_IS(ep, CReset)) {
            for (int k = 0; k < depth; ++k) out.push_back(constExpr(0, width));
            return true;
        }
        if (AstCond* const cp = VN_CAST(ep, Cond)) {
            std::vector<SExpr> t, f;
            if (!arrayElems(cp->thenp(), env, t) || !arrayElems(cp->elsep(), env, f)
                || t.size() != f.size())
                return false;
            const SExpr sel = materialize(toBool(lowerExpr(cp->condp(), env)));
            for (size_t k = 0; k < t.size(); ++k)
                out.push_back(genMux(sel, materialize(f[k]), materialize(t[k]), width));
            return true;
        }
        if (AstConsArray* const ip = VN_CAST(ep, ConsArray)) {
            const int outer = arrayDims(ep->dtypep())[0].size;
            for (int k = 0; k < outer; ++k) {
                AstNodeExpr* const vp = ip->valuep(static_cast<uint64_t>(k));
                if (!vp) {
                    errNode(ep, "array pattern leaves element " + std::to_string(k) + " unset");
                    return false;
                }
                if (isUnpacked(vp)) {
                    if (!arrayElems(vp, env, out)) return false;
                } else {
                    out.push_back(materialize(resize(lowerExpr(vp, env), width, false)));
                }
            }
            return true;
        }
        std::vector<AstNodeExpr*> chain;
        const AstVarRef* const vp = arrayChain(ep, chain);
        if (!vp) return false;
        const AstVar* const varp = vp->varp();
        if (!arrayHasElems(varp)) return false;
        const std::vector<ArrayDim> dims = arrayDims(varp->dtypep());
        std::vector<SExpr> idx;
        for (AstNodeExpr* const ip : chain) idx.push_back(materialize(lowerExpr(ip, env)));
        for (int j = 0; j < depth; ++j)
            out.push_back(arrayPick(ep, varp, dims, idx, 0, 0, j, width, env));
        return true;
    }
    // One element of an array of several dimensions as an lvalue, given all its indexes
    SLVal arrayElemLValue(const AstNode* nodep, const AstVar* varp,
                          const std::vector<ArrayDim>& dims, const std::vector<SExpr>& idx) {
        SLVal lv;
        int flat = 0;
        bool allConst = true;
        for (size_t d = 0; d < dims.size(); ++d) {
            if (!idx[d].hasVal) {
                allConst = false;
                continue;
            }
            const int64_t k = static_cast<int64_t>(idx[d].val);
            if (k < 0 || k >= dims[d].size) {
                warnNode(nodep, "constant index out of range for " + varName(varp));
                return lv;
            }
            flat = flat * dims[d].size + static_cast<int>(k);
        }
        int depth, lo;
        const int width = unpackedOf(varp->dtypep(), depth, lo)->width();
        const auto mit = m_mems.find(varp);
        lv.width = width;
        if (mit == m_mems.end()) {
            errNode(nodep, "array write to " + varName(varp) + " unsupported");
            return lv;
        }
        const SMem& m = mit->second;
        lv.ok = true;
        if (!m.asRegs) {
            lv.memVarp = varp;
            lv.idx = arrayFlatIndex(dims, idx);
            lv.key = m.name + "[" + lv.idx.text + "]";
            lv.text = lv.key;
            return lv;
        }
        if (allConst) {
            lv.key = m.regNames[flat];
            lv.text = lv.key;
            return lv;
        }
        lv.memDynamic = true;
        lv.memSmallVarp = varp;
        lv.dimIdx = idx;
        lv.key = m.name;
        for (const SExpr& e : idx) lv.key += "[" + e.text + "]";
        lv.text = lv.key;
        return lv;
    }
    // The elements an array-typed lvalue covers, flat
    bool arrayTargets(AstNodeExpr* lhsp, Env& env, std::vector<SLVal>& out) {
        std::vector<AstNodeExpr*> chain;
        const AstVarRef* const vp = arrayChain(lhsp, chain);
        if (!vp) return false;
        const AstVar* const varp = vp->varp();
        const auto mit = m_mems.find(varp);
        if (mit == m_mems.end() || !mit->second.asRegs) return false;
        const std::vector<ArrayDim> dims = arrayDims(varp->dtypep());
        std::vector<SExpr> idx;
        for (AstNodeExpr* const ip : chain) idx.push_back(materialize(lowerExpr(ip, env)));
        int depth, lo;
        unpackedOf(lhsp->dtypep(), depth, lo);
        for (int j = 0; j < depth; ++j) {
            std::vector<SExpr> full = idx;
            int rest = depth;
            for (size_t d = idx.size(); d < dims.size(); ++d) {
                rest /= dims[d].size;
                full.push_back(constExpr(static_cast<uint64_t>((j / rest) % dims[d].size), 32));
            }
            SLVal lv = arrayElemLValue(lhsp, varp, dims, full);
            if (!lv.ok) return false;
            out.push_back(lv);
        }
        return true;
    }
    // A whole-array copy pairs elements left to right, the flat order pairs them by index:
    // the same thing only when each pair of dimensions runs the same way
    static bool arraysAlign(const AstNodeDType* ap, const AstNodeDType* bp) {
        const std::vector<ArrayDim> a = arrayDims(ap), b = arrayDims(bp);
        if (a.size() != b.size()) return false;
        for (size_t d = 0; d < a.size(); ++d) {
            if (a[d].size != b[d].size || a[d].ascending != b[d].ascending) return false;
        }
        return true;
    }
    bool arrayAssignParts(AstNodeExpr* lhsp, AstNodeExpr* rhsp, Env& env, std::vector<SLVal>& dst,
                          std::vector<SExpr>& src) {
        std::vector<AstNodeExpr*> chain;
        const AstVarRef* const vp = arrayChain(lhsp, chain);
        const std::string name = vp ? varName(vp->varp()) : std::string{"array"};
        const bool pattern = VN_IS(rhsp, ConsArray);
        if (!VN_IS(rhsp, CReset) && !pattern && !arraysAlign(lhsp->dtypep(), rhsp->dtypep())) {
            errNode(rhsp, "whole-array assignment to " + name
                              + " from an array of another shape or direction unsupported");
            return false;
        }
        if (!arrayTargets(lhsp, env, dst)) {
            errNode(lhsp, "whole-array assignment to " + name + " unsupported");
            return false;
        }
        if (!arrayElems(rhsp, env, src) || src.size() != dst.size()) {
            errNode(rhsp,
                    "whole-array assignment to " + name + " from this expression unsupported");
            return false;
        }
        return true;
    }
    static void flattenConcat(AstNodeExpr* ep, std::vector<AstNodeExpr*>& out) {
        if (AstConcat* const cp = VN_CAST(ep, Concat)) {
            flattenConcat(cp->lhsp(), out);
            flattenConcat(cp->rhsp(), out);
        } else {
            out.push_back(ep);
        }
    }

    void assignTo(const SLVal& lv, const SExpr& rhsIn, bool blocking, Env& env) {
        SExpr rhs = materialize(rhsIn);
        if (lv.memVarp) {
            // Big memory element write: becomes a write port
            SMem& m = m_mems[lv.memVarp];
            if (!m_seq) errMsg("memory " + m.name + " written outside a clocked block");
            SMem::Write w;
            w.idx = materialize(lv.idx);
            w.data = rhs;
            w.en = materialize(pathCondition());
            w.clk = m_clk;
            w.lo = lv.memLo;
            w.width = lv.memW;
            for (const auto& c : m_pathCond) w.path.emplace_back(c.first.text, c.second);
            // Writes in the two branches of one if are never both made: one
            // write port, its address and data chosen by which branch it is
            // (a load port used during reset and the core's port otherwise).
            // The merged write is under what the two have in common, so a
            // third branch of an else-if chain merges into it in turn.
            for (SMem::Write& o : m.writes) {
                if (o.clk.text != w.clk.text || o.lo != w.lo || o.width != w.width) continue;
                size_t split = 0;
                bool exclusive = false;
                for (; split < std::min(o.path.size(), w.path.size()); ++split) {
                    if (o.path[split].first != w.path[split].first) break;
                    if (o.path[split].second != w.path[split].second) {
                        exclusive = true;
                        break;
                    }
                }
                if (!exclusive) continue;
                const int aw = std::max(o.idx.width, w.idx.width);
                o.idx = genMux(w.en, resize(o.idx, aw, false), resize(w.idx, aw, false), aw);
                o.data = genMux(w.en, o.data, w.data, std::max(o.data.width, w.data.width));
                o.en = materialize(orBits(o.en, w.en));
                o.path.resize(split);
                m.anyWrite = true;
                if (m_seq) m.clk = m_clk;
                return;
            }
            m.writes.push_back(w);
            m.anyWrite = true;
            if (m_seq) m.clk = m_clk;
            return;
        }
        if (lv.sliceDynamic) {
            // The index is a multiple of slotStep, which need not be the width written
            // (buf[16 * n +: 32] = word), so the vector is taken in pieces of their common
            // divisor: piece p gets part k of the value when the index is p - k pieces
            const int w = lv.width;
            // which values of the index put the slice at a place, when they are listed
            std::map<long long, std::vector<uint64_t>> placed;
            long long common = lv.places.empty() ? lv.slotStep : 0;
            for (size_t v = 0; v < lv.places.size(); ++v) {
                if (lv.places[v] < 0) continue;
                placed[lv.places[v]].push_back(v);
                common = gcdLL(common, lv.places[v]);
            }
            const int piece = static_cast<int>(gcdLL(common, w));
            const SExpr idx = materialize(lv.idx);
            const SExpr value = piece == w ? rhs : materialize(rhs);
            std::map<int, SExpr> hits;
            for (int p = 0; p + piece <= lv.baseWidth; p += piece) {
                SLVal e;
                e.ok = true;
                const std::string at = std::to_string(lv.baseOff + p);
                e.key = lv.baseKey + "[" + at + "+:" + std::to_string(piece) + "]";
                e.text = lv.baseKey + "[" + at + " +: " + std::to_string(piece) + "]";
                e.width = piece;
                SExpr next;
                bool reached = false;
                for (int k = 0; k * piece < w; ++k) {
                    // A piece the index can't reach is left alone: not even read, as a later
                    // statement may be what assigns it (mk[g] = '0; mk[g][i] = v; for each g)
                    const int lo = p - k * piece;
                    if (lo < 0) continue;
                    if (lv.places.empty()
                            ? (lo < lv.slotMin || lo > lv.slotMax || lo % lv.slotStep)
                            : !placed.count(lo))
                        continue;
                    // what the piece keeps when the index is elsewhere: for a nonblocking
                    // write, what earlier nonblocking writes of this clock left it
                    // (q[head] <= 0; q[tail] <= 1;), not the register
                    if (!reached) next = materialize(readKey(e.key, env, blocking || !m_seq));
                    reached = true;
                    const auto hit = hits.emplace(lo, SExpr{});
                    if (hit.second && lv.places.empty()) {
                        hit.first->second = eqConst(idx, static_cast<uint64_t>(lo));
                    } else if (hit.second) {
                        SExpr any = constExpr(0, 1);
                        for (const uint64_t v : placed.at(lo))
                            any = materialize(orBits(any, eqConst(idx, v)));
                        hit.first->second = any;
                    }
                    next = genMux(hit.first->second, next,
                                  piece == w ? value : sliceOf(value, k * piece, piece), piece);
                }
                // as any write of that piece: over the slices that hold it already, however
                // they are cut (x.f = a under one index, then x[i].f = b under a variable one)
                if (reached) assignTo(e, next, blocking, env);
            }
            return;
        }
        if (lv.memDynamic) {
            // Small array with a dynamic index: conditional write to every element
            const SMem& m = m_mems.at(lv.memSmallVarp);
            const SExpr idx = lv.dimIdx.empty() ? materialize(lv.idx) : SExpr{};
            const std::vector<ArrayDim> dims = arrayDims(lv.memSmallVarp->dtypep());
            const int w = lv.memW ? lv.memW : m.dataWidth;
            for (int k = 0; k < m.depth; ++k) {
                std::string reg = m.regNames[k];
                if (lv.memW)
                    reg += "[" + std::to_string(lv.memLo) + "+:" + std::to_string(lv.memW) + "]";
                SExpr hit;
                if (lv.dimIdx.empty()) {
                    hit = eqConst(idx, static_cast<uint64_t>(k));
                } else {
                    hit = constExpr(1, 1);
                    int rest = m.depth;
                    for (size_t d = 0; d < dims.size(); ++d) {
                        rest /= dims[d].size;
                        const int at = (k / rest) % dims[d].size;
                        hit = materialize(
                            andBits(hit, eqConst(lv.dimIdx[d], static_cast<uint64_t>(at))));
                    }
                    if (hit.hasVal && !hit.val)
                        continue;  // a constant index rules this element out
                }
                SLVal e;
                e.ok = true;
                e.key = reg;
                e.text = reg;
                e.width = w;
                if (hit.hasVal) {
                    setKey(e, rhs, blocking, env);
                    continue;
                }
                const SExpr prior = readKey(reg, env, blocking ? true : false);
                const SExpr v = genMux(hit, prior, rhs, w);
                setKey(e, v, blocking, env);
            }
            return;
        }
        setKey(lv, rhs, blocking, env);
    }
    // Slice keys of one variable must not overlap: assembleFromMap lays them
    // out by bit position, not in the order they were written.  Two that
    // do (a slice write over a differently-cut earlier one, or the two arms
    // of an if cutting the variable differently -- picorv32's decoded_imm_j)
    // are folded into the whole variable first.
    static bool slicesOverlap(const std::vector<std::pair<int, int>>& iv) {
        std::vector<std::pair<int, int>> v = iv;
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
        int end = -1;
        for (const auto& lw : v) {
            if (lw.first < end) return true;
            end = std::max(end, lw.first + lw.second);
        }
        return false;
    }
    static void sliceIntervals(const std::map<std::string, SExpr>& mp, const std::string& base,
                               std::vector<std::pair<int, int>>& iv) {
        const std::string pfx = base + "[";
        for (auto it = mp.lower_bound(pfx);
             it != mp.end() && it->first.compare(0, pfx.size(), pfx) == 0; ++it) {
            std::string b;
            int lo, w;
            if (splitSliceKey(it->first, b, lo, w) && b == base) iv.emplace_back(lo, w);
        }
    }
    static void eraseSlices(std::map<std::string, SExpr>& mp, const std::string& base) {
        const std::string pfx = base + "[";
        for (auto it = mp.lower_bound(pfx);
             it != mp.end() && it->first.compare(0, pfx.size(), pfx) == 0;)
            it = mp.erase(it);
    }
    // Replace `base`'s slices in env.next (and env.cur when `cur`) by the whole value they make
    void foldToWhole(Env& env, const std::string& base, bool cur) {
        const SExpr nv = materialize(readKey(base, env, false));
        env.eraseNextSlices(base);
        env.setNext(base, nv);
        if (cur) {
            const SExpr cv = materialize(readKey(base, env, true));
            eraseSlices(env.cur, base);
            env.cur[base] = cv;
        }
    }
    // Write base[lo +: w] over the slices in mp that it overlaps, however they are cut: one slice
    // covering them all takes their place, with the new bits on top.  The bits of it that no old
    // slice held are all new, so nothing here reads the variable itself.
    SLVal mergeSliceInto(std::map<std::string, SExpr>& mp, const std::string& base, int lo, int w,
                         const SExpr& rhs) {
        struct Piece final {
            int lo;
            int w;
            SExpr val;
        };
        std::vector<std::pair<int, int>> iv;
        sliceIntervals(mp, base, iv);
        std::sort(iv.begin(), iv.end());
        int cLo = lo, cEnd = lo + w;
        for (bool grew = true; grew;) {
            grew = false;
            for (const auto& e : iv) {
                const int eEnd = e.first + e.second;
                if (e.first < cEnd && cLo < eEnd && (e.first < cLo || eEnd > cEnd)) {
                    cLo = std::min(cLo, e.first);
                    cEnd = std::max(cEnd, eEnd);
                    grew = true;
                }
            }
        }
        std::vector<Piece> pieces;
        pieces.push_back({lo, w, materialize(rhs)});
        for (const auto& e : iv) {
            const int eEnd = e.first + e.second;
            if (e.first >= cEnd || eEnd <= cLo) continue;
            const std::string k
                = base + "[" + std::to_string(e.first) + "+:" + std::to_string(e.second) + "]";
            const SExpr old = materialize(mp.at(k));
            mp.erase(k);
            if (e.first < lo) {
                pieces.push_back({e.first, std::min(eEnd, lo) - e.first,
                                  sliceOf(old, 0, std::min(eEnd, lo) - e.first)});
            }
            if (eEnd > lo + w) {
                const int from = std::max(e.first, lo + w);
                pieces.push_back({from, eEnd - from, sliceOf(old, from - e.first, eEnd - from)});
            }
        }
        std::sort(pieces.begin(), pieces.end(),
                  [](const Piece& a, const Piece& b) { return a.lo < b.lo; });
        SLVal out;
        out.ok = true;
        out.key = base + "[" + std::to_string(cLo) + "+:" + std::to_string(cEnd - cLo) + "]";
        out.text = base + "[" + std::to_string(cLo) + " +: " + std::to_string(cEnd - cLo) + "]";
        out.width = cEnd - cLo;
        SExpr v;
        if (pieces.size() == 1) {
            v = pieces[0].val;
        } else {
            v.text = "{";
            v.width = cEnd - cLo;
            for (auto it = pieces.rbegin(); it != pieces.rend(); ++it) {
                const SExpr part = materialize(it->val);
                v.text += (it == pieces.rbegin() ? "" : ", ") + part.text;
                addRefs(v.refs, part.refs);
            }
            v.text += "}";
            const SExpr wire = newWire(v.width);
            addAssign(wire.text, v);
            v = wire;
        }
        mp[out.key] = v;
        return out;
    }
    // `key` as a constant slice of an element of a port array: arr[3][8+:4].  A port array's
    // elements keep the brackets of their index in their names (the array is declared as one),
    // which the slice bookkeeping, written for plain names, does not look past.
    bool splitPortElemSlice(const std::string& key, std::string& elem, int& lo, int& w) const {
        const size_t p = key.rfind('[');
        if (p == std::string::npos || p == 0 || key.find('[') == p || key.back() != ']')
            return false;
        char* endp = nullptr;
        lo = static_cast<int>(std::strtol(key.c_str() + p + 1, &endp, 10));
        if (endp == key.c_str() + p + 1 || endp[0] != '+' || endp[1] != ':') return false;
        w = std::atoi(endp + 2);
        elem = key.substr(0, p);
        return w > 0 && lo >= 0 && m_portElems.count(elem);
    }
    void setKey(const SLVal& lv, const SExpr& rhs, bool blocking, Env& env) {
        {
            // A slice of a port array's element is written into the element's whole value, so
            // that it lands on top of an earlier write of the element in the same block
            // (info[i] = '0; info[i].count = n;) instead of beside it as a second driver.
            std::string elem;
            int lo, w;
            // Only then: fields of one element may also be driven from several places (some
            // registered in a clocked block, others by continuous assignments), and those
            // stay the separate slices they are.
            const bool inCurE = blocking || !m_seq;
            if (splitPortElemSlice(lv.key, elem, lo, w)
                && (env.next.count(elem) || (inCurE && env.cur.count(elem)))) {
                const int ew = widthOf(elem);
                if (lo + w <= ew) {
                    const SExpr whole = materialize(readKey(elem, env, blocking || !m_seq));
                    const SExpr part = materialize(rhs);
                    SExpr merged;
                    merged.width = ew;
                    merged.text = "{";
                    if (lo + w < ew)
                        merged.text += sliceOf(whole, lo + w, ew - lo - w).text + ", ";
                    merged.text += part.text;
                    if (lo > 0) merged.text += ", " + sliceOf(whole, 0, lo).text;
                    merged.text += "}";
                    merged.refs = whole.refs;
                    addRefs(merged.refs, part.refs);
                    SLVal e;
                    e.ok = true;
                    e.key = elem;
                    e.text = elem;
                    e.width = ew;
                    setKey(e, materialize(merged), blocking, env);
                    return;
                }
            }
        }
        {
            std::string base;
            int lo, w;
            if (splitSliceKey(lv.key, base, lo, w)) {
                m_blockWrites[base].emplace_back(lo, w);
                auto clash = [&](const std::map<std::string, SExpr>& mp) {
                    std::vector<std::pair<int, int>> iv;
                    sliceIntervals(mp, base, iv);
                    iv.emplace_back(lo, w);
                    return slicesOverlap(iv);
                };
                const bool inCur = blocking || !m_seq;
                if (clash(env.next) || (inCur && clash(env.cur))) {
                    // Only the range the slices overlap in, not the whole variable: other blocks
                    // may drive the rest of it (pv[p] = '0; pv[p][b] = 1; in one block per p)
                    SLVal merged = mergeSliceInto(env.next, base, lo, w, rhs);
                    if (inCur) mergeSliceInto(env.cur, base, lo, w, rhs);
                    // the slices the merged one took the place of are gone from `next`: out of
                    // `order` with them, or a later merge of branches takes each for a key one
                    // arm left alone and writes it back beside the slice that covers it
                    env.order.erase(
                        std::remove_if(env.order.begin(), env.order.end(),
                                       [&](const std::string& k) { return !env.next.count(k); }),
                        env.order.end());
                    if (std::find(env.order.begin(), env.order.end(), merged.key)
                        == env.order.end())
                        env.order.push_back(merged.key);
                    return;
                }
            }
        }
        if (m_portElems.count(lv.key)) {
            // the whole of a port array's element: over any slices of it written before
            const std::string pfx = lv.key + "[";
            auto erasePfx = [&](std::map<std::string, SExpr>& mp) {
                for (auto it = mp.lower_bound(pfx);
                     it != mp.end() && it->first.compare(0, pfx.size(), pfx) == 0;)
                    it = mp.erase(it);
            };
            erasePfx(env.next);
            if (blocking || !m_seq) erasePfx(env.cur);
        }
        if (lv.key.find('[') == std::string::npos) {
            m_blockWrites[lv.key].emplace_back(0, lv.width > 0 ? lv.width : widthOfKey(lv.key));
            const std::string pfx = lv.key + "[";
            auto erasePfx = [&](std::map<std::string, SExpr>& mp) {
                for (auto it = mp.lower_bound(pfx);
                     it != mp.end() && it->first.compare(0, pfx.size(), pfx) == 0;)
                    it = mp.erase(it);
            };
            erasePfx(env.next);
            if (blocking || !m_seq) erasePfx(env.cur);
        }
        env.setNext(lv.key, rhs);
        if (blocking || !m_seq) env.cur[lv.key] = rhs;
    }
    // Value a read of `key` sees now: blocking value if any, else the
    // net / register output itself.
    SExpr readKey(const std::string& key, const Env& env, bool viaCur) {
        const std::map<std::string, SExpr>& mp = viaCur ? env.cur : env.next;
        // Slice entries are erased by a later whole write (setKey), so any
        // present are newer than the whole value and go on top of it.
        auto withSlices = [&](const SExpr& whole) -> SExpr {
            if (key.find('[') != std::string::npos) return whole;
            const std::string pfx = key + "[";
            const auto sit = mp.lower_bound(pfx);
            if (sit != mp.end() && sit->first.compare(0, pfx.size(), pfx) == 0)
                return assembleFromMap(key, whole, mp);
            return whole;
        };
        {
            const auto it = mp.find(key);
            if (it != mp.end()) return withSlices(it->second);
        }
        {
            // a slice of a port array's element this block has written: of that value
            std::string elem;
            int lo, w;
            if (splitPortElemSlice(key, elem, lo, w)) {
                const auto wit = mp.find(elem);
                if (wit != mp.end()) return sliceOf(wit->second, lo, w);
            }
        }
        {
            std::string base;
            int lo, w;
            if (splitSliceKey(key, base, lo, w)) {
                const auto wit = mp.find(base);
                // inside, or across, slices of another cut: of them, which are newer than a
                // value of the whole variable (x = q; x[9 +: 17] = a; then x[12] is a's bit),
                // and never the net, which those bits drive
                std::vector<std::pair<int, int>> iv;
                sliceIntervals(mp, base, iv);
                for (const auto& e : iv) {
                    if (e.first <= lo && lo + w <= e.first + e.second) {
                        const std::string k = base + "[" + std::to_string(e.first)
                                              + "+:" + std::to_string(e.second) + "]";
                        return sliceOf(mp.at(k), lo - e.first, w);
                    }
                }
                for (const auto& e : iv) {
                    if (e.first < lo + w && lo < e.first + e.second) {
                        SExpr whole;
                        if (wit != mp.end()) {
                            whole = materialize(wit->second);
                        } else {
                            whole = identExpr(base, widthOfKey(base));
                            whole.refs = {rootIdent(base)};
                        }
                        return sliceOf(assembleFromMap(base, whole, mp), lo, w);
                    }
                }
                if (wit != mp.end()) return sliceOf(wit->second, lo, w);
            }
        }
        SExpr e = identExpr(key, widthOfKey(key));
        e.isIdent = key.find('[') == std::string::npos;
        e.refs = {rootIdent(key)};
        for (const std::string& r : keyRefs(key)) e.refs.push_back(r);
        return withSlices(e);
    }

    // The values an index expression can take, as narrowly as its form shows: all that its
    // width allows unless it is built from constants, widening and arithmetic that can't wrap
    std::pair<long long, long long> exprRange(AstNodeExpr* np, Env& env) {
        const int width = np->width();
        const long long top = width >= 62 ? (1LL << 62) : (1LL << width) - 1;
        const std::pair<long long, long long> full{0, top};
        const auto within = [&](long long lo, long long hi) -> std::pair<long long, long long> {
            if (lo < 0 || hi > top) return full;
            return {lo, hi};
        };
        const SExpr v = lowerExpr(np, env);
        if (v.hasVal) return {static_cast<long long>(v.val), static_cast<long long>(v.val)};
        if (const AstExtend* const ep = VN_CAST(np, Extend)) return exprRange(ep->lhsp(), env);
        if (const AstSel* const sp = VN_CAST(np, Sel)) {
            // the low bits of a wider value, when they are all of it
            const AstConst* const lc = VN_CAST(sp->lsbp(), Const);
            if (lc && lc->width() <= 64 && !lc->toUQuad()) {
                const std::pair<long long, long long> r = exprRange(sp->fromp(), env);
                return r.second <= top ? r : full;
            }
        }
        if (const AstAdd* const ap = VN_CAST(np, Add)) {
            const auto a = exprRange(ap->lhsp(), env), b = exprRange(ap->rhsp(), env);
            if (a.second > top - b.second) return full;
            return within(a.first + b.first, a.second + b.second);
        }
        if (const AstSub* const ap = VN_CAST(np, Sub)) {
            const auto a = exprRange(ap->lhsp(), env), b = exprRange(ap->rhsp(), env);
            return within(a.first - b.second, a.second - b.first);
        }
        if (const AstMul* const ap = VN_CAST(np, Mul)) {
            const auto a = exprRange(ap->lhsp(), env), b = exprRange(ap->rhsp(), env);
            if (a.second && b.second > top / a.second) return full;
            return within(a.first * b.first, a.second * b.second);
        }
        if (const AstCond* const cp = VN_CAST(np, Cond)) {
            const auto a = exprRange(cp->thenp(), env), b = exprRange(cp->elsep(), env);
            return {std::min(a.first, b.first), std::max(a.second, b.second)};
        }
        return full;
    }

    // An index expression as mul * v + add for one subexpression v (varp; null: a constant):
    // r[25 * i + 16 +: 8] has four places, those of i, not the hundred of the vector's bits.
    // The equation holds modulo two to the expression's width, and exactly when `exact`:
    // every sum, product and narrowing on the way is taken as it is computed, wrapping
    // included, so 3'(p + 1) is p + 1 modulo 8. Nothing is lowered but the leaves.
    struct Affine final {
        bool ok = false;
        AstNodeExpr* varp = nullptr;
        long long mul = 0;
        long long add = 0;
        int vbits = 0;  // v's width
        bool exact = true;
    };
    static constexpr int AFFINE_BITS = 40;  // the widest modulus, and constants, kept
    static long long affineTop(int width) { return (1LL << std::min(width, AFFINE_BITS)) - 1; }
    // `a` as the value of an expression `width` wide
    static Affine affineAt(Affine a, int width) {
        const long long top = affineTop(width);
        const long long vmax = a.varp ? affineTop(a.vbits) : 0;
        if (a.mul > top || a.add > top || (a.mul && vmax > (top - a.add) / a.mul)) {
            if (width > AFFINE_BITS) return Affine{};  // too large to follow
            a.exact = false;
            a.mul &= top;
            a.add &= top;
        }
        return a;
    }
    Affine exprAffine(AstNodeExpr* np, Env& env) {
        static constexpr int MAX_VAR_WIDTH = 32;
        const int width = np->width();
        Affine leaf;  // the expression itself for v
        leaf.ok = width <= MAX_VAR_WIDTH;
        leaf.varp = np;
        leaf.mul = 1;
        leaf.vbits = width;
        if (const AstExtend* const ep = VN_CAST(np, Extend)) {
            // a value that wrapped before it was widened is not that sum any more
            const Affine a = exprAffine(ep->lhsp(), env);
            if (a.ok && a.exact) return a;
            leaf.varp = ep->lhsp();
            leaf.vbits = ep->lhsp()->width();
            leaf.ok = leaf.vbits <= MAX_VAR_WIDTH;
            return leaf;
        }
        if (const AstSel* const sp = VN_CAST(np, Sel)) {
            // the low bits of a value
            const AstConst* const lc = VN_CAST(sp->lsbp(), Const);
            if (lc && lc->width() <= 64 && !lc->toUQuad()) {
                const Affine a = exprAffine(sp->fromp(), env);
                if (a.ok) return affineAt(a, width);
            }
            return leaf;
        }
        if (VN_IS(np, Mul) || VN_IS(np, MulS) || VN_IS(np, Add)) {
            AstNodeBiop* const bp = VN_AS(np, NodeBiop);
            const Affine a = exprAffine(bp->lhsp(), env), b = exprAffine(bp->rhsp(), env);
            if (!a.ok || !b.ok || (a.varp && b.varp)) return leaf;
            const Affine& c = a.varp ? b : a;  // the constant one
            Affine r = a.varp ? a : b;
            r.exact = a.exact && b.exact;
            if (VN_IS(np, Add)) {
                r.add += c.add;
            } else {
                if (c.add > affineTop(AFFINE_BITS / 2) || r.mul > affineTop(AFFINE_BITS / 2)
                    || r.add > affineTop(AFFINE_BITS / 2))
                    return leaf;
                r.mul *= c.add;
                r.add *= c.add;
                if (!r.mul) r.varp = nullptr;
            }
            const Affine at = affineAt(r, width);
            return at.ok ? at : leaf;
        }
        const AstNodeExpr* scaledp = nullptr;  // x << k and {x, zeros}: x times a power of two
        int shift = 0;
        if (const AstShiftL* const sp = VN_CAST(np, ShiftL)) {
            const AstConst* const kc = VN_CAST(sp->rhsp(), Const);
            if (!kc || kc->width() > 64 || kc->toUQuad() >= AFFINE_BITS / 2) return leaf;
            scaledp = sp->lhsp();
            shift = static_cast<int>(kc->toUQuad());
        } else if (const AstConcat* const cp = VN_CAST(np, Concat)) {
            const AstConst* const zc = VN_CAST(cp->rhsp(), Const);
            if (!zc || !zc->isZero() || cp->rhsp()->width() >= AFFINE_BITS / 2) return leaf;
            scaledp = cp->lhsp();
            shift = cp->rhsp()->width();
        }
        if (scaledp) {
            Affine r = exprAffine(const_cast<AstNodeExpr*>(scaledp), env);
            if (!r.ok || r.mul > affineTop(AFFINE_BITS / 2) || r.add > affineTop(AFFINE_BITS / 2))
                return leaf;
            r.mul <<= shift;
            r.add <<= shift;
            const Affine at = affineAt(r, width);
            return at.ok ? at : leaf;
        }
        const SExpr v = lowerExpr(np, env);
        if (!v.hasVal) return leaf;
        Affine r;
        r.ok = v.val <= static_cast<uint64_t>(affineTop(AFFINE_BITS));
        r.add = static_cast<long long>(v.val);
        return r;
    }

    // Where an index `width` wide puts a select, below `limit`, for each value of the low
    // `cmpBits` bits of its variable (-1: nowhere below); empty when that can't be listed
    static std::vector<long long> indexPlaces(const Affine& a, int width, long long limit,
                                              int& cmpBits) {
        static constexpr int MAX_ENUM_BITS = 10;
        std::vector<long long> places;
        if (!a.ok || !a.varp || !a.mul || limit <= 0) return places;
        long long n = 0;
        long long mask = -1;
        if (a.exact) {
            // only the values that reach below the limit, however wide the variable
            if (a.add >= limit) return places;
            cmpBits = a.vbits;
            n = std::min(affineTop(a.vbits), (limit - 1 - a.add) / a.mul) + 1;
        } else {
            // modulo 2^width the place depends on as many low bits of v as mul leaves
            if (width > AFFINE_BITS) return places;
            mask = affineTop(width);
            int zeros = 0;
            while (!((a.mul >> zeros) & 1)) ++zeros;
            cmpBits = std::min(a.vbits, width - zeros);
            if (cmpBits > MAX_ENUM_BITS) return places;
            n = 1LL << cmpBits;
        }
        if (n > MAX_SLICE_SLOTS) return places;
        bool any = false;
        for (long long v = 0; v < n; ++v) {
            const long long at = (a.mul * v + a.add) & mask;
            places.push_back(at < limit ? at : -1);
            any = any || at < limit;
        }
        if (!any) places.clear();
        return places;
    }

    // A number every value of an index expression is a multiple of (1 when its form shows none)
    long long exprStep(AstNodeExpr* np, Env& env) {
        const SExpr v = lowerExpr(np, env);
        if (v.hasVal) return v.val ? static_cast<long long>(v.val) : 0;  // 0: a multiple of all
        if (const AstExtend* const ep = VN_CAST(np, Extend)) return exprStep(ep->lhsp(), env);
        if (const AstSel* const sp = VN_CAST(np, Sel)) {
            const AstConst* const lc = VN_CAST(sp->lsbp(), Const);
            const int width = np->width();
            const long long top = width >= 62 ? (1LL << 62) : (1LL << width) - 1;
            if (lc && lc->width() <= 64 && !lc->toUQuad()
                && exprRange(sp->fromp(), env).second <= top)
                return exprStep(sp->fromp(), env);
            return 1;
        }
        if (const AstMul* const mp = VN_CAST(np, Mul)) {
            // only without wrap-around, which exprRange's caller has from the same bounds
            const long long a = exprStep(mp->lhsp(), env), b = exprStep(mp->rhsp(), env);
            const std::pair<long long, long long> ra = exprRange(mp->lhsp(), env);
            const std::pair<long long, long long> rb = exprRange(mp->rhsp(), env);
            const int width = np->width();
            const long long top = width >= 62 ? (1LL << 62) : (1LL << width) - 1;
            if (ra.second && rb.second > top / ra.second) return 1;
            return a * b;
        }
        if (const AstShiftL* const sp = VN_CAST(np, ShiftL)) {
            const SExpr by = lowerExpr(sp->rhsp(), env);
            const std::pair<long long, long long> ra = exprRange(sp->lhsp(), env);
            if (by.hasVal && by.val < 31 && np->width() < 62
                && ra.second <= ((1LL << np->width()) - 1) >> by.val)
                return exprStep(sp->lhsp(), env) << by.val;
            return 1;
        }
        if (const AstConcat* const cp = VN_CAST(np, Concat)) {
            // {n, zeros}
            const SExpr low = lowerExpr(cp->rhsp(), env);
            if (low.hasVal && !low.val && cp->rhsp()->width() < 31)
                return std::max<long long>(1, exprStep(cp->lhsp(), env)) << cp->rhsp()->width();
            return 1;
        }
        if (VN_IS(np, Add) || VN_IS(np, Cond)) {
            AstNodeExpr* const ap
                = VN_IS(np, Add) ? VN_AS(np, Add)->lhsp() : VN_AS(np, Cond)->thenp();
            AstNodeExpr* const bp
                = VN_IS(np, Add) ? VN_AS(np, Add)->rhsp() : VN_AS(np, Cond)->elsep();
            if (VN_IS(np, Add)) {
                const std::pair<long long, long long> ra = exprRange(ap, env),
                                                      rb = exprRange(bp, env);
                const int width = np->width();
                const long long top = width >= 62 ? (1LL << 62) : (1LL << width) - 1;
                if (ra.second > top - rb.second) return 1;
            }
            const long long g = gcdLL(exprStep(ap, env), exprStep(bp, env));
            return g ? g : 0;
        }
        return 1;
    }

    // ---- lvalues ----
    SLVal lowerLValue(AstNodeExpr* lhsp, Env& env) {
        SLVal lv;
        if (AstVarRef* const vp = VN_CAST(lhsp, VarRef)) {
            const AstVar* const varp = vp->varp();
            const auto ait = m_alias.find(varp);
            if (ait != m_alias.end()) return ait->second;
            const auto mit = m_mems.find(varp);
            if (mit != m_mems.end()) {
                errNode(lhsp, "whole-array assignment to " + mit->second.name + " unsupported");
                return lv;
            }
            lv.ok = true;
            lv.key = varName(varp);
            lv.text = lv.key;
            lv.width = varp->width();
            return lv;
        }
        if (AstSel* const sp = VN_CAST(lhsp, Sel)) {
            SLVal base = lowerLValue(sp->fromp(), env);
            if (!base.ok) return lv;
            if ((base.memVarp || base.memDynamic) && !base.memW) {
                // mem[a][lsb +: w] <= d with a constant lsb (a byte lane, once
                // a loop over the byte enables is unrolled): a partial write,
                // which gives a memory a lane of its own and a register array
                // a slice write per element
                const SExpr lsbE = lowerExpr(sp->lsbp(), env);
                if (lsbE.hasVal) {
                    base.memLo = static_cast<int>(lsbE.val);
                    base.memW = sp->widthConst();
                    base.width = base.memW;
                    return base;
                }
            }
            if (base.memDynamic && !base.memW) {
                // arr[i][lsb +: w] <= d with a constant lsb: those bits of whichever element
                const SExpr lsbE = lowerExpr(sp->lsbp(), env);
                if (lsbE.hasVal) {
                    base.memLo = static_cast<int>(lsbE.val);
                    base.memW = sp->widthConst();
                    base.width = base.memW;
                    return base;
                }
            }
            if (base.memVarp || base.memDynamic) {
                // never silently: a dropped write turns a RAM into a ROM of zeros
                lhsp->v3error("structural backend: part-select write into array element with a"
                              " non-constant bit offset is not supported");
                return lv;
            }
            const int w = sp->widthConst();
            if (!base.sliceDynamic && base.width > 0 && w > 0) {
                int cmpBits = 0;
                const Affine af = exprAffine(sp->lsbp(), env);
                const std::vector<long long> places
                    = indexPlaces(af, sp->lsbp()->width(), base.width, cmpBits);
                std::string sliceBase;
                int sliceLo = 0, sliceW = 0;
                const bool onSlice = splitSliceKey(base.key, sliceBase, sliceLo, sliceW);
                if (!places.empty()
                    && (base.key.find('[') == std::string::npos || onSlice
                        || m_portElems.count(base.key))) {
                    // vector[mul * v + add +: w] = x: a conditional write for each value of v
                    const SExpr var = materialize(lowerExpr(af.varp, env));
                    const std::string at = "(" + std::to_string(af.mul) + "*" + var.text + "+"
                                           + std::to_string(af.add) + ")";
                    lv.ok = true;
                    lv.sliceDynamic = true;
                    lv.places = places;
                    lv.baseKey = onSlice ? sliceBase : base.key;
                    lv.baseOff = sliceLo;
                    lv.baseWidth = base.width;
                    lv.idx = materialize(sliceOf(var, 0, cmpBits));
                    lv.width = w;
                    lv.key = base.key + "[" + at + "+:" + std::to_string(w) + "]";
                    lv.text = base.text + "[" + at + " +: " + std::to_string(w) + "]";
                    return lv;
                }
            }
            const SExpr lsbE = lowerExpr(sp->lsbp(), env);
            if (lsbE.hasVal) {
                const int lsb = static_cast<int>(lsbE.val);
                if (!base.places.empty() && lsb >= 0 && lsb + w <= base.width) {
                    // some bits of what a variable places: placed by the same variable
                    for (long long& at : base.places) {
                        if (at >= 0) at += lsb;
                    }
                    base.width = w;
                    base.key += "[" + std::to_string(lsb) + "+:" + std::to_string(w) + "]";
                    base.text += "[" + std::to_string(lsb) + " +: " + std::to_string(w) + "]";
                    return base;
                }
                if (lsb == 0 && w == base.width) return base;  // whole-width select
                lv.ok = true;
                lv.key = base.key + "[" + std::to_string(lsb) + "+:" + std::to_string(w) + "]";
                lv.text = base.text + "[" + std::to_string(lsb) + " +: " + std::to_string(w) + "]";
                lv.width = w;
                lv.refs = base.refs;
                return lv;
            }
            const SExpr idx = materialize(lsbE);
            std::string sliceBase;
            int sliceLo = 0, sliceW = 0;
            const bool onSlice = splitSliceKey(base.key, sliceBase, sliceLo, sliceW);
            const auto slots = exprRange(sp->lsbp(), env);
            const long long step = std::max<long long>(1, exprStep(sp->lsbp(), env));
            if ((base.key.find('[') == std::string::npos || onSlice || m_portElems.count(base.key))
                && base.width > 0 && w > 0
                && (std::min<long long>(slots.second, base.width - 1) - slots.first) / step
                       < MAX_SLICE_SLOTS) {
                // vector[idx +: w] = v  ->  one conditional write per place idx can put it
                // (Verilator emits idx as element*w for packed arrays), and likewise
                // within a constant slice of a vector (amk[g][idx] = v)
                lv.ok = true;
                lv.sliceDynamic = true;
                lv.baseKey = onSlice ? sliceBase : base.key;
                lv.baseOff = sliceLo;
                lv.slotMin = slots.first;
                lv.slotMax = slots.second;
                lv.slotStep = step;
                lv.baseWidth = base.width;
                lv.idx = idx;
                lv.width = w;
                lv.key = base.key + "[" + idx.text + "+:" + std::to_string(w) + "]";
                lv.text = base.text + "[" + idx.text + " +: " + std::to_string(w) + "]";
                return lv;
            }
            lv.ok = true;
            lv.key = base.key + "[" + idx.text + "+:" + std::to_string(w) + "]";
            lv.text = base.text + "[" + idx.text + " +: " + std::to_string(w) + "]";
            lv.width = w;
            lv.refs = base.refs;
            addRefs(lv.refs, idx.refs);
            warnNode(
                lhsp,
                "dynamic part-select write; later reads in this block see the register value");
            return lv;
        }
        if (AstArraySel* const ap = VN_CAST(lhsp, ArraySel)) {
            std::vector<AstNodeExpr*> chain;
            const AstVarRef* const vp = arrayChain(ap, chain);
            if (!vp) {
                errNode(lhsp, "array write through this expression unsupported");
                return lv;
            }
            const std::vector<ArrayDim> dims = arrayDims(vp->varp()->dtypep());
            if (dims.size() > 1) {
                if (chain.size() != dims.size()) {
                    errNode(lhsp, "part of an array used as a single value");
                    return lv;
                }
                std::vector<SExpr> indexes;
                for (AstNodeExpr* const ip : chain)
                    indexes.push_back(materialize(lowerExpr(ip, env)));
                return arrayElemLValue(lhsp, vp->varp(), dims, indexes);
            }
            const auto mit = m_mems.find(vp->varp());
            const SExpr idx = lowerExpr(ap->bitp(), env);
            if (mit == m_mems.end()) {
                // Array-typed port: textual element lvalue
                lv.ok = true;
                lv.key = varName(vp->varp()) + "[" + idx.text + "]";
                lv.text = lv.key;
                lv.width = ap->width();
                lv.refs = idx.refs;
                return lv;
            }
            SMem& m = mit->second;
            if (!m.asRegs) {
                lv.ok = true;
                lv.memVarp = vp->varp();
                lv.idx = idx;
                lv.width = m.dataWidth;
                lv.key = m.name + "[" + idx.text + "]";
                lv.text = lv.key;
                return lv;
            }
            if (idx.hasVal) {
                const int64_t k = static_cast<int64_t>(idx.val);
                if (k < 0 || k >= m.depth) {
                    warnNode(lhsp, "constant index out of range for " + m.name);
                    return lv;
                }
                lv.ok = true;
                lv.key = m.regNames[k];
                lv.text = lv.key;
                lv.width = m.dataWidth;
                return lv;
            }
            lv.ok = true;
            lv.memDynamic = true;
            lv.memSmallVarp = vp->varp();
            lv.idx = idx;
            lv.width = m.dataWidth;
            lv.key = m.name + "[" + idx.text + "]";
            lv.text = lv.key;
            return lv;
        }
        warnNode(lhsp, "unsupported assignment target");
        return lv;
    }

    // ---- if / case ----
    void lowerIf(AstIf* ip, Env& env) {
        const SExpr cond = materialize(toBool(lowerExpr(ip->condp(), env)));
        if (cond.hasVal) {
            lowerStmts(cond.val ? ip->thensp() : ip->elsesp(), env);
            return;
        }
        Env thenEnv = env;
        Env elseEnv = env;
        thenEnv.pending.clear();
        elseEnv.pending.clear();
        m_pathCond.emplace_back(cond, false);
        lowerStmts(ip->thensp(), thenEnv);
        m_pathCond.pop_back();
        m_pathCond.emplace_back(cond, true);
        lowerStmts(ip->elsesp(), elseEnv);
        m_pathCond.pop_back();
        mergeBranches(cond, thenEnv, elseEnv, env);
    }

    // Merge two branch environments into env (sv_tran_struct structural_if_as_mux)
    void mergeBranches(const SExpr& cond, Env& thenEnv, Env& elseEnv, Env& env) {
        const SExpr ncond = notBit(cond);
        // Pending halts inside the branches apply only under their branch condition
        for (Env::Pending& p : thenEnv.pending) {
            p.cond = andBits(cond, p.cond);
            env.pending.push_back(p);
        }
        for (Env::Pending& p : elseEnv.pending) {
            p.cond = andBits(ncond, p.cond);
            env.pending.push_back(p);
        }
        thenEnv.pending.clear();
        elseEnv.pending.clear();
        if (thenEnv.halted && !elseEnv.halted) {
            env.pending.push_back({cond, thenEnv.haltTarget, std::make_shared<Env>(thenEnv)});
            env.cur = elseEnv.cur;
            env.next = elseEnv.next;
            env.order = elseEnv.order;
            return;
        }
        if (elseEnv.halted && !thenEnv.halted) {
            env.pending.push_back({ncond, elseEnv.haltTarget, std::make_shared<Env>(elseEnv)});
            env.cur = thenEnv.cur;
            env.next = thenEnv.next;
            env.order = thenEnv.order;
            return;
        }
        if (thenEnv.halted && elseEnv.halted) {
            if (thenEnv.haltTarget != elseEnv.haltTarget) {
                // Different targets: keep the inner one live, record the outer
                env.pending.push_back({cond, thenEnv.haltTarget, std::make_shared<Env>(thenEnv)});
                env.cur = elseEnv.cur;
                env.next = elseEnv.next;
                env.order = elseEnv.order;
                env.halted = true;
                env.haltTarget = elseEnv.haltTarget;
                return;
            }
            env.halted = true;
            env.haltTarget = thenEnv.haltTarget;
        }
        // Arms that cut a variable into different slices are merged whole
        {
            std::set<std::string> bases;
            for (const Env* b : {&thenEnv, &elseEnv}) {
                for (const auto& kv : b->next) {
                    std::string base;
                    int lo, w;
                    if (splitSliceKey(kv.first, base, lo, w)) bases.insert(base);
                }
            }
            for (const std::string& base : bases) {
                std::vector<std::pair<int, int>> iv;
                sliceIntervals(thenEnv.next, base, iv);
                sliceIntervals(elseEnv.next, base, iv);
                if (!slicesOverlap(iv)) continue;
                const bool cur = !m_seq;
                foldToWhole(thenEnv, base, cur);
                foldToWhole(elseEnv, base, cur);
                // the arms began as copies of env, so its slices are in both
                env.eraseNextSlices(base);
                if (cur) eraseSlices(env.cur, base);
            }
        }
        // A slice both arms no longer hold was taken over in each of them, by a write of the
        // whole variable or by a wider slice: it is not env's any more either.  Left in, it
        // would sit beside (and, laid out by position, over) what the arms put in its place.
        {
            std::string base;
            int lo, w;
            bool any = false;
            for (auto it = env.next.begin(); it != env.next.end();) {
                if (splitSliceKey(it->first, base, lo, w) && !thenEnv.next.count(it->first)
                    && !elseEnv.next.count(it->first)) {
                    it = env.next.erase(it);
                    any = true;
                } else {
                    ++it;
                }
            }
            if (any)
                env.order.erase(
                    std::remove_if(env.order.begin(), env.order.end(),
                                   [&](const std::string& k) { return !env.next.count(k); }),
                    env.order.end());
            for (auto it = env.cur.begin(); it != env.cur.end();) {
                if (splitSliceKey(it->first, base, lo, w) && !thenEnv.cur.count(it->first)
                    && !elseEnv.cur.count(it->first))
                    it = env.cur.erase(it);
                else
                    ++it;
            }
        }
        // next: keys driven by either branch
        std::vector<std::string> keys;
        for (const std::string& k : thenEnv.order) keys.push_back(k);
        for (const std::string& k : elseEnv.order) {
            if (!thenEnv.next.count(k)) keys.push_back(k);
        }
        for (const std::string& key : keys) {
            const bool inThen = thenEnv.next.count(key);
            const bool inElse = elseEnv.next.count(key);
            // a name left in `order` by a key since replaced (a whole write over slices): what
            // took its place is merged under its own key
            if (!inThen && !inElse) continue;
            SExpr tv;
            SExpr ev;
            if (inThen) tv = thenEnv.next.at(key);
            if (inElse) ev = elseEnv.next.at(key);
            // A branch that does not write `key` itself may still write it
            // through the other granularity: the whole register when `key`
            // is a slice (reset: x <= CONST; else: x[7:0] <= ...), or slices
            // when `key` is the whole register.  Only then is the value the
            // one from before the branch.
            auto missing = [&](const std::string& k, const Env& b) -> SExpr {
                std::string base;
                int lo, w;
                if (splitSliceKey(k, base, lo, w)) {
                    // the branch may hold these bits in a slice of another cut, which is
                    // newer than any value of the whole variable it has
                    std::vector<std::pair<int, int>> iv;
                    sliceIntervals(b.next, base, iv);
                    for (const auto& e : iv) {
                        if (e.first < lo + w && lo < e.first + e.second)
                            return readKey(k, b, false);
                    }
                    const auto wit = b.next.find(base);
                    if (wit != b.next.end()) return sliceOf(wit->second, lo, w);
                    return priorNext(k, env);
                }
                const std::string pfx = k + "[";
                const auto sit = b.next.lower_bound(pfx);
                if (sit != b.next.end() && sit->first.compare(0, pfx.size(), pfx) == 0) {
                    return assembleFromMap(k, materialize(priorNext(k, env)), b.next);
                }
                return priorNext(k, env);
            };
            if (!inThen) tv = missing(key, thenEnv);
            if (!inElse) ev = missing(key, elseEnv);
            if (tv.text == ev.text) {
                env.setNext(key, tv);
                continue;
            }
            const SExpr v = genMux(cond, materialize(ev), materialize(tv), widthOfKey(key));
            env.setNext(key, v);
        }
        // cur: what later reads see
        std::set<std::string> ckeys;
        for (const auto& kv : thenEnv.cur) ckeys.insert(kv.first);
        for (const auto& kv : elseEnv.cur) ckeys.insert(kv.first);
        for (const std::string& key : ckeys) {
            const SExpr tv = readKey(key, thenEnv, true);
            const SExpr ev = readKey(key, elseEnv, true);
            if (tv.text == ev.text) {
                env.cur[key] = tv;
                continue;
            }
            env.cur[key] = genMux(cond, materialize(ev), materialize(tv), widthOfKey(key));
        }
    }
    // Value `key` had before a branch that did not assign it
    SExpr priorNext(const std::string& key, const Env& env) {
        const auto it = env.next.find(key);
        if (it != env.next.end()) return it->second;
        {
            std::string base;
            int lo, w;
            if (splitSliceKey(key, base, lo, w)) {
                const auto wit = env.next.find(base);
                if (wit != env.next.end()) return sliceOf(wit->second, lo, w);
            }
        }
        // Hold.  In a combinational block finishBlock finds the paths that
        // hold and decides whether they are a latch or an error.
        if (m_seq || m_latch || (m_comb && !m_localKeys.count(rootIdent(key)))) {
            return readKey(key, env, false);
        }
        warn("Incomplete if for " + key + " - using default 0");
        return constExpr(0, widthOfKey(key));
    }

    // Fold halted alternative paths (returns) back into the live environment
    void foldPending(Env& env, const AstJumpBlock* target) {
        std::vector<Env::Pending> keep;
        std::vector<Env::Pending> fold;
        for (Env::Pending& p : env.pending) {
            if (target == nullptr || p.target == target) {
                fold.push_back(p);
            } else {
                keep.push_back(p);
            }
        }
        env.pending = keep;
        for (auto it = fold.rbegin(); it != fold.rend(); ++it) {
            const Env& h = *it->env;
            std::vector<std::string> keys = env.order;
            for (const std::string& k : h.order) {
                if (!env.next.count(k)) keys.push_back(k);
            }
            for (const std::string& key : keys) {
                const SExpr live = env.next.count(key) ? env.next.at(key) : priorNext(key, env);
                const SExpr hv = h.next.count(key) ? h.next.at(key) : priorNext(key, env);
                if (live.text == hv.text) continue;
                env.setNext(key,
                            genMux(it->cond, materialize(live), materialize(hv), widthOfKey(key)));
            }
            std::set<std::string> ckeys;
            for (const auto& kv : env.cur) ckeys.insert(kv.first);
            for (const auto& kv : h.cur) ckeys.insert(kv.first);
            for (const std::string& key : ckeys) {
                const SExpr live = readKey(key, env, true);
                const SExpr hv = readKey(key, h, true);
                if (live.text == hv.text) continue;
                env.cur[key]
                    = genMux(it->cond, materialize(live), materialize(hv), widthOfKey(key));
            }
        }
    }

    // ---- case: static analysis, keyword check, then structure ----
    //
    // The labels are analysed before any hardware is built.  "Full" means
    // every selector value matches some label; "parallel" means no value
    // matches labels of two different items.  A unique/unique0/priority
    // keyword is a claim about those properties: when the analysis decides a
    // property the claim is checked against it and a false claim is an
    // error; only when the analysis cannot decide is the claim trusted.
    // full_case/parallel_case comments are not claims the netlist honours.
    //
    // Structure: every item becomes a hit signal (expr == c1) | (expr == c2)
    // ...  A case that is not parallel keeps its priority as a mux chain in
    // item order.  A parallel case is a balanced tree, each node selecting
    // on whether any item of its left half hits.  A full case tests no hit
    // on its last path, and a default it can never reach is dropped; a case
    // that is not full falls through to its default or, without one, holds.
    // Everything goes through the generic if-merge so blocking semantics
    // stay right.
    enum class CaseProp : uint8_t { NO, YES, UNKNOWN };
    struct CaseFacts final {
        CaseProp full = CaseProp::UNKNOWN;  // ignoring any default
        CaseProp parallel = CaseProp::UNKNOWN;
        uint64_t unmatched = 0;  // a value no label matches, when full is NO
        uint64_t overlap = 0;  // a value two items match, when parallel is NO
    };
    // A constant label as the selector values it matches: (v & mask) == value
    struct CaseCube final {
        uint64_t mask;
        uint64_t value;
        int item;  // index of its case item
    };
    // Labels that test at most this many selector bits between them are
    // decided by visiting every combination of those bits
    static constexpr int CASE_ENUMERATE_MAX_BITS = 16;

    // False when a label is not a constant the analysis models (a variable,
    // an inside range, or X/Z bits that are not wildcards and so never match
    // 2-state hardware).  Wildcards follow caseMatch.
    static bool caseCubes(const AstCase* cp, int width, std::vector<CaseCube>& cubes) {
        int item = 0;
        for (AstCaseItem* ip = cp->itemsp(); ip; ip = VN_AS(ip->nextp(), CaseItem), ++item) {
            if (ip->isDefault()) continue;
            for (AstNodeExpr* condp = ip->condsp(); condp;
                 condp = VN_AS(condp->nextp(), NodeExpr)) {
                const AstConst* const kp = VN_CAST(condp, Const);
                if (!kp || kp->num().width() < width) return false;
                const V3Number& num = kp->num();
                uint64_t mask = 0;
                uint64_t value = 0;
                for (int b = 0; b < width; ++b) {
                    const bool wild = cp->casex() ? num.bitIsXZ(b) : cp->casez() && num.bitIsZ(b);
                    if (wild) continue;
                    if (num.bitIsXZ(b)) return false;
                    mask |= 1ULL << b;
                    if (num.bitIs1(b)) value |= 1ULL << b;
                }
                cubes.push_back({mask, value, item});
            }
        }
        return true;
    }
    static CaseFacts analyzeCase(const AstCase* cp) {
        CaseFacts f;
        const int width = cp->exprp()->width();
        std::vector<CaseCube> cubes;
        if (width > 64 || !caseCubes(cp, width, cubes)) return f;
        // Bits no label tests cannot change which labels match
        std::vector<int> tested;
        uint64_t testedMask = 0;
        for (const CaseCube& c : cubes) testedMask |= c.mask;
        for (int b = 0; b < width; ++b) {
            if ((testedMask >> b) & 1) tested.push_back(b);
        }
        if (static_cast<int>(tested.size()) <= CASE_ENUMERATE_MAX_BITS) {
            f.full = CaseProp::YES;
            f.parallel = CaseProp::YES;
            for (uint64_t k = 0; k < (1ULL << tested.size()); ++k) {
                uint64_t v = 0;
                for (size_t i = 0; i < tested.size(); ++i) {
                    if ((k >> i) & 1) v |= 1ULL << tested[i];
                }
                int firstItem = -1;
                bool twoItems = false;
                for (const CaseCube& c : cubes) {
                    if ((v & c.mask) != c.value) continue;
                    if (firstItem < 0) {
                        firstItem = c.item;
                    } else if (c.item != firstItem) {
                        twoItems = true;
                        break;
                    }
                }
                if (firstItem < 0 && f.full == CaseProp::YES) {
                    f.full = CaseProp::NO;
                    f.unmatched = v;
                }
                if (twoItems && f.parallel == CaseProp::YES) {
                    f.parallel = CaseProp::NO;
                    f.overlap = v;
                }
            }
            return f;
        }
        // Otherwise decided only when every label is an exact value.
        // Fewer labels than 2^width values cannot be full; sorting finds
        // values that two items share.
        const uint64_t all = width == 64 ? ~0ULL : (1ULL << width) - 1;
        for (const CaseCube& c : cubes) {
            if (c.mask != all) return f;
        }
        std::sort(cubes.begin(), cubes.end(),
                  [](const CaseCube& a, const CaseCube& b) { return a.value < b.value; });
        f.full = CaseProp::NO;
        f.parallel = CaseProp::YES;
        uint64_t expect = 0;  // smallest value not yet seen
        bool foundGap = false;
        for (size_t i = 0; i < cubes.size(); ++i) {
            if (!foundGap && cubes[i].value > expect) foundGap = true;
            if (!foundGap && cubes[i].value == expect) ++expect;
            if (i && cubes[i].value == cubes[i - 1].value && cubes[i].item != cubes[i - 1].item
                && f.parallel == CaseProp::YES) {
                f.parallel = CaseProp::NO;
                f.overlap = cubes[i].value;
            }
        }
        f.unmatched = expect;
        return f;
    }
    // Check the case's keyword against what the analysis proved and decide
    // which properties the structure may rely on
    void checkCaseKeyword(AstCase* cp, const CaseFacts& f, bool hasDefault, bool& full,
                          bool& parallel) {
        const bool claimsFull = cp->uniquePragma() || cp->priorityPragma();
        const bool claimsParallel = cp->uniquePragma() || cp->unique0Pragma();
        const std::string kw = cp->uniquePragma()    ? "unique"
                               : cp->unique0Pragma() ? "unique0"
                                                     : "priority";
        const int width = cp->exprp()->width();
        if (claimsParallel && f.parallel == CaseProp::NO) {
            cp->v3error("'" << kw << " case' items overlap: selector value "
                            << constText(f.overlap, width) << " matches more than one item"
                            << " (IEEE 1800-2023 12.5.3)");
        }
        // --struct-only-full-case: a unique/priority case that names fewer values than its
        // selector can hold is the designer's claim that the others never occur (a 5-bit
        // counter that stops at 17), which is how vendor tools read the keyword; without
        // the option it is an error, since the netlist would then need a latch
        const bool trustKeyword = claimsFull && !hasDefault && f.full == CaseProp::NO
                                  && v3Global.opt.structOnlyFullCase();
        if (trustKeyword) {
            warnNode(cp, "'" + kw + " case' is not full (selector value "
                             + constText(f.unmatched, width)
                             + " matches no item); taken as never occurring"
                               " (--struct-only-full-case)");
        } else if (claimsFull && !hasDefault && f.full == CaseProp::NO) {
            cp->v3error("'" << kw << " case' is not full: selector value "
                            << constText(f.unmatched, width)
                            << " matches no item and there is no default"
                            << " (IEEE 1800-2023 12.5.3)");
        }
        full = f.full == CaseProp::YES || trustKeyword;
        parallel = f.parallel == CaseProp::YES;
        if (cp->fullPragma() || cp->parallelPragma()) {
            if (v3Global.opt.structOnlyFullCase()) {
                // --struct-only-full-case: the pragma is a synthesis don't-care
                // claim, as vendor tools and yosys read it.  full_case: selector
                // values no item matches never occur, so the last item is taken
                // on them instead of holding (no latch).  parallel_case: items
                // never overlap, so a balanced tree may pick either.
                if (cp->fullPragma() && !hasDefault) full = true;
                if (cp->parallelPragma()) parallel = true;
            } else {
                warnNode(cp, "full_case/parallel_case pragma ignored; the netlist follows"
                             " the case's own semantics (use unique/unique0/priority,"
                             " or --struct-only-full-case)");
            }
        }
        if (f.full == CaseProp::UNKNOWN && claimsFull && !hasDefault) {
            full = true;
            warnNode(cp, "fullness of case not decidable; trusting '" + kw + "'");
        }
        if (f.parallel == CaseProp::UNKNOWN && claimsParallel) {
            parallel = true;
            warnNode(cp, "overlap of case items not decidable; trusting '" + kw + "'");
        }
    }

    // The arm (index into CaseArms::arms, -1 for none) that every
    // combination of the selector bits the labels test selects, first match
    // first, when the analysis can enumerate them; tested empty otherwise
    struct CaseTable final {
        std::vector<int> tested;  // selector bit of each table index bit
        std::vector<int> arm;  // per combination
    };
    static CaseTable caseTable(const AstCase* cp) {
        CaseTable t;
        const int width = cp->exprp()->width();
        std::vector<CaseCube> cubes;
        if (width > 64 || !caseCubes(cp, width, cubes)) return t;
        uint64_t testedMask = 0;
        for (const CaseCube& c : cubes) testedMask |= c.mask;
        std::vector<int> tested;
        for (int b = 0; b < width; ++b) {
            if ((testedMask >> b) & 1) tested.push_back(b);
        }
        if (tested.empty() || static_cast<int>(tested.size()) > CASE_ENUMERATE_MAX_BITS) {
            return t;
        }
        std::vector<int> armOfItem;  // case item index -> arm index (defaults skipped)
        int nextArm = 0;
        for (AstCaseItem* ip = cp->itemsp(); ip; ip = VN_AS(ip->nextp(), CaseItem)) {
            armOfItem.push_back(ip->isDefault() ? -1 : nextArm++);
        }
        t.tested = tested;
        t.arm.assign(1ULL << tested.size(), -1);
        for (uint64_t k = 0; k < t.arm.size(); ++k) {
            uint64_t v = 0;
            for (size_t i = 0; i < tested.size(); ++i) {
                if ((k >> i) & 1) v |= 1ULL << tested[i];
            }
            for (const CaseCube& c : cubes) {
                if ((v & c.mask) == c.value) {
                    t.arm[k] = armOfItem[c.item];
                    break;
                }
            }
        }
        return t;
    }
    // Leaves of the selector-bit tree over table entries [lo, hi)
    static size_t caseTreeLeaves(const CaseTable& t, size_t lo, size_t hi) {
        if (std::all_of(t.arm.begin() + lo, t.arm.begin() + hi,
                        [&](int a) { return a == t.arm[lo]; })) {
            return 1;
        }
        const size_t mid = lo + (hi - lo) / 2;
        return caseTreeLeaves(t, lo, mid) + caseTreeLeaves(t, mid, hi);
    }
    struct CaseArms final {
        std::vector<std::pair<SExpr, AstCaseItem*>> arms;  // (hit, item)
        AstCaseItem* defaultp = nullptr;  // nullptr when absent or unreachable
        bool parallel = false;
        std::map<std::pair<size_t, size_t>, SExpr> anyHit;  // shared OR trees
    };
    void lowerCase(AstCase* cp, Env& env) {
        const SExpr sel = materialize(lowerExpr(cp->exprp(), env));
        CaseArms ca;
        for (AstCaseItem* ip = cp->itemsp(); ip; ip = VN_AS(ip->nextp(), CaseItem)) {
            if (ip->isDefault()) {
                ca.defaultp = ip;
            } else {
                ca.arms.emplace_back(SExpr{}, ip);
            }
        }
        bool full = false;
        checkCaseKeyword(cp, analyzeCase(cp), ca.defaultp != nullptr, full, ca.parallel);
        if (full) ca.defaultp = nullptr;  // unreachable
        // Constant labels testing few selector bits: steer by those bits
        const CaseTable table = caseTable(cp);
        if (!table.tested.empty()
            && caseTreeLeaves(table, 0, table.arm.size()) <= 2 * ca.arms.size() + 2) {
            lowerCaseBits(ca, table, sel, 0, table.arm.size(), env);
            return;
        }
        for (auto& arm : ca.arms) {
            AstCaseItem* const ip = arm.second;
            SExpr hit = constExpr(0, 1);
            bool first = true;
            for (AstNodeExpr* condp = ip->condsp(); condp;
                 condp = VN_AS(condp->nextp(), NodeExpr)) {
                SExpr one;
                if (VN_IS(condp, InsideRange)) {
                    AstInsideRange* const rp = VN_AS(condp, InsideRange);
                    const SExpr lo = lowerExpr(rp->lhsp(), env);
                    const SExpr hi = lowerExpr(rp->rhsp(), env);
                    one = andBits(genBinary("comparator_gte", sel, lo, sel.width, 1),
                                  genBinary("comparator_lte", sel, hi, sel.width, 1));
                } else {
                    one = caseMatch(cp, sel, condp, env);
                }
                hit = first ? one : orBits(hit, one);
                first = false;
            }
            arm.first = materialize(hit);
        }
        lowerCaseRange(ca, 0, ca.arms.size(), full, env);
    }
    // Lower table entries [lo, hi): one arm (or the fall-through) when they
    // all select it, else a mux on the next selector bit down
    void lowerCaseBits(CaseArms& ca, const CaseTable& t, const SExpr& sel, size_t lo, size_t hi,
                       Env& env) {
        const int arm = t.arm[lo];
        if (std::all_of(t.arm.begin() + lo, t.arm.begin() + hi, [&](int a) { return a == arm; })) {
            if (arm >= 0) {
                lowerStmts(ca.arms[arm].second->stmtsp(), env);
            } else if (ca.defaultp) {
                lowerStmts(ca.defaultp->stmtsp(), env);
            }
            return;
        }
        const size_t mid = lo + (hi - lo) / 2;
        int bit = 0;
        while ((size_t{2} << bit) < hi - lo) ++bit;
        const SExpr cond = sliceOf(sel, t.tested[bit], 1);
        lowerBranches(
            cond, [&](Env& e) { lowerCaseBits(ca, t, sel, mid, hi, e); },
            [&](Env& e) { lowerCaseBits(ca, t, sel, lo, mid, e); }, env);
    }
    // Lower thenFn under cond and elseFn under !cond, merged as lowerIf does
    template <typename ThenFn, typename ElseFn>
    void lowerBranches(const SExpr& cond, ThenFn thenFn, ElseFn elseFn, Env& env) {
        if (cond.hasVal) {
            if (cond.val) {
                thenFn(env);
            } else {
                elseFn(env);
            }
            return;
        }
        Env thenEnv = env;
        Env elseEnv = env;
        thenEnv.pending.clear();
        elseEnv.pending.clear();
        m_pathCond.emplace_back(cond, false);
        thenFn(thenEnv);
        m_pathCond.pop_back();
        m_pathCond.emplace_back(cond, true);
        elseFn(elseEnv);
        m_pathCond.pop_back();
        mergeBranches(cond, thenEnv, elseEnv, env);
    }
    // OR of the hits of arms [lo, hi), shared between tree levels
    SExpr caseAnyHit(CaseArms& ca, size_t lo, size_t hi) {
        if (hi - lo == 1) return ca.arms[lo].first;
        const auto it = ca.anyHit.find({lo, hi});
        if (it != ca.anyHit.end()) return it->second;
        const size_t mid = (lo + hi) / 2;
        const SExpr r = materialize(orBits(caseAnyHit(ca, lo, mid), caseAnyHit(ca, mid, hi)));
        ca.anyHit.emplace(std::make_pair(lo, hi), r);
        return r;
    }
    // Lower arms [lo, hi) and the fall-through after them; someHit: one of
    // them is known to match, so there is no fall-through and the last arm
    // left needs no test.  Earlier arms always go left, so item priority is
    // kept whichever split is used.
    void lowerCaseRange(CaseArms& ca, size_t lo, size_t hi, bool someHit, Env& env) {
        if (lo == hi) {
            if (ca.defaultp) lowerStmts(ca.defaultp->stmtsp(), env);
            return;
        }
        if (hi - lo == 1 && someHit) {
            lowerStmts(ca.arms[lo].second->stmtsp(), env);
            return;
        }
        const size_t mid = ca.parallel ? std::max(lo + 1, (lo + hi) / 2) : lo + 1;
        lowerBranches(
            caseAnyHit(ca, lo, mid), [&](Env& e) { lowerCaseRange(ca, lo, mid, true, e); },
            [&](Env& e) { lowerCaseRange(ca, mid, hi, someHit, e); }, env);
    }
    SExpr orBits(const SExpr& a, const SExpr& b) {
        if (a.hasVal) return a.val ? a : b;
        if (b.hasVal) return b.val ? b : a;
        return genBinary("bitwise_or", a, b, 1, 1);
    }
    // One case label: plain equality, or a masked compare for casez/casex
    // wildcard bits.
    SExpr caseMatch(AstCase* cp, const SExpr& sel, AstNodeExpr* condp, Env& env) {
        if (const AstConst* const kp = VN_CAST(condp, Const)) {
            const V3Number& num = kp->num();
            if ((cp->casez() || cp->casex()) && num.isFourState() && num.width() <= 64) {
                uint64_t mask = 0;
                uint64_t value = 0;
                for (int b = 0; b < num.width(); ++b) {
                    const bool wild = cp->casex() ? num.bitIsXZ(b) : num.bitIsZ(b);
                    if (!wild) {
                        mask |= 1ULL << b;
                        if (num.bitIs1(b)) value |= 1ULL << b;
                    }
                }
                const SExpr masked = genBinary("bitwise_and", sel, constExpr(mask, sel.width),
                                               sel.width, sel.width);
                return genBinary("comparator_eq", masked, constExpr(value, sel.width), sel.width,
                                 1);
            }
        }
        const SExpr c = lowerExpr(condp, env);
        if (sel.hasVal && c.hasVal) return constExpr(sel.val == maskTo(c.val, sel.width), 1);
        return genBinary("comparator_eq", sel, c, sel.width, 1);
    }

    // ---- loops (sv_transform unroll_for_loop, generalised) ----
    void lowerLoop(AstLoop* lp, Env& env) {
        AstLoopTest* const firstTestp = VN_CAST(lp->stmtsp(), LoopTest);
        AstLoopTest* lastTestp = nullptr;
        if (!firstTestp && lp->stmtsp()) {
            AstNode* lastp = lp->stmtsp();
            while (lastp->nextp()) lastp = lastp->nextp();
            lastTestp = VN_CAST(lastp, LoopTest);
        }
        for (int iter = 0;; ++iter) {
            if (iter >= MAX_UNROLL) {
                warnNode(lp, "loop exceeds " + std::to_string(MAX_UNROLL)
                                 + " iterations; remaining iterations dropped");
                return;
            }
            if (firstTestp) {
                const SExpr c = lowerExpr(firstTestp->condp(), env);
                if (!c.hasVal) {
                    warnNode(lp, "loop with non-constant bound cannot be unrolled; dropped");
                    return;
                }
                if (!c.val) return;
            }
            for (AstNode* sp = lp->stmtsp(); sp; sp = sp->nextp()) {
                if (VN_IS(sp, LoopTest)) {
                    if (sp == lastTestp) {
                        const SExpr c = lowerExpr(lastTestp->condp(), env);
                        if (!c.hasVal) {
                            warnNode(lp, "do-while loop with non-constant test; dropped");
                            return;
                        }
                        if (!c.val) return;
                    }
                    continue;
                }
                lowerStmt(sp, env);
                if (env.halted) break;
            }
            if (env.halted) {
                // `break` targets a JumpBlock enclosing the loop; a `continue`
                // targets a block inside the body (already resolved).
                return;
            }
            lowerStmts(lp->contsp(), env);
        }
    }

    // ---- function / task inlining (sv_transform inline_function / inline_task) ----
    SExpr inlineCall(AstNodeFTaskRef* refp, Env& env, const AstVar** retVarOut) {
        AstNodeFTask* const taskp = refp->taskp();
        SExpr zero = constExpr(0, refp->width() > 0 ? refp->width() : 1);
        if (!taskp) {
            warnNode(refp, "unresolved call to " + refp->prettyName());
            return zero;
        }
        if (taskp->dpiImport() || taskp->prototype()) {
            warnNode(refp, "DPI / prototype call to " + refp->prettyName() + " replaced by 0");
            return zero;
        }
        if (m_inlineDepth >= MAX_INLINE_DEPTH) {
            warnNode(refp, "inlining depth exceeded at " + refp->prettyName());
            return zero;
        }
        ++m_inlineDepth;
        const int callId = ++m_callSeq;
        const std::string prefix
            = "fn" + std::to_string(callId) + "__" + sanitizeName(taskp->prettyName()) + "__";
        // Formals in declaration order
        std::vector<AstVar*> formals;
        std::vector<AstVar*> locals;
        collectFtaskVars(taskp->declsp(), formals, locals);  // formals and locals live here
        collectFtaskVars(taskp->stmtsp(), formals, locals);
        AstVar* const retp = taskp->fvarp();
        // Arguments (positional, or by name)
        std::vector<AstNodeExpr*> args(formals.size(), nullptr);
        {
            size_t pos = 0;
            for (AstArg* ap = refp->argsp(); ap; ap = VN_AS(ap->nextp(), Arg)) {
                size_t idx = pos;
                if (!ap->name().empty()) {
                    for (size_t i = 0; i < formals.size(); ++i) {
                        if (formals[i]->name() == ap->name()) idx = i;
                    }
                }
                if (idx < args.size()) args[idx] = ap->exprp();
                ++pos;
            }
        }
        // Bind formals
        std::vector<std::pair<const AstVar*, bool>> bound;  // (var, wasBind)
        std::vector<std::pair<const AstVar*, SExpr>> savedBind;
        std::vector<std::pair<const AstVar*, std::vector<SExpr>>> savedArrBind;
        std::vector<std::pair<const AstVar*, SLVal>> savedAlias;
        std::vector<std::pair<const AstVar*, std::string>> savedLocal;
        std::vector<std::pair<const AstVar*, SExpr>> argInit;  // inputs the body writes
        for (size_t i = 0; i < formals.size(); ++i) {
            AstVar* const fp = formals[i];
            if (fp->direction().isWritable()) {
                SLVal lv;
                if (args[i]) lv = lowerLValue(args[i], env);
                if (!lv.ok) {
                    warnNode(refp, "unconnected output argument " + fp->prettyName());
                    lv.ok = true;
                    lv.key = prefix + sanitizeName(fp->prettyName());
                    lv.text = lv.key;
                    lv.width = fp->width();
                    m_widths[lv.key] = fp->width();
                }
                if (m_alias.count(fp)) savedAlias.emplace_back(fp, m_alias[fp]);
                m_alias[fp] = lv;
                if (fp->direction().isInout() && args[i]) {
                    // inout: initial value is the argument's current value
                    const SExpr v = materialize(lowerExpr(args[i], env));
                    env.cur[lv.key] = v;
                }
            } else if (VN_IS(fp->dtypep()->skipRefp(), UnpackArrayDType)) {
                // an array argument: its elements, read now, as a by-value argument is
                std::vector<SExpr> elems;
                if (!args[i] || !arrayElems(args[i], env, elems)) {
                    errNode(refp, "array argument " + fp->prettyName() + " unsupported");
                    int depth, lo;
                    const int ew = unpackedOf(fp->dtypep(), depth, lo)->width();
                    elems.assign(depth, constExpr(0, ew));
                }
                for (SExpr& e : elems) e = materialize(e);
                if (m_arrBind.count(fp)) savedArrBind.emplace_back(fp, m_arrBind[fp]);
                m_arrBind[fp] = elems;
            } else {
                SExpr v
                    = args[i] ? materialize(lowerExpr(args[i], env)) : constExpr(0, fp->width());
                // An input the body assigns (for (b...) if (mask[b]) base[8*b +: 8] = ...;
                // return base;) is a local of the call that starts as the argument's value,
                // not a name for that value
                const bool written = taskp->exists([&](const AstVarRef* rp) {
                    return rp->varp() == fp && rp->access().isWriteOrRW();
                });
                if (written) {
                    locals.push_back(fp);
                    argInit.emplace_back(fp, v);
                } else {
                    if (m_bind.count(fp)) savedBind.emplace_back(fp, m_bind[fp]);
                    m_bind[fp] = v;
                }
            }
        }
        for (AstVar* const lp : locals) {
            if (m_localKey.count(lp)) savedLocal.emplace_back(lp, m_localKey[lp]);
            const std::string key = prefix + sanitizeName(lp->prettyName());
            m_localKey[lp] = key;
            m_localKeys.insert(key);
            m_widths[key] = lp->width();
        }
        std::string retKey;
        if (retp) {
            if (m_localKey.count(retp)) savedLocal.emplace_back(retp, m_localKey[retp]);
            retKey = prefix + sanitizeName(retp->prettyName());
            m_localKey[retp] = retKey;
            m_localKeys.insert(retKey);
            m_widths[retKey] = retp->width();
        }
        // Execute the body on a copy of the environment so returns fold locally
        Env fenv;
        fenv.cur = env.cur;
        fenv.next = env.next;
        fenv.order = env.order;
        for (const auto& ai : argInit) fenv.cur[m_localKey.at(ai.first)] = ai.second;
        VL_RESTORER(m_seq);
        VL_RESTORER(m_latch);
        const bool wasSeq = m_seq;
        m_seq = false;  // function body: all assignments are blocking temporaries
        m_latch = false;
        {
            // Body statements (skipping the formal/local declarations)
            lowerStmts(taskp->stmtsp(), fenv);
            foldPending(fenv, nullptr);
            fenv.halted = false;
        }
        m_seq = wasSeq;
        SExpr result = zero;
        if (retp) {
            const auto it = fenv.cur.find(retKey);
            if (it != fenv.cur.end()) {
                // slice writes after the last whole one go on top, as for any variable read
                result = assembleFromMap(retKey, it->second, fenv.cur);
            } else {
                const SExpr r = assembleSlices(retKey, constExpr(0, retp->width()), fenv);
                if (r.isConst)
                    warnNode(refp,
                             "function " + refp->prettyName() + " never assigns its return value");
                result = r;
            }
        }
        // Propagate side effects on module-level keys (tasks writing outputs)
        for (const auto& kv : fenv.cur) {
            if (kv.first.compare(0, prefix.size(), prefix) == 0) continue;
            env.cur[kv.first] = kv.second;
        }
        for (const std::string& k : fenv.order) {
            if (k.compare(0, prefix.size(), prefix) == 0) continue;
            const auto nit = fenv.next.find(k);  // as in finishBlock: order can outlive next
            if (nit != fenv.next.end()) env.setNext(k, nit->second);
        }
        // Unbind
        for (AstVar* const fp : formals) {
            m_bind.erase(fp);
            m_arrBind.erase(fp);
            m_alias.erase(fp);
        }
        for (const auto& kv : savedBind) m_bind[kv.first] = kv.second;
        for (const auto& kv : savedArrBind) m_arrBind[kv.first] = kv.second;
        for (const auto& kv : savedAlias) m_alias[kv.first] = kv.second;
        for (AstVar* const lp : locals) {
            m_localKeys.erase(m_localKey.at(lp));
            m_localKey.erase(lp);
        }
        if (retp) {
            m_localKeys.erase(retKey);
            m_localKey.erase(retp);
        }
        for (const auto& kv : savedLocal) m_localKey[kv.first] = kv.second;
        --m_inlineDepth;
        if (retVarOut) *retVarOut = retp;
        return result;
    }
    static void collectFtaskVars(AstNode* nodep, std::vector<AstVar*>& formals,
                                 std::vector<AstVar*>& locals) {
        for (; nodep; nodep = nodep->nextp()) {
            if (AstVar* const vp = VN_CAST(nodep, Var)) {
                if (vp->isFuncReturn())
                    continue;  // the return variable (fvarp), declared with the formals
                if (vp->isIO()) {
                    formals.push_back(vp);
                } else {
                    locals.push_back(vp);
                }
            } else if (AstBegin* const bp = VN_CAST(nodep, Begin)) {
                collectFtaskVars(bp->declsp(), formals, locals);
                collectFtaskVars(bp->stmtsp(), formals, locals);
            } else if (AstIf* const ip = VN_CAST(nodep, If)) {
                collectFtaskVars(ip->thensp(), formals, locals);
                collectFtaskVars(ip->elsesp(), formals, locals);
            } else if (AstJumpBlock* const jp = VN_CAST(nodep, JumpBlock)) {
                collectFtaskVars(jp->stmtsp(), formals, locals);
            } else if (AstLoop* const lp = VN_CAST(nodep, Loop)) {
                collectFtaskVars(lp->stmtsp(), formals, locals);
            } else if (AstCase* const cp = VN_CAST(nodep, Case)) {
                for (AstCaseItem* ip = cp->itemsp(); ip; ip = VN_AS(ip->nextp(), CaseItem)) {
                    collectFtaskVars(ip->stmtsp(), formals, locals);
                }
            }
        }
    }
    void inlineTask(AstTaskRef* refp, Env& env) { inlineCall(refp, env, nullptr); }

    //------------------------------------------------------------------
    // Expressions (sv_tran_struct structural_expr with widths from the AST)

    SExpr lowerExpr(AstNodeExpr* nodep, Env& env) {
        if (!nodep) return constExpr(0, 1);
        const int width = nodep->width() > 0 ? nodep->width() : 1;
        if (AstConst* const cp = VN_CAST(nodep, Const)) return lowerConst(cp);
        if (AstVarRef* const vp = VN_CAST(nodep, VarRef)) return lowerVarRef(vp, env);
        if (AstEnumItemRef* const ep = VN_CAST(nodep, EnumItemRef)) {
            if (ep->itemp()) {
                if (AstConst* const cp = VN_CAST(ep->itemp()->valuep(), Const)) {
                    SExpr e = lowerConst(cp);
                    e.width = width;
                    return e;
                }
            }
            warnNode(nodep, "enum item without constant value");
            return constExpr(0, width);
        }
        if (AstCond* const cp = VN_CAST(nodep, Cond)) {
            const SExpr sel = materialize(toBool(lowerExpr(cp->condp(), env)));
            if (sel.hasVal) return lowerExpr(sel.val ? cp->thenp() : cp->elsep(), env);
            const SExpr in1 = materialize(lowerExpr(cp->thenp(), env));
            const SExpr in0 = materialize(lowerExpr(cp->elsep(), env));
            return genMux(sel, in0, in1, width);
        }
        if (AstSel* const sp = VN_CAST(nodep, Sel)) return lowerSel(sp, env);
        if (AstArraySel* const ap = VN_CAST(nodep, ArraySel)) return lowerArraySel(ap, env);
        if (VN_IS(nodep, StreamL) || VN_IS(nodep, StreamR)) {
            // {<<s{x}}: the s-bit slices of x, taken from its LSB, in reverse
            // order (the partial slice, if any, ends up lowest); {>>s{x}} is
            // the bits as they are.  V3Width leaves the slice size a constant.
            AstNodeBiop* const bp = VN_AS(nodep, NodeBiop);
            const SExpr src = lowerExpr(bp->lhsp(), env);
            const SExpr sz = lowerExpr(bp->rhsp(), env);
            const int w = src.width;
            const int s = (sz.hasVal && sz.val > 0) ? static_cast<int>(sz.val) : 1;
            if (VN_IS(nodep, StreamR) || s >= w) return resize(src, width, false);
            const int n = (w + s - 1) / s;
            if (src.hasVal && w <= 64) {
                uint64_t v = 0;
                for (int k = 0; k < n; ++k) {
                    const int cw = std::min(s, w - k * s);
                    v = (v << cw) | maskTo(src.val >> (k * s), cw);
                }
                return constExpr(v, width);
            }
            const SExpr m = materialize(src);
            std::string text = "{";
            for (int k = 0; k < n; ++k) {
                const SExpr part = sliceOf(m, k * s, std::min(s, w - k * s));
                if (k) text += ", ";
                text += part.text;
            }
            text += "}";
            SExpr e;
            e.text = text;
            e.width = w;
            e.refs = m.refs;
            const SExpr out = newWire(w);
            addAssign(out.text, e);
            return resize(out, width, false);
        }
        if (AstConcat* const cp = VN_CAST(nodep, Concat)) {
            std::vector<AstNodeExpr*> parts;
            flattenConcat(cp, parts);
            std::string text = "{";
            std::vector<std::string> refs;
            std::vector<SExpr> partVals;
            bool allConst = true;
            uint64_t val = 0;
            int total = 0;
            for (size_t i = 0; i < parts.size(); ++i) {
                const SExpr p = materialize(lowerExpr(parts[i], env));
                partVals.push_back(p);
                if (i) text += ", ";
                text += p.text;
                addRefs(refs, p.refs);
                if (p.hasVal && total + p.width <= 64) {
                    val = (val << p.width) | maskTo(p.val, p.width);
                } else {
                    allConst = false;
                }
                total += p.width;
            }
            text += "}";
            if (allConst && total <= 64) return constExpr(val, width);
            SExpr e;
            e.text = text;
            e.width = width;
            e.refs = refs;
            const SExpr w = newWire(width);
            addAssign(w.text, e);
            m_concats.emplace(w.text, std::move(partVals));
            return w;
        }
        if (AstReplicate* const rp = VN_CAST(nodep, Replicate)) {
            const SExpr src = materialize(lowerExpr(rp->srcp(), env));
            const SExpr cnt = lowerExpr(rp->countp(), env);
            if (!cnt.hasVal) {
                warnNode(nodep, "replicate with non-constant count");
                return constExpr(0, width);
            }
            if (src.hasVal && width <= 64) {
                uint64_t v = 0;
                for (uint64_t i = 0; i < cnt.val; ++i) v = (v << src.width) | src.val;
                return constExpr(v, width);
            }
            SExpr e;
            e.text = "{" + std::to_string(cnt.val) + "{" + src.text + "}}";
            e.width = width;
            e.refs = src.refs;
            const SExpr w = newWire(width);
            addAssign(w.text, e);
            return w;
        }
        if (AstFuncRef* const fp = VN_CAST(nodep, FuncRef)) {
            SExpr r = inlineCall(fp, env, nullptr);
            if (r.width != width) r = resize(r, width, r.isSigned);
            return r;
        }
        if (AstNodeUniop* const up = VN_CAST(nodep, NodeUniop)) return lowerUniop(up, env);
        if (m_seq && m_rstAsync && width == 1) {
            // The folded reset of a 1-bit register (see foldedResetGate): lower
            // it as the mux it was, so finishBlock finds the reset and the
            // register gets its asynchronous reset pin
            AstVarRef* rvp = nullptr;
            AstNodeExpr* xp = nullptr;
            bool rneg = false, isAnd = false;
            if (foldedResetGate(nodep, rvp, rneg, isAnd, &xp) && rvp->varp() == m_rstVarp) {
                const SExpr r = toBool(lowerVarRef(rvp, env));
                const SExpr x = lowerExpr(xp, env);
                const SExpr c = constExpr(isAnd ? 0 : 1, 1);
                // And(r): r ? x : 0   And(~r): r ? 0 : x   Or(r): r ? 1 : x   Or(~r): r ? x : 1
                return isAnd != rneg ? genMux(r, c, x, 1) : genMux(r, x, c, 1);
            }
        }
        if (AstNodeStream* const stp = VN_CAST(nodep, NodeStream)) {
            // {<< S {x}} reverses the order of S-bit slices; {>> S {x}} is the identity.
            // A stream is an AstNodeBiop, so it must be taken before lowerBiop.
            const SExpr src = materialize(lowerExpr(stp->lhsp(), env));
            const SExpr slice = lowerExpr(stp->rhsp(), env);
            if (VN_IS(stp, StreamR) || !slice.hasVal || slice.val == 0) {
                return resize(src, width, false);
            }
            const int sw = static_cast<int>(slice.val);
            if (src.hasVal && src.width <= 64) {
                uint64_t v = 0;
                int outPos = 0;
                for (int lo = src.width - sw; lo > -sw; lo -= sw) {
                    const int l = std::max(lo, 0);
                    const int n = std::min(sw, src.width - l);
                    v |= maskTo(src.val >> l, n) << outPos;
                    outPos += n;
                }
                return constExpr(v, width);
            }
            std::string text = "{";
            bool first = true;
            for (int lo = 0; lo < src.width; lo += sw) {
                const int n = std::min(sw, src.width - lo);
                if (!first) text += ", ";
                first = false;
                text += src.text + "[" + std::to_string(lo + n - 1) + ":" + std::to_string(lo)
                        + "]";
            }
            text += "}";
            SExpr e;
            e.text = text;
            e.width = src.width;
            e.refs = src.refs;
            const SExpr w = newWire(src.width);
            addAssign(w.text, e);
            return resize(w, width, false);
        }
        if (AstNodeBiop* const bp = VN_CAST(nodep, NodeBiop)) return lowerBiop(bp, env);
        if (VN_IS(nodep, CastSize) || VN_IS(nodep, CastWrap)) {
            AstNodeExpr* const inner = VN_IS(nodep, CastSize) ? VN_AS(nodep, CastSize)->lhsp()
                                                              : VN_AS(nodep, CastWrap)->lhsp();
            return resize(lowerExpr(inner, env), width, nodep->isSigned());
        }
        if (VN_IS(nodep, ExprStmt)) {
            AstExprStmt* const ep = VN_AS(nodep, ExprStmt);
            lowerStmts(ep->stmtsp(), env);
            return lowerExpr(ep->resultp(), env);
        }
        if (VN_IS(nodep, CReset)) return constExpr(0, width);
        if (VN_IS(nodep, VarXRef)) {
            warnNode(nodep, "hierarchical reference replaced by 0");
            return constExpr(0, width);
        }
        if (VN_IS(nodep, StructSel) || VN_IS(nodep, MemberRef)) {
            warnNode(nodep, "unpacked struct member select replaced by 0");
            return constExpr(0, width);
        }
        if (AstCExpr* const cxp = VN_CAST(nodep, CExpr)) {
            // V3Assert guards every check with a simulator context query
            // (assertOn(), time(), executingFinal(), ...).  None is hardware,
            // and 0 is the value under which the design's own logic stands.
            std::string text;
            for (AstNode* np = cxp->nodesp(); np; np = np->nextp()) {
                if (const AstText* const tp = VN_CAST(np, Text)) text += tp->text();
            }
            if (text.find("_vm_contextp__->") != std::string::npos) {
                warnNode(nodep, "simulator runtime query treated as 0");
                return constExpr(0, width);
            }
        }
        warnNode(nodep, "unsupported expression replaced by 0");
        return constExpr(0, width);
    }

    SExpr lowerConst(AstConst* cp) {
        const V3Number& num = cp->num();
        SExpr e;
        e.isConst = true;
        e.width = num.width();
        e.isSigned = num.isSigned();
        if (num.isString() || num.isDouble()) {
            e.text = num.ascii(true, true);
            e.width = cp->width() > 0 ? cp->width() : 1;
            return e;
        }
        if (num.isFourState()) {
            // X/Z bits are not hardware: clean them to 0 like the OCaml
            // flow's parse_const_value does
            if (num.width() <= 64) {
                uint64_t v = 0;
                for (int b = 0; b < num.width(); ++b)
                    if (num.bitIs1(b)) v |= 1ULL << b;
                return constExpr(v, num.width(), num.isSigned());
            }
            std::string t = num.ascii(true, true);
            for (char& c : t)
                if (c == 'x' || c == 'X' || c == 'z' || c == 'Z' || c == '?') c = '0';
            e.text = t;
            return e;
        }
        e.text = num.ascii(true, true);
        if (num.width() <= 64) {
            e.hasVal = true;
            e.val = maskTo(num.toUQuad(), num.width());
        }
        return e;
    }

    SExpr lowerVarRef(AstVarRef* vp, Env& env) {
        const AstVar* const varp = vp->varp();
        const auto bit = m_bind.find(varp);
        if (bit != m_bind.end()) return bit->second;
        const auto ait = m_alias.find(varp);
        if (ait != m_alias.end()) return readKey(ait->second.key, env, true);
        const auto mit = m_mems.find(varp);
        if (mit != m_mems.end()) {
            errNode(vp, "whole-array read of " + mit->second.name + " replaced by 0");
            return constExpr(0, vp->width() > 0 ? vp->width() : 1);
        }
        const std::string name = varName(varp);
        const auto cit = env.cur.find(name);
        // a whole value with slice writes after it (word = x; word[8*k +: 8] = b;):
        // the slices go on top -- setKey erases older slices on a whole write
        if (cit != env.cur.end()) return assembleFromMap(name, cit->second, env.cur);
        SExpr e = identExpr(name, varp->width());
        e.isSigned = varp->isSigned();
        return assembleSlices(name, e, env);
    }
    // `x[lo+:w] = v` entries in the environment override those bits of x
    SExpr assembleSlices(const std::string& name, const SExpr& whole, const Env& env) {
        return assembleFromMap(name, whole, env.cur);
    }
    SExpr assembleSlicesOld(const std::string& name, const SExpr& whole, const Env& env) {
        const std::string pfx = name + "[";
        std::vector<std::pair<int, std::pair<int, SExpr>>> slices;  // (lo, (w, value))
        for (auto it = env.cur.lower_bound(pfx);
             it != env.cur.end() && it->first.compare(0, pfx.size(), pfx) == 0; ++it) {
            const std::string rest = it->first.substr(pfx.size());
            const size_t p = rest.find("+:");
            if (p == std::string::npos) continue;
            char* endp = nullptr;
            const long lo = std::strtol(rest.c_str(), &endp, 10);
            if (endp == rest.c_str() || *endp != '+') continue;  // dynamic index
            const int w = std::atoi(rest.c_str() + p + 2);
            slices.emplace_back(static_cast<int>(lo), std::make_pair(w, it->second));
        }
        if (slices.empty()) return whole;
        std::sort(slices.begin(), slices.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        const SExpr base = materialize(whole);
        std::string text = "{";
        std::vector<std::string> refs;
        int pos = whole.width;
        bool first = true;
        auto piece = [&](const std::string& t, const std::vector<std::string>& r) {
            if (!first) text += ", ";
            first = false;
            text += t;
            addRefs(refs, r);
        };
        for (auto it = slices.rbegin(); it != slices.rend(); ++it) {
            const int lo = it->first;
            const int w = it->second.first;
            if (lo + w > pos) continue;  // overlapping: keep the later-sorted one
            if (lo + w < pos) {
                piece(base.text + "[" + std::to_string(pos - 1) + ":" + std::to_string(lo + w)
                          + "]",
                      base.refs);
            }
            const SExpr v = materialize(it->second.second);
            piece(v.text, v.refs);
            pos = lo;
        }
        if (pos > 0) piece(base.text + "[" + std::to_string(pos - 1) + ":0]", base.refs);
        text += "}";
        SExpr e;
        e.text = text;
        e.width = whole.width;
        e.refs = refs;
        const SExpr w = newWire(whole.width);
        addAssign(w.text, e);
        return w;
    }

    SExpr lowerSel(AstSel* sp, Env& env) {
        const int w = sp->widthConst();
        SExpr base = materialize(lowerExpr(sp->fromp(), env));
        int cmpBits = 0;
        const Affine af = exprAffine(sp->lsbp(), env);
        const std::vector<long long> places
            = w > 0 ? indexPlaces(af, sp->lsbp()->width(), base.width - w + 1, cmpBits)
                    : std::vector<long long>{};
        if (!places.empty() && places.size() <= MAX_ELEMENT_MUX) {
            // vector[mul * v + add +: w] (arr[i] and arr[i].field of a packed array are that):
            // the places v can make it, behind a mux tree on v's bits, log2(n) deep. A level
            // whose bit of v is constant folds away in the netlist, where a compare against
            // each place would keep every one behind a mux, and a select at a variable bit
            // position costs a mux per position and bit. Past the vector reads as zero.
            const int n = static_cast<int>(places.size());
            const SExpr idx
                = materialize(sliceOf(materialize(lowerExpr(af.varp, env)), 0, cmpBits));
            int nb = 0;
            while ((1 << nb) < n) ++nb;
            const std::function<SExpr(int, int)> tree = [&](int lo, int bit) -> SExpr {
                if (lo >= n) return constExpr(0, w);
                if (bit < 0) {
                    if (places[lo] < 0) return constExpr(0, w);
                    return materialize(sliceOf(base, static_cast<int>(places[lo]), w));
                }
                if (bit >= idx.width) return tree(lo, bit - 1);  // v too narrow to reach: bit 0
                return genMux(materialize(sliceOf(idx, bit, 1)), materialize(tree(lo, bit - 1)),
                              materialize(tree(lo + (1 << bit), bit - 1)), w);
            };
            SExpr acc = tree(0, nb - 1);
            if (idx.width > nb) {
                const SExpr inRange = materialize(eqConst(sliceOf(idx, nb, idx.width - nb), 0));
                acc = genMux(inRange, materialize(constExpr(0, w)), materialize(acc), w);
            }
            return acc;
        }
        const SExpr lsbE = lowerExpr(sp->lsbp(), env);
        if (lsbE.hasVal) {
            const int lsb = static_cast<int>(lsbE.val);
            if (base.hasVal) return constExpr(maskTo(base.val >> lsb, w), w);
            if (lsb == 0 && w == base.width)
                return base;  // whole-width select (e.g. x[0] of a 1-bit x)
            if (base.isConst) {
                const SExpr wb = newWire(base.width);
                addAssign(wb.text, base);
                base = wb;
            }
            // Partial key hit: a blocking write to exactly this slice
            const std::string key
                = base.text + "[" + std::to_string(lsb) + "+:" + std::to_string(w) + "]";
            const auto it = env.cur.find(key);
            if (it != env.cur.end()) return it->second;
            SExpr e;
            if (w == 1) {
                e.text = base.text + "[" + std::to_string(lsb) + "]";
            } else {
                e.text = base.text + "[" + std::to_string(lsb + w - 1) + ":" + std::to_string(lsb)
                         + "]";
            }
            e.width = w;
            e.refs = base.refs;
            return e;
        }
        const SExpr idx = materialize(lsbE);
        if (base.isConst) {
            const SExpr wb = newWire(base.width);
            addAssign(wb.text, base);
            base = wb;
        }
        SExpr e;
        e.text = base.text + "[" + idx.text + " +: " + std::to_string(w) + "]";
        e.width = w;
        e.refs = base.refs;
        addRefs(e.refs, idx.refs);
        return e;
    }

    SExpr lowerArraySel(AstArraySel* ap, Env& env) {
        const int width = ap->width() > 0 ? ap->width() : 1;
        std::vector<AstNodeExpr*> chain;
        const AstVarRef* const vp = arrayChain(ap, chain);
        if (!vp) {
            errNode(ap, "array read through this expression replaced by 0");
            return constExpr(0, width);
        }
        const std::vector<ArrayDim> dims = arrayDims(vp->varp()->dtypep());
        const auto mit = m_mems.find(vp->varp());
        const bool ram = mit != m_mems.end() && !mit->second.asRegs;
        std::vector<SExpr> indexes;
        for (AstNodeExpr* const ip : chain) indexes.push_back(materialize(lowerExpr(ip, env)));
        if (chain.size() != dims.size()) {
            errNode(ap, "part of an array used as a single value, replaced by 0");
            return constExpr(0, width);
        }
        if (dims.size() > 1 && !ram && !arrayHasElems(vp->varp())) {
            errNode(ap, "array read of " + varName(vp->varp()) + " replaced by 0");
            return constExpr(0, width);
        }
        if (m_arrBind.count(vp->varp()) || (dims.size() > 1 && !ram)) {
            return arrayPick(ap, vp->varp(), dims, indexes, 0, 0, 0, width, env);
        }
        const SExpr idx = dims.size() > 1 ? arrayFlatIndex(dims, indexes) : indexes[0];
        if (mit == m_mems.end()) {
            // array-typed port
            SExpr e;
            e.text = varName(vp->varp()) + "[" + idx.text + "]";
            e.width = width;
            e.refs = {varName(vp->varp())};
            addRefs(e.refs, idx.refs);
            return e;
        }
        SMem& m = mit->second;
        if (m.asRegs) {
            if (idx.hasVal) {
                const int64_t k = static_cast<int64_t>(idx.val);
                if (k < 0 || k >= m.depth) {
                    warnNode(ap, "constant index out of range for " + m.name);
                    return constExpr(0, width);
                }
                return readKey(m.regNames[k], env, true);
            }
            // mux chain over the elements
            SExpr acc = readKey(m.regNames[0], env, true);
            for (int k = 1; k < m.depth; ++k) {
                const SExpr hit = eqConst(idx, static_cast<uint64_t>(k));
                acc = genMux(hit, materialize(acc), materialize(readKey(m.regNames[k], env, true)),
                             m.dataWidth);
            }
            return acc;
        }
        // Big memory: one read port per distinct index expression
        size_t port = m.readIdx.size();
        for (size_t i = 0; i < m.readIdx.size(); ++i) {
            if (m.readIdx[i].text == idx.text) {
                port = i;
                break;
            }
        }
        if (port == m.readIdx.size()) m.readIdx.push_back(idx);
        const std::string rd = m.name + "_rdata" + std::to_string(port + 1);
        m_widths[rd] = m.dataWidth;
        m_readPorts[rd] = {vp->varp(), port};
        return identExpr(rd, m.dataWidth);
    }

    // Zero/sign extend or truncate to `width`
    SExpr resize(const SExpr& in, int width, bool signExtend) {
        if (in.width == width) return in;
        if (in.hasVal) {
            uint64_t v = in.val;
            if (signExtend && in.width < width) v = static_cast<uint64_t>(signExt(v, in.width));
            return constExpr(maskTo(v, width), width, signExtend);
        }
        const SExpr src = materialize(in);
        SExpr e;
        if (width < in.width) {
            e.text = src.text + "[" + std::to_string(width - 1) + ":0]";
        } else if (signExtend) {
            e.text = "{{" + std::to_string(width - in.width) + "{" + src.text + "["
                     + std::to_string(in.width - 1) + "]}}, " + src.text + "}";
        } else {
            e.text = "{{" + std::to_string(width - in.width) + "{1'b0}}, " + src.text + "}";
        }
        e.width = width;
        e.refs = src.refs;
        e.isSigned = signExtend;
        const SExpr w = newWire(width);
        addAssign(w.text, e);
        return w;
    }

    SExpr lowerUniop(AstNodeUniop* up, Env& env) {
        const int width = up->width() > 0 ? up->width() : 1;
        SExpr a = lowerExpr(up->lhsp(), env);
        if (VN_IS(up, Extend)) return resize(a, width, false);
        if (VN_IS(up, ExtendS)) return resize(a, width, true);
        if (VN_IS(up, Signed) || VN_IS(up, Unsigned)) {
            a.isSigned = VN_IS(up, Signed);
            return a;
        }
        if (VN_IS(up, Not)) {
            if (a.hasVal) return constExpr(~a.val, width);
            return genUnary("bitwise_not", materialize(a), width, width);
        }
        if (VN_IS(up, LogNot)) {
            if (a.hasVal) return constExpr(a.val ? 0 : 1, 1);
            return genUnary("logical_not", materialize(toBool(a)), 1, 1);
        }
        if (VN_IS(up, Negate)) {
            if (a.hasVal) return constExpr(0 - a.val, width);
            return genUnary("negator", materialize(a), width, width);
        }
        if (VN_IS(up, RedAnd)) {
            if (a.hasVal) return constExpr(maskTo(a.val, a.width) == maskTo(~0ULL, a.width), 1);
            return genUnary("reduction_and", materialize(a), a.width, 1);
        }
        if (VN_IS(up, RedOr)) {
            if (a.hasVal) return constExpr(a.val != 0, 1);
            return genUnary("reduction_or", materialize(a), a.width, 1);
        }
        if (VN_IS(up, RedXor)) {
            if (a.hasVal) return constExpr(std::bitset<64>(a.val).count() & 1, 1);
            return genUnary("reduction_xor", materialize(a), a.width, 1);
        }
        if (VN_IS(up, CLog2)) {
            if (a.hasVal) {
                int r = 0;
                while ((1ULL << r) < a.val && r < 64) ++r;
                return constExpr(r, width);
            }
            warnNode(up, "$clog2 of non-constant replaced by 0");
            return constExpr(0, width);
        }
        if (VN_IS(up, CountOnes)) {
            if (a.hasVal)
                return constExpr(static_cast<uint64_t>(std::bitset<64>(a.val).count()), width);
            // the number of ones: the bits added up in a balanced tree, each level one bit wider
            const SExpr src = materialize(a);
            if (src.width == 1) return resize(src, width, false);
            std::vector<SExpr> terms;
            for (int i = 0; i < src.width; ++i) terms.push_back(sliceOf(src, i, 1));
            int w = 1;
            while (terms.size() > 1) {
                std::vector<SExpr> sums;
                for (size_t i = 0; i + 1 < terms.size(); i += 2) {
                    sums.push_back(genBinary("adder", materialize(resize(terms[i], w + 1, false)),
                                             materialize(resize(terms[i + 1], w + 1, false)),
                                             w + 1, w + 1));
                }
                if (terms.size() & 1) sums.push_back(resize(terms.back(), w + 1, false));
                terms.swap(sums);
                ++w;
            }
            return resize(terms[0], width, false);
        }
        if (VN_IS(up, IsUnknown)) return constExpr(0, 1);  // no X in hardware
        warnNode(up, "unsupported unary operator replaced by operand");
        return resize(a, width, false);
    }

    struct BiopInfo final {
        const char* prim;
        bool cmp;  // 1-bit result, WIDTH = operand width
        bool shift;  // WIDTH = lhs width
        bool logical;  // operands reduced to 1 bit first
        bool isSigned;
    };
    static bool biopInfo(AstNodeBiop* bp, BiopInfo& info) {
        info = {"", false, false, false, false};
        if (VN_IS(bp, Add))
            info.prim = "adder";
        else if (VN_IS(bp, Sub))
            info.prim = "subtractor";
        else if (VN_IS(bp, Mul))
            info.prim = "multiplier";
        else if (VN_IS(bp, MulS)) {
            info.prim = "multiplier_signed";
            info.isSigned = true;
        } else if (VN_IS(bp, Div))
            info.prim = "divider";
        else if (VN_IS(bp, DivS)) {
            info.prim = "divider_signed";
            info.isSigned = true;
        } else if (VN_IS(bp, ModDiv))
            info.prim = "modulo";
        else if (VN_IS(bp, ModDivS)) {
            info.prim = "modulo_signed";
            info.isSigned = true;
        } else if (VN_IS(bp, And))
            info.prim = "bitwise_and";
        else if (VN_IS(bp, Or))
            info.prim = "bitwise_or";
        else if (VN_IS(bp, Xor))
            info.prim = "bitwise_xor";
        else if (VN_IS(bp, LogAnd)) {
            info.prim = "bitwise_and";
            info.logical = true;
        } else if (VN_IS(bp, LogOr)) {
            info.prim = "bitwise_or";
            info.logical = true;
        } else if (VN_IS(bp, Eq) || VN_IS(bp, EqCase) || VN_IS(bp, EqWild)) {
            info.prim = "comparator_eq";
            info.cmp = true;
        } else if (VN_IS(bp, Neq) || VN_IS(bp, NeqCase) || VN_IS(bp, NeqWild)) {
            info.prim = "comparator_neq";
            info.cmp = true;
        } else if (VN_IS(bp, Lt)) {
            info.prim = "comparator_lt";
            info.cmp = true;
        } else if (VN_IS(bp, LtS)) {
            info.prim = "comparator_lt_signed";
            info.cmp = true;
            info.isSigned = true;
        } else if (VN_IS(bp, Lte)) {
            info.prim = "comparator_lte";
            info.cmp = true;
        } else if (VN_IS(bp, LteS)) {
            info.prim = "comparator_lte_signed";
            info.cmp = true;
            info.isSigned = true;
        } else if (VN_IS(bp, Gt)) {
            info.prim = "comparator_gt";
            info.cmp = true;
        } else if (VN_IS(bp, GtS)) {
            info.prim = "comparator_gt_signed";
            info.cmp = true;
            info.isSigned = true;
        } else if (VN_IS(bp, Gte)) {
            info.prim = "comparator_gte";
            info.cmp = true;
        } else if (VN_IS(bp, GteS)) {
            info.prim = "comparator_gte_signed";
            info.cmp = true;
            info.isSigned = true;
        } else if (VN_IS(bp, ShiftL)) {
            info.prim = "shifter_left";
            info.shift = true;
        } else if (VN_IS(bp, ShiftR)) {
            info.prim = "shifter_right";
            info.shift = true;
        } else if (VN_IS(bp, ShiftRS)) {
            info.prim = "shifter_right_arith";
            info.shift = true;
            info.isSigned = true;
        } else
            return false;
        return true;
    }

    // Constant folding (sv_transform try_eval_const, extended)
    static bool foldBiop(AstNodeBiop* bp, const SExpr& a, const SExpr& b, int width,
                         uint64_t& out) {
        if (!a.hasVal || !b.hasVal || width > 64) return false;
        const uint64_t x = a.val;
        const uint64_t y = b.val;
        const int64_t sx = signExt(x, a.width);
        const int64_t sy = signExt(y, b.width);
        if (VN_IS(bp, Add))
            out = x + y;
        else if (VN_IS(bp, Sub))
            out = x - y;
        else if (VN_IS(bp, Mul))
            out = x * y;
        else if (VN_IS(bp, MulS))
            out = static_cast<uint64_t>(sx * sy);
        else if (VN_IS(bp, Div)) {
            if (!y) return false;
            out = x / y;
        } else if (VN_IS(bp, DivS)) {
            if (!sy) return false;
            out = static_cast<uint64_t>(sx / sy);
        } else if (VN_IS(bp, ModDiv)) {
            if (!y) return false;
            out = x % y;
        } else if (VN_IS(bp, ModDivS)) {
            if (!sy) return false;
            out = static_cast<uint64_t>(sx % sy);
        } else if (VN_IS(bp, And))
            out = x & y;
        else if (VN_IS(bp, Or))
            out = x | y;
        else if (VN_IS(bp, Xor))
            out = x ^ y;
        else if (VN_IS(bp, LogAnd))
            out = (x != 0) && (y != 0);
        else if (VN_IS(bp, LogOr))
            out = (x != 0) || (y != 0);
        else if (VN_IS(bp, Eq) || VN_IS(bp, EqCase) || VN_IS(bp, EqWild))
            out = x == y;
        else if (VN_IS(bp, Neq) || VN_IS(bp, NeqCase) || VN_IS(bp, NeqWild))
            out = x != y;
        else if (VN_IS(bp, Lt))
            out = x < y;
        else if (VN_IS(bp, LtS))
            out = sx < sy;
        else if (VN_IS(bp, Lte))
            out = x <= y;
        else if (VN_IS(bp, LteS))
            out = sx <= sy;
        else if (VN_IS(bp, Gt))
            out = x > y;
        else if (VN_IS(bp, GtS))
            out = sx > sy;
        else if (VN_IS(bp, Gte))
            out = x >= y;
        else if (VN_IS(bp, GteS))
            out = sx >= sy;
        else if (VN_IS(bp, ShiftL))
            out = y >= 64 ? 0 : x << y;
        else if (VN_IS(bp, ShiftR))
            out = y >= 64 ? 0 : x >> y;
        else if (VN_IS(bp, ShiftRS))
            out = static_cast<uint64_t>(y >= 64 ? (sx < 0 ? -1 : 0) : sx >> y);
        else if (VN_IS(bp, Pow)) {
            uint64_t r = 1;
            for (uint64_t i = 0; i < y && i < 64; ++i) r *= x;
            out = r;
        } else
            return false;
        out = maskTo(out, width);
        return true;
    }

    SExpr lowerBiop(AstNodeBiop* bp, Env& env) {
        const int width = bp->width() > 0 ? bp->width() : 1;
        SExpr a = lowerExpr(bp->lhsp(), env);
        SExpr b = lowerExpr(bp->rhsp(), env);
        uint64_t folded = 0;
        if (foldBiop(bp, a, b, width, folded)) return constExpr(folded, width, bp->isSigned());
        BiopInfo info;
        if (!biopInfo(bp, info)) {
            if (VN_IS(bp, Pow) || VN_IS(bp, PowSS) || VN_IS(bp, PowSU) || VN_IS(bp, PowUS)) {
                warnNode(bp, "non-constant power operator replaced by 0");
            } else {
                warnNode(bp, "unsupported binary operator replaced by 0");
            }
            return constExpr(0, width);
        }
        if (info.logical) {
            a = toBool(a);
            b = toBool(b);
        }
        a = materialize(a);
        b = materialize(b);
        int opWidth = width;
        int outWidth = width;
        if (info.cmp) {
            opWidth = std::max(a.width, b.width);
            outWidth = 1;
        } else if (info.shift) {
            opWidth = width;
        } else if (info.logical) {
            opWidth = 1;
        }
        SExpr r = genBinary(info.prim, a, b, opWidth, outWidth);
        r.isSigned = bp->isSigned();
        return r;
    }

    //==================================================================
    // 3. Memory primitives (sv_tran_struct gen_memory_primitive)

    // Read a $readmemh image (words as hex, optional @addr markers, // comments)
    static bool readHexWords(const std::string& path, std::vector<uint64_t>& words) {
        std::vector<std::string> cands = {path};
        if (const char* d = getenv("MEM_INIT_DIR")) cands.push_back(std::string(d) + "/" + path);
        std::ifstream in;
        for (const std::string& c : cands) {
            in.open(c);
            if (in) break;
            in.clear();
        }
        if (!in) return false;
        std::string tok;
        size_t addr = 0;
        std::string line;
        while (std::getline(in, line)) {
            const size_t cpos = line.find("//");
            if (cpos != std::string::npos) line = line.substr(0, cpos);
            std::istringstream ls{line};
            while (ls >> tok) {
                if (tok[0] == '@') {
                    addr = std::stoul(tok.substr(1), nullptr, 16);
                    continue;
                }
                uint64_t v = 0;
                for (const char c : tok) {
                    if (c == '_') continue;
                    const int d = std::isdigit(static_cast<unsigned char>(c)) ? c - '0'
                                  : (std::tolower(c) >= 'a' && std::tolower(c) <= 'f')
                                      ? std::tolower(c) - 'a' + 10
                                      : 0;
                    v = (v << 4) | static_cast<uint64_t>(d);
                }
                if (words.size() <= addr) words.resize(addr + 1, 0);
                words[addr++] = v;
            }
        }
        return true;
    }

    // Asynchronous ROM: a balanced mux2 tree over the address bits with the
    // image words as leaves (what a synthesiser's LUT-ROM is)
    // Two expressions denote the same signal: same text, or wires assigned
    // the same text (`mem_b_addr[9:0]` materialised twice)
    std::string defText(const SExpr& e) {
        if (!e.isIdent) return e.text;
        for (const SItem& it : m_items) {
            if (it.kind == SItem::ASSIGN && it.lhs == e.text) return it.rhs;
        }
        return e.text;
    }
    bool sameSignal(const SExpr& a, const SExpr& b) {
        if (a.text == b.text) return true;
        return defText(a) == defText(b);
    }

    SExpr romTree(const SMem& m, const std::vector<uint64_t>& words, const SExpr& addr) {
        if (addr.hasVal) {  // constant index (a generate loop reading a table)
            const uint64_t k = addr.val;
            return constExpr(k < words.size() ? words[k] : 0, m.dataWidth);
        }
        const SExpr a = materialize(resize(addr, m.addrWidth, false));
        std::vector<SExpr> level;
        const size_t n = size_t{1} << m.addrWidth;
        for (size_t i = 0; i < n; ++i) {
            const size_t k = i + static_cast<size_t>(m.lo < 0 ? 0 : 0);
            level.push_back(constExpr(k < words.size() ? words[k] : 0, m.dataWidth));
        }
        for (int bit = 0; bit < m.addrWidth; ++bit) {
            SExpr sel;
            sel.text = a.text + "[" + std::to_string(bit) + "]";
            sel.width = 1;
            sel.refs = a.refs;
            const SExpr selw = materialize(sel);
            std::vector<SExpr> next;
            for (size_t i = 0; i + 1 < level.size(); i += 2) {
                next.push_back(genMux(selw, level[i], level[i + 1], m.dataWidth));
            }
            level.swap(next);
        }
        return level.empty() ? constExpr(0, m.dataWidth) : level[0];
    }

    void emitMemories() {
        // Deterministic order: by name
        std::vector<SMem*> mems;
        for (auto& kv : m_mems) {
            if (!kv.second.asRegs) mems.push_back(&kv.second);
        }
        std::sort(mems.begin(), mems.end(),
                  [](const SMem* a, const SMem* b) { return a->name < b->name; });
        // Which read-port idents are consumed by ordinary logic (not just by
        // the absorbed register)?
        std::unordered_map<std::string, int> rdUses;
        {
            // Only logic that is still live counts (the enable mux a register
            // was folded out of is dead but still sits in m_items)
            std::unordered_set<std::string> roots;
            for (SMem* const mp : mems) {
                for (const SMem::Write& w : mp->writes) {
                    roots.insert(w.idx.refs.begin(), w.idx.refs.end());
                    roots.insert(w.data.refs.begin(), w.data.refs.end());
                    roots.insert(w.en.refs.begin(), w.en.refs.end());
                }
                for (const SExpr& r : mp->readIdx) roots.insert(r.refs.begin(), r.refs.end());
                for (const SMem::SyncRead& sr : mp->sync) {
                    if (sr.used) roots.insert(sr.en.refs.begin(), sr.en.refs.end());
                }
                if (!mp->clk.text.empty()) roots.insert(mp->clk.refs.begin(), mp->clk.refs.end());
            }
            for (const SDeferredDff& dd : m_deferred)
                roots.insert(dd.en.refs.begin(), dd.en.refs.end());
            const std::vector<bool> alive = markLive(roots);
            for (size_t i = 0; i < m_items.size(); ++i) {
                if (!alive[i]) continue;
                for (const std::string& r : m_items[i].reads) {
                    if (m_readPorts.count(r)) ++rdUses[r];
                }
            }
        }
        std::deque<SMem> laneStore;  // lanes split off below; must outlive the loop
        for (size_t mi = 0; mi < mems.size(); ++mi) {
            SMem& m = *mems[mi];
            if (splitLanes(m, mems, laneStore, rdUses)) continue;
            registeredAddressReads(m, rdUses);
            const size_t nr = m.readIdx.size();
            const size_t nw = m.writes.size();
            if (nr == 0 && nw == 0) {
                warn("memory " + m.name + " is never accessed; dropped");
                continue;
            }
            if (nw > 2)
                errMsg("memory " + m.name + ": " + std::to_string(nw)
                       + " write ports, only 2 supported");
            auto rdName = [&](size_t i) { return m.name + "_rdata" + std::to_string(i + 1); };
            auto declRd = [&](size_t i) {
                SDecl d;
                d.name = rdName(i);
                d.width = m.dataWidth;
                d.dir = VDirection::NONE;
                m_wires.push_back(d);
                m_widths[d.name] = m.dataWidth;
            };
            const SExpr clk = m.clk.text.empty() ? memClock() : m.clk;
            const SExpr zeroA = constExpr(0, m.addrWidth);
            const SExpr zeroD = constExpr(0, m.dataWidth);
            auto addr = [&](const SExpr& e) { return resize(e, m.addrWidth, false); };
            std::vector<std::pair<std::string, std::string>> params
                = {{"ADDR_WIDTH", std::to_string(m.addrWidth)},
                   {"DATA_WIDTH", std::to_string(m.dataWidth)}};
            // the words actually used, when fewer than the address reaches: the
            // mapper sizes the block RAM to it (a 2.5 MB ROM is 20 deep blocks, not 32)
            if (m.depth > 0 && m.depth < (1LL << m.addrWidth))
                params.emplace_back("DEPTH", std::to_string(m.depth));
            if (!m.initFile.empty()) {
                params.emplace_back("INIT_FILE", "\"" + m.initFile + "\"");
            } else if (m.hasInitWords) {
                // an image computed from an initial block: written out as a
                // $readmemh file in the build directory, so the primitive (and
                // the mapper's INIT strings) see the same contents
                std::string dir = v3Global.opt.makeDir();
                V3Os::createDir(dir);
                if (!dir.empty() && dir[0] != '/') dir = V3Os::filenameJoin(V3Os::cwd(), dir);
                const std::string f
                    = dir + "/" + sanitizeName(m_modp->prettyName()) + "__" + m.name + ".hex";
                std::ofstream hf{f};
                for (const uint64_t w : m.initWords) hf << std::hex << w << "\n";
                params.emplace_back("INIT_FILE", "\"" + f + "\"");
            }
            // True dual port: two clocked blocks (possibly on different clocks),
            // each writing and synchronously reading one address
            // (`if (en) if (we) mem[a] <= d; else q <= mem[a];`) -> memory_tdp_sync
            if (nw == 2 && nr == 2 && m.sync.size() >= 2 && m.sync[0].used && m.sync[1].used
                && rdUses[rdName(0)] == 0 && rdUses[rdName(1)] == 0) {
                int pair[2] = {-1, -1};
                bool taken[2] = {false, false};
                for (int k = 0; k < 2; ++k) {
                    for (int j = 0; j < 2; ++j) {
                        if (taken[j]) continue;
                        if (sameSignal(m.writes[k].idx, m.readIdx[j])
                            && m.writes[k].clk.text == m.sync[j].clk.text) {
                            pair[k] = j;
                            taken[j] = true;
                            break;
                        }
                    }
                }
                if (pair[0] >= 0 && pair[1] >= 0) {
                    SItem& it = addCell("memory_tdp_sync", m.name + "_inst");
                    it.keep = true;
                    it.params = params;
                    for (int k = 0; k < 2; ++k) {
                        const std::string sfx = std::to_string(k + 1);
                        const SMem::SyncRead& sr = m.sync[pair[k]];
                        const SExpr portClk = m.writes[k].clk.text.empty() ? clk : m.writes[k].clk;
                        pinIn(it, "clk" + sfx, portClk);
                        pinIn(it, "en" + sfx, materialize(orBits(m.writes[k].en, sr.en)));
                        pinIn(it, "we" + sfx, m.writes[k].en);
                        pinIn(it, "addr" + sfx, addr(m.writes[k].idx));
                        pinIn(it, "wdata" + sfx, m.writes[k].data);
                        // READ_FIRST on both ports: it alone gives the other port's read at this
                        // address the old word, as the RTL does.  It also loads this port's output
                        // in every write, which is right when a write is also a read.  When a
                        // write can come without the read, the output is held outside the block
                        // RAM in the cycle after such a write.
                        it.params.emplace_back("READ_FIRST" + sfx, "1");
                        if (!writeImpliesRead(sr.path, m.writes[k].path)) {
                            const std::string raw = sr.q + "__rd";
                            declWire(raw, m.dataWidth);
                            pinOut(it, "rdata" + sfx, raw, {raw});
                            m_regsInBlock.emplace_back(raw, m.dataWidth);
                            SExpr rawE = identExpr(raw, m.dataWidth);
                            rawE.refs = {raw};
                            SExpr qE = identExpr(sr.q, m.dataWidth);
                            qE.refs = sr.qRefs;
                            const SExpr readQ = newWire(1);
                            plainDff(readQ.text, {readQ.text}, sr.en, portClk, 1);
                            const SExpr heldQ = newWire(m.dataWidth);
                            plainDff(heldQ.text, {heldQ.text}, qE, portClk, m.dataWidth);
                            addAssign(sr.q, genMux(readQ, heldQ, rawE, m.dataWidth), sr.qRefs);
                        } else {
                            pinOut(it, "rdata" + sfx, sr.q, sr.qRefs);
                            m_regsInBlock.emplace_back(sr.q, m.dataWidth);
                        }
                    }
                    continue;
                }
            }
            if (nw == 2 && m.writes[0].clk.text != m.writes[1].clk.text) {
                errMsg("memory " + m.name + ": written from two clock domains ("
                       + m.writes[0].clk.text + ", " + m.writes[1].clk.text
                       + ") but not as a true dual port; the primitive gets one clock");
            }
            // Every read port absorbed into a register and consumed nowhere else?
            bool allSync = nr > 0 && nw <= 1;
            for (size_t i = 0; i < nr && allSync; ++i) {
                allSync = i < m.sync.size() && m.sync[i].used && rdUses[rdName(i)] == 0;
            }
            if (!allSync) {
                // Re-emit the registers that were held back for absorption
                for (size_t i = 0; i < nr && i < m.sync.size(); ++i) {
                    if (!m.sync[i].used) continue;
                    for (const SDeferredDff& dd : m_deferred) {
                        if (dd.q != m.sync[i].q) continue;
                        SItem& it = addCell(dd.negedge ? "dffn_en" : "dff_en", newName("dff"));
                        it.params = {{"WIDTH", std::to_string(dd.width)},
                                     {"RESET_VAL", "0"},
                                     {"IS_ASYNC", "0"}};
                        pinIn(it, "clk", dd.clk);
                        it.pins.push_back({"rst", "1'b0"});
                        pinIn(it, "en", dd.en);
                        pinIn(it, "d", dd.d);
                        pinOut(it, "q", dd.q, dd.qRefs);
                    }
                }
            }
            if (nw == 0 && !allSync) {
                // Asynchronous ROM: lower the image to logic
                std::vector<uint64_t> words;
                bool have = false;
                if (m.hasInitWords) {
                    words = m.initWords;
                    have = true;
                } else if (!m.initFile.empty()) {
                    have = readHexWords(m.initFile, words);
                }
                if (!have || m.dataWidth > 64 || m.addrWidth > 16) {
                    if (have) {
                        // An image the logic cannot hold: its data would be lost
                        v3error("Synthesis: memory '"
                                << m.name
                                << "' is never written and its image is too large to"
                                   " lower to logic; its reads would all be 0");
                    } else {
                        // Nothing writes it and there is no image to read.  In
                        // simulation every read is X, of which 0 is a legal
                        // refinement, but a design rarely means this: say so.
                        std::cerr << "%Warning-STRUCT: memory '" << m.name
                                  << "' is never written and has no loadable $readmemh image"
                                  << (m.initFile.empty() ? std::string{} : " (" + m.initFile + ")")
                                  << "; its reads are all 0\n";
                        warn("memory " + m.name
                             + " is never written and has no image; reads are 0");
                    }
                    for (size_t i = 0; i < nr; ++i) {
                        declRd(i);
                        addAssign(rdName(i), zeroD);
                    }
                    continue;
                }
                warn("memory " + m.name + ": " + std::to_string(words.size()) + "-word ROM "
                     + (m.hasInitWords ? std::string("(initial block image)") : m.initFile)
                     + " lowered to a mux tree (asynchronous read)");
                for (size_t i = 0; i < nr; ++i) {
                    declRd(i);
                    addAssign(rdName(i), romTree(m, words, m.readIdx[i]));
                }
                continue;
            }
            // One write port and one synchronous read port on different clocks (an
            // asynchronous FIFO or packet buffer: eth_pkt_buf256 writes on clk and
            // reads on rd_clk): the single-clock primitives would move one side into
            // the other's domain, so it becomes a true dual port, port 1 writing on
            // the write clock, port 2 reading on the read clock
            if (allSync && nw == 1 && nr == 1 && !m.writes[0].clk.text.empty()
                && !m.sync[0].clk.text.empty() && m.writes[0].clk.text != m.sync[0].clk.text) {
                SItem& it = addCell("memory_tdp_sync", m.name + "_inst");
                it.keep = true;
                it.params = params;
                const SMem::SyncRead& sr = m.sync[0];
                pinIn(it, "clk1", m.writes[0].clk);
                pinIn(it, "en1", m.writes[0].en);
                pinIn(it, "we1", m.writes[0].en);
                pinIn(it, "addr1", addr(m.writes[0].idx));
                pinIn(it, "wdata1", m.writes[0].data);
                it.pins.push_back({"rdata1", ""});
                pinIn(it, "clk2", sr.clk);
                pinIn(it, "en2", sr.en);
                pinIn(it, "we2", constExpr(0, 1));
                pinIn(it, "addr2", addr(m.readIdx[0]));
                pinIn(it, "wdata2", zeroD);
                pinOut(it, "rdata2", sr.q, sr.qRefs);
                m_regsInBlock.emplace_back(sr.q, m.dataWidth);
                continue;
            }
            if (allSync && nw >= 1) {
                for (size_t i = 0; i < nr && i < m.sync.size(); ++i) {
                    if (!m.sync[i].clk.text.empty() && !m.writes[0].clk.text.empty()
                        && m.sync[i].clk.text != m.writes[0].clk.text)
                        errMsg("memory " + m.name + ": read port " + std::to_string(i + 1)
                               + " clocked by " + m.sync[i].clk.text + ", writes by "
                               + m.writes[0].clk.text + "; the primitive has one clock");
                }
            }
            if (allSync) {
                // Synchronous-read primitives.  A block has two ports and the write takes one,
                // so only a read at the write address can share a bank with another read
                // (its port does the write and the read together); every other read gets
                // its own copy of the memory, all copies sharing the write.  The shared port is
                // READ_FIRST (the other port's read of the word being written gets the old word,
                // which NO_CHANGE would not give) and its output changes in every write, so a
                // read there with an enable of its own is held outside the block RAM after a
                // cycle that wrote without reading, as the TDP case does.
                std::vector<std::vector<size_t>> banks;
                size_t shared = nr;
                bool sharedHeld = false;
                if (nw)
                    for (size_t i = 0; i < nr && shared == nr; ++i)
                        if (m.readIdx[i].text == m.writes[0].idx.text && m.sync[i].en.hasVal
                            && m.sync[i].en.val)
                            shared = i;
                if (nw && nr >= 2 && shared == nr) {
                    for (size_t i = 0; i < nr && shared == nr; ++i) {
                        if (m.readIdx[i].text == m.writes[0].idx.text) {
                            shared = i;
                            sharedHeld = true;
                        }
                    }
                }
                if (shared != nr) {
                    std::vector<size_t> b{shared};
                    for (size_t i = 0; i < nr && b.size() < 2; ++i)
                        if (i != shared) b.push_back(i);
                    banks.push_back(b);
                }
                for (size_t i = 0; i < nr; ++i) {
                    bool used = false;
                    for (const auto& b : banks)
                        for (const size_t r : b) used = used || r == i;
                    if (!used) banks.push_back({i});
                }
                for (size_t bank = 0; bank < banks.size(); ++bank) {
                    const bool two = banks[bank].size() == 2;
                    SItem& it
                        = addCell(two ? "memory_1w2r_sync" : "memory_1w1r_sync",
                                  m.name + "_inst" + (bank ? "_" + std::to_string(bank + 1) : ""));
                    it.keep = true;
                    it.params = params;
                    pinIn(it, "clk", clk);
                    pinIn(it, "we", nw ? m.writes[0].en : constExpr(0, 1));
                    pinIn(it, "waddr", nw ? addr(m.writes[0].idx) : zeroA);
                    pinIn(it, "wdata", nw ? m.writes[0].data : zeroD);
                    const char* reN[2] = {"re1", "re2"};
                    const char* raN[2] = {"raddr1", "raddr2"};
                    const char* rdN[2] = {"rdata1", "rdata2"};
                    for (size_t k = 0; k < banks[bank].size(); ++k) {
                        const size_t r = banks[bank][k];
                        const SMem::SyncRead& sr = m.sync[r];
                        pinIn(it, two ? reN[k] : "re", sr.en);
                        pinIn(it, two ? raN[k] : "raddr", addr(m.readIdx[r]));
                        if (two && sharedHeld && r == shared) {
                            // q = the block RAM's output after a read, else the value q had
                            it.params.emplace_back("HELD" + std::to_string(k + 1), "1");
                            const std::string raw = sr.q + "__rd";
                            declWire(raw, m.dataWidth);
                            pinOut(it, rdN[k], raw, {raw});
                            m_regsInBlock.emplace_back(raw, m.dataWidth);
                            SExpr rawE = identExpr(raw, m.dataWidth);
                            rawE.refs = {raw};
                            SExpr qE = identExpr(sr.q, m.dataWidth);
                            qE.refs = sr.qRefs;
                            const SExpr readQ = newWire(1);
                            plainDff(readQ.text, {readQ.text}, sr.en, clk, 1);
                            const SExpr heldQ = newWire(m.dataWidth);
                            plainDff(heldQ.text, {heldQ.text}, qE, clk, m.dataWidth);
                            addAssign(sr.q, genMux(readQ, heldQ, rawE, m.dataWidth), sr.qRefs);
                            continue;
                        }
                        pinOut(it, two ? rdN[k] : "rdata", sr.q, sr.qRefs);
                        m_regsInBlock.emplace_back(sr.q, m.dataWidth);
                    }
                }
                if (nr > 2)
                    warn("memory " + m.name + ": " + std::to_string(nr)
                         + " synchronous read ports; replicated into banks");
                continue;
            }
            if (nr > 2 && nw <= 1) {
                // More read ports than a primitive has: replicate the memory
                // (register-file banking), every copy sharing the write port
                warn("memory " + m.name + ": " + std::to_string(nr)
                     + " read ports; replicated into " + std::to_string((nr + 1) / 2)
                     + " memory_1w2r banks");
                for (size_t bank = 0; bank * 2 < nr; ++bank) {
                    const size_t r0 = bank * 2;
                    const size_t r1 = std::min(r0 + 1, nr - 1);
                    SItem& it
                        = addCell("memory_1w2r",
                                  m.name + "_inst" + (bank ? "_" + std::to_string(bank + 1) : ""));
                    it.keep = true;
                    it.params = params;
                    pinIn(it, "clk", clk);
                    pinIn(it, "we", nw ? m.writes[0].en : constExpr(0, 1));
                    pinIn(it, "waddr", nw ? addr(m.writes[0].idx) : zeroA);
                    pinIn(it, "wdata", nw ? m.writes[0].data : zeroD);
                    pinIn(it, "raddr1", addr(m.readIdx[r0]));
                    pinIn(it, "raddr2", addr(m.readIdx[r1]));
                    for (size_t r = r0; r <= r1; ++r) declRd(r);
                    pinOut(it, "rdata1", rdName(r0));
                    if (r1 != r0) {
                        pinOut(it, "rdata2", rdName(r1));
                    } else {
                        it.pins.push_back({"rdata2", ""});
                    }
                }
                continue;
            }
            if (nr > 2 && nw == 2) {
                // Two writes and more read ports than the primitive has (a
                // register file a dual-issue core writes from both slots and
                // reads for every operand): replicate it, every copy taking
                // both writes and two of the reads
                warn("memory " + m.name + ": 2 write ports and " + std::to_string(nr)
                     + " read ports; replicated into " + std::to_string((nr + 1) / 2)
                     + " memory_2w2r_rf banks");
                for (size_t bank = 0; bank * 2 < nr; ++bank) {
                    const size_t r0 = bank * 2;
                    const size_t r1 = std::min(r0 + 1, nr - 1);
                    SItem& it
                        = addCell("memory_2w2r_rf",
                                  m.name + "_inst" + (bank ? "_" + std::to_string(bank + 1) : ""));
                    it.keep = true;
                    it.params = params;
                    pinIn(it, "clk", clk);
                    for (size_t p = 0; p < 2; ++p) {
                        const std::string sfx = std::to_string(p + 1);
                        pinIn(it, "we" + sfx, m.writes[p].en);
                        pinIn(it, "waddr" + sfx, addr(m.writes[p].idx));
                        pinIn(it, "wdata" + sfx, m.writes[p].data);
                    }
                    pinIn(it, "raddr1", addr(m.readIdx[r0]));
                    pinIn(it, "raddr2", addr(m.readIdx[r1]));
                    for (size_t r = r0; r <= r1; ++r) declRd(r);
                    pinOut(it, "rdata1", rdName(r0));
                    if (r1 != r0) {
                        pinOut(it, "rdata2", rdName(r1));
                    } else {
                        it.pins.push_back({"rdata2", ""});
                    }
                }
                continue;
            }
            if (nr > 2)
                errMsg("memory " + m.name + ": " + std::to_string(nr)
                       + " read ports, only 2 supported with 2 write ports");
            if (nw <= 1
                && (nr == 0
                    || (nr == 1 && (nw == 0 || m.readIdx[0].text == m.writes[0].idx.text)))) {
                // Single-port: clk, we, addr, wdata, rdata
                SItem& it = addCell("memory_sp", m.name + "_inst");
                it.keep = true;
                it.params = params;
                pinIn(it, "clk", clk);
                pinIn(it, "we", nw ? m.writes[0].en : constExpr(0, 1));
                pinIn(it, "addr", nw ? addr(m.writes[0].idx) : (nr ? addr(m.readIdx[0]) : zeroA));
                pinIn(it, "wdata", nw ? m.writes[0].data : zeroD);
                if (nr) {
                    declRd(0);
                    pinOut(it, "rdata", rdName(0));
                } else {
                    it.pins.push_back({"rdata", ""});
                }
            } else if (nw <= 1) {
                // 1 write, up to 2 reads
                SItem& it = addCell("memory_1w2r", m.name + "_inst");
                it.keep = true;
                it.params = params;
                pinIn(it, "clk", clk);
                pinIn(it, "we", nw ? m.writes[0].en : constExpr(0, 1));
                pinIn(it, "waddr", nw ? addr(m.writes[0].idx) : zeroA);
                pinIn(it, "wdata", nw ? m.writes[0].data : zeroD);
                pinIn(it, "raddr1", addr(m.readIdx[0]));
                pinIn(it, "raddr2", addr(nr > 1 ? m.readIdx[1] : m.readIdx[0]));
                declRd(0);
                pinOut(it, "rdata1", rdName(0));
                if (nr > 1) {
                    declRd(1);
                    pinOut(it, "rdata2", rdName(1));
                } else {
                    it.pins.push_back({"rdata2", ""});
                }
            } else {
                // 2 writes, independent reads: register-file style
                SItem& it = addCell("memory_2w2r_rf", m.name + "_inst");
                it.keep = true;
                it.params = params;
                pinIn(it, "clk", clk);
                for (size_t p = 0; p < 2; ++p) {
                    const std::string sfx = std::to_string(p + 1);
                    pinIn(it, "we" + sfx, m.writes[p].en);
                    pinIn(it, "waddr" + sfx, addr(m.writes[p].idx));
                    pinIn(it, "wdata" + sfx, m.writes[p].data);
                }
                for (size_t p = 0; p < 2; ++p) {
                    const std::string sfx = std::to_string(p + 1);
                    if (p < nr) {
                        pinIn(it, "raddr" + sfx, addr(m.readIdx[p]));
                        declRd(p);
                        pinOut(it, "rdata" + sfx, rdName(p));
                    } else {
                        pinIn(it, "raddr" + sfx, zeroA);
                        it.pins.push_back({"rdata" + sfx, ""});
                    }
                }
            }
            if (nr == 1) m_renames[rdName(0)] = m.name + "_rdata";
        }
        applyRenames();
    }
    SExpr m_memClk;
    SExpr memClock() {
        if (!m_memClk.text.empty()) return m_memClk;
        // The clock of the (first) clocked block that wrote a memory, else any clock
        for (const SDecl& d : m_decls) {
            if (d.dir.isInput() && d.width == 1) {
                const std::string n = d.name;
                if (n == "clk" || n == "clock" || n == "clk_i" || n == "CLK")
                    return identExpr(n, 1);
            }
        }
        for (const SDecl& d : m_decls) {
            if (d.dir.isInput() && d.width == 1) return identExpr(d.name, 1);
        }
        return identExpr("clk", 1);
    }
    std::unordered_map<std::string, std::string> m_renames;
    void applyRenames() {
        if (m_renames.empty()) return;
        auto ren = [&](std::string& s) {
            for (const auto& kv : m_renames) {
                size_t p = 0;
                while ((p = s.find(kv.first, p)) != std::string::npos) {
                    const bool before = p == 0
                                        || !(std::isalnum(static_cast<unsigned char>(s[p - 1]))
                                             || s[p - 1] == '_');
                    const size_t e = p + kv.first.size();
                    const bool after
                        = e >= s.size()
                          || !(std::isalnum(static_cast<unsigned char>(s[e])) || s[e] == '_');
                    if (before && after) {
                        s.replace(p, kv.first.size(), kv.second);
                        p += kv.second.size();
                    } else {
                        p = e;
                    }
                }
            }
        };
        for (SItem& it : m_items) {
            for (SPin& p : it.pins) ren(p.expr);
            ren(it.lhs);
            ren(it.rhs);
            for (std::string& r : it.reads) ren(r);
            for (std::string& w : it.writes) ren(w);
        }
        for (SDecl& d : m_wires) {
            const std::string old = d.name;
            ren(d.name);
            if (old != d.name) m_widths[d.name] = m_widths[old];
        }
        m_renames.clear();
    }

    //==================================================================
    // 4. Dead-cell elimination (sv_tran_struct module_dce, extended to all primitives)

    // Which items are live given these extra root consumers (fixed point of
    // "an item is dead if nothing live reads what it drives")
    // Live items are those reachable backwards from the roots: the module's
    // outputs, the names in `roots`, and the cells that are kept regardless.
    // A reachability closure, not "unread until nothing changes": a cycle
    // that nothing outside reads (a debug register fed by a wire of its own
    // value) would keep itself alive under the latter.
    std::vector<bool> markLive(const std::unordered_set<std::string>& roots) const {
        std::unordered_map<std::string, std::vector<size_t>> writers;
        for (size_t i = 0; i < m_items.size(); ++i) {
            for (const std::string& w : m_items[i].writes) writers[w].push_back(i);
        }
        std::vector<bool> alive(m_items.size(), false);
        std::vector<size_t> work;
        const auto mark = [&](size_t i) {
            if (alive[i]) return;
            alive[i] = true;
            work.push_back(i);
        };
        const auto markWriters = [&](const std::string& name) {
            const auto it = writers.find(name);
            if (it == writers.end()) return;
            for (const size_t i : it->second) mark(i);
        };
        for (size_t i = 0; i < m_items.size(); ++i) {
            const SItem& it = m_items[i];
            if (it.keep || it.kind == SItem::USERCELL || it.kind == SItem::COMMENT) mark(i);
        }
        for (const std::string& r : roots) markWriters(r);
        for (const SDecl& d : m_decls) {
            if (d.dir.isWritable()) markWriters(d.name);
        }
        while (!work.empty()) {
            const size_t i = work.back();
            work.pop_back();
            for (const std::string& r : m_items[i].reads) markWriters(r);
        }
        return alive;
    }

    // ---- resource sharing ----
    // mux(s, op(a, b), op(c, d)) -> op(mux(s, a, c), mux(s, b, d)) when both
    // operators are the same arithmetic primitive and the mux is their only
    // reader: the arms of an if/else, or of exclusive case items, then use
    // one adder, ordered compare, multiplier or divider.  An add and a
    // subtract share an adder_carry (a - b = a + ~b + 1).  Repeated to a
    // fixpoint, so an N-arm mux chain or tree ends as one operator behind
    // operand muxes.  Equality compares and logic are not shared: on LUTs they
    // cost no more than the operand muxes would.  The replaced operators lose
    // their only reader and dce() removes them.
    static bool sharable(const std::string& prim) {
        static const std::set<std::string> prims = {"adder",
                                                    "adder_carry",
                                                    "subtractor",
                                                    "multiplier",
                                                    "multiplier_signed",
                                                    "divider",
                                                    "comparator_lt",
                                                    "comparator_lte",
                                                    "comparator_gt",
                                                    "comparator_gte",
                                                    "comparator_lt_signed",
                                                    "comparator_lte_signed",
                                                    "comparator_gt_signed",
                                                    "comparator_gte_signed"};
        return prims.count(prim);
    }
    static std::string pinOf(const SItem& it, const std::string& name) {
        for (const SPin& p : it.pins) {
            if (p.name == name) return p.expr;
        }
        return "";
    }
    // Identifiers an operand's text reads (sized literals skipped)
    static std::vector<std::string> refsOf(const std::string& text) {
        std::vector<std::string> refs;
        for (size_t i = 0; i < text.size();) {
            const char c = text[i];
            if (std::isdigit(static_cast<unsigned char>(c))) {
                // a number, and a sized literal's base and digits after it
                while (i < text.size()
                       && (std::isalnum(static_cast<unsigned char>(text[i])) || text[i] == '\''
                           || text[i] == '_')) {
                    ++i;
                }
            } else if (std::isalpha(static_cast<unsigned char>(c)) || c == '_' || c == '$') {
                const size_t b = i;
                while (i < text.size()
                       && (std::isalnum(static_cast<unsigned char>(text[i])) || text[i] == '_'
                           || text[i] == '$')) {
                    ++i;
                }
                refs.push_back(text.substr(b, i - b));
            } else {
                ++i;
            }
        }
        return refs;
    }
    SExpr operandExpr(const std::string& text, int width) {
        SExpr e;
        e.text = text;
        e.width = width;
        e.refs = refsOf(text);
        e.isIdent = e.refs.size() == 1 && e.refs[0] == text;
        return e;
    }
    void shareOperators() {
        for (bool changed = true; changed;) {
            changed = false;
            dce();  // readers that are themselves dead must not block sharing
            std::unordered_map<std::string, size_t> driver;  // output net -> cell
            std::unordered_map<std::string, int> uses;
            for (size_t i = 0; i < m_items.size(); ++i) {
                const SItem& it = m_items[i];
                for (const std::string& r : it.reads) ++uses[r];
                if (it.kind == SItem::CELL) {
                    const std::string o = pinOf(it, "out");
                    if (!o.empty()) driver[o] = i;
                }
            }
            for (const auto& d : m_decls) {
                if (d.dir.isAny()) ++uses[d.name];  // a port is read outside
            }
            std::unordered_set<size_t> consumed;
            const size_t n = m_items.size();
            for (size_t mi = 0; mi < n; ++mi) {
                if (m_items[mi].kind != SItem::CELL || m_items[mi].prim != "mux2") continue;
                const SItem mux = m_items[mi];
                const std::string x = pinOf(mux, "in0");
                const std::string y = pinOf(mux, "in1");
                const auto dxi = driver.find(x);
                const auto dyi = driver.find(y);
                if (x == y || dxi == driver.end() || dyi == driver.end()) continue;
                if (uses[x] != 1 || uses[y] != 1) continue;
                if (consumed.count(dxi->second) || consumed.count(dyi->second)) continue;
                const SItem cx = m_items[dxi->second];
                const SItem cy = m_items[dyi->second];
                const bool addSub = (cx.prim == "adder" || cx.prim == "subtractor")
                                    && (cy.prim == "adder" || cy.prim == "subtractor")
                                    && cx.prim != cy.prim;
                if (!(cx.prim == cy.prim && sharable(cx.prim)) && !addSub) continue;
                // A carry-out still read elsewhere keeps its adder
                if (uses[pinOf(cx, "cout")] || uses[pinOf(cy, "cout")]) continue;
                if (cx.params != cy.params) continue;
                const auto wit = std::find_if(cx.params.begin(), cx.params.end(),
                                              [](const std::pair<std::string, std::string>& kv) {
                                                  return kv.first == "WIDTH";
                                              });
                if (wit == cx.params.end()) continue;
                const int w = std::stoi(wit->second);
                std::string a0 = pinOf(cx, "a"), b0 = pinOf(cx, "b");
                std::string a1 = pinOf(cy, "a"), b1 = pinOf(cy, "b");
                // Commutative: pair equal operands so they need no mux
                if (!addSub && commutative(cx.prim) && a0 != a1 && (a0 == b1 || b0 == a1)) {
                    std::swap(a1, b1);
                }
                const SExpr sel = operandExpr(pinOf(mux, "sel"), 1);
                const auto pick = [&](const std::string& o0, const std::string& o1) {
                    return o0 == o1 ? operandExpr(o0, w)
                                    : genMux(sel, operandExpr(o0, w), operandExpr(o1, w), w);
                };
                const SExpr a = pick(a0, a1);
                SItem shared;
                shared.kind = SItem::CELL;
                shared.inst = newName("op");
                const std::string out = pinOf(mux, "out");
                if (addSub) {
                    // The subtract arm's b is inverted and its carry-in set
                    const auto bOf = [&](const SItem& c, const std::string& b) {
                        return c.prim == "subtractor"
                                   ? genUnary("bitwise_not", operandExpr(b, w), w, w).text
                                   : b;
                    };
                    const SExpr b = pick(bOf(cx, b0), bOf(cy, b1));
                    const SExpr cin = cy.prim == "subtractor" ? sel : notBit(sel);
                    shared.prim = "adder_carry";
                    shared.params = cx.params;
                    pinIn(shared, "a", a);
                    pinIn(shared, "b", b);
                    pinIn(shared, "cin", cin);
                    pinOut(shared, "out", out);
                    pinOut(shared, "cout", newWire(1).text);
                } else {
                    shared.prim = cx.prim;
                    shared.params = cx.params;
                    pinIn(shared, "a", a);
                    pinIn(shared, "b", pick(b0, b1));
                    if (cx.prim == "adder_carry") {
                        const std::string c0 = pinOf(cx, "cin"), c1 = pinOf(cy, "cin");
                        pinIn(shared, "cin",
                              c0 == c1 ? operandExpr(c0, 1)
                                       : genMux(sel, operandExpr(c0, 1), operandExpr(c1, 1), 1));
                        pinOut(shared, "out", out);
                        pinOut(shared, "cout", newWire(1).text);
                    } else {
                        pinOut(shared, "out", out);
                    }
                }
                m_items[mi] = shared;
                consumed.insert(dxi->second);
                consumed.insert(dyi->second);
                ++m_sharedOps;
                changed = true;
            }
        }
    }
    void dce() {
        const std::vector<bool> alive = markLive({});
        std::deque<SItem> kept;
        for (size_t i = 0; i < m_items.size(); ++i) {
            if (alive[i]) kept.push_back(m_items[i]);
        }
        m_items.swap(kept);
        // Orphaned declarations: neither read nor driven by anything left
        std::unordered_set<std::string> used;
        for (const SItem& it : m_items) {
            for (const std::string& r : it.reads) used.insert(r);
            for (const std::string& w : it.writes) used.insert(w);
        }
        auto prune = [&](std::vector<SDecl>& decls) {
            std::vector<SDecl> out;
            for (const SDecl& d : decls) {
                if (d.dir.isAny() || d.isParam || used.count(d.name)) out.push_back(d);
            }
            decls.swap(out);
        };
        prune(m_decls);
        prune(m_wires);
        // A cached operator whose cell was just removed would hand a later
        // genUnary/genBinary/genMux (shareOperators runs between dce passes) a wire nothing drives
        // or declares
        for (auto it = m_opCache.begin(); it != m_opCache.end();) {
            it = used.count(it->second.text) ? std::next(it) : m_opCache.erase(it);
        }
    }

    //==================================================================
    // 5. Vivado RTL_* relabeling (sv_gen_xilinx_rtl)

    void xilinxRelabel() {
        for (SItem& it : m_items) {
            if (it.kind != SItem::CELL) continue;
            std::vector<std::pair<std::string, std::string>> ren;
            std::string name;
            const std::string& p = it.prim;
            if (p == "bitwise_not") {
                name = "RTL_INV";
                ren = {{"in", "I0"}, {"out", "O"}};
            } else if (p == "bitwise_and") {
                name = "RTL_AND";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "bitwise_or") {
                name = "RTL_OR";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "bitwise_xor") {
                name = "RTL_XOR";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "mux2") {
                name = "RTL_MUX";
                ren = {{"sel", "S"}, {"in0", "I0"}, {"in1", "I1"}, {"out", "O"}};
            } else if (p == "adder") {
                name = "RTL_ADD";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "subtractor") {
                name = "RTL_SUB";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "multiplier" || p == "multiplier_signed") {
                name = "RTL_MUL";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "shifter_left") {
                name = "RTL_LSHIFT";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "shifter_right" || p == "shifter_right_arith") {
                name = "RTL_RSHIFT";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "comparator_eq") {
                name = "RTL_EQ";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "comparator_neq") {
                name = "RTL_NEQ";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "comparator_lt" || p == "comparator_lt_signed") {
                name = "RTL_LT";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "comparator_lte" || p == "comparator_lte_signed") {
                name = "RTL_LEQ";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "comparator_gt" || p == "comparator_gt_signed") {
                name = "RTL_GT";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "comparator_gte" || p == "comparator_gte_signed") {
                name = "RTL_GEQ";
                ren = {{"a", "I0"}, {"b", "I1"}, {"out", "O"}};
            } else if (p == "dff_en" || p == "dffn_en") {
                std::string width = "1";
                bool isAsync = false;
                for (const auto& kv : it.params) {
                    if (kv.first == "WIDTH") width = kv.second;
                    if (kv.first == "IS_ASYNC") isAsync = kv.second == "1";
                }
                bool hasRst = false;
                bool hasEn = false;
                for (const SPin& pin : it.pins) {
                    if (pin.name == "rst" && pin.expr != "1'b0") hasRst = true;
                    if (pin.name == "en" && pin.expr != "1'b1") hasEn = true;
                }
                name = !hasRst ? "RTL_REG" : isAsync ? "RTL_REG_ASYNC" : "RTL_REG_SYNC";
                if (hasEn) name += "_CE";
                if (p == "dffn_en") name += "_N";
                name += "__BREG_" + width;
                ren = {{"clk", "C"}, {"d", "D"}, {"q", "Q"}};
                if (hasRst) ren.emplace_back("rst", "RST");
                if (hasEn) ren.emplace_back("en", "CE");
            } else {
                continue;
            }
            std::vector<SPin> pins;
            for (const SPin& pin : it.pins) {
                for (const auto& r : ren) {
                    if (r.first == pin.name) pins.push_back({r.second, pin.expr});
                }
            }
            it.prim = name;
            it.pins = pins;
            it.params.clear();
        }
    }

    //==================================================================
    // 6. Text (sv_gen)

    static std::string rangeStr(const SDecl& d) {
        std::string s = "logic";
        if (d.isSigned) s += " signed";
        if (d.width > 1) s += " [" + std::to_string(d.width - 1) + ":0]";
        return s;
    }

    void print(std::ostream& os) {
        os << "module " << sanitizeName(m_modp->prettyName());
        std::vector<const SDecl*> ports;
        for (const SDecl& d : m_decls) {
            if (d.dir.isAny()) ports.push_back(&d);
        }
        if (ports.empty()) {
            os << ";\n";
        } else {
            os << " (\n";
            for (size_t i = 0; i < ports.size(); ++i) {
                const SDecl& d = *ports[i];
                os << "  " << d.dir.verilogKwd() << " " << rangeStr(d) << " " << d.name
                   << d.unpacked << (i + 1 < ports.size() ? ",\n" : "\n");
            }
            os << ");\n";
        }
        for (const std::string& w : m_warnings) os << "  // WARNING: " << w << "\n";
        for (const SDecl& d : m_decls) {
            if (d.isParam) os << "  localparam " << d.name << " = " << d.paramValue << ";\n";
        }
        for (const SDecl& d : m_decls) {
            if (!d.dir.isAny() && !d.isParam)
                os << "  " << rangeStr(d) << " " << d.name << d.unpacked << ";\n";
        }
        for (const SDecl& d : m_wires) os << "  " << rangeStr(d) << " " << d.name << ";\n";
        if (!m_items.empty()) os << "\n";
        for (const SItem& it : m_items) {
            switch (it.kind) {
            case SItem::COMMENT: os << "  " << it.text << "\n"; break;
            case SItem::ASSIGN: os << "  assign " << it.lhs << " = " << it.rhs << ";\n"; break;
            case SItem::CELL:
            case SItem::USERCELL: {
                os << "  " << it.prim;
                if (!it.params.empty()) {
                    os << " #(";
                    for (size_t i = 0; i < it.params.size(); ++i) {
                        os << (i ? ", " : "") << "." << it.params[i].first << "("
                           << it.params[i].second << ")";
                    }
                    os << ")";
                }
                os << " " << it.inst;
                if (it.pins.empty()) {
                    os << " ();\n";
                } else {
                    os << " (\n";
                    for (size_t i = 0; i < it.pins.size(); ++i) {
                        os << "    ." << it.pins[i].name << "(" << it.pins[i].expr << ")"
                           << (i + 1 < it.pins.size() ? ",\n" : "\n");
                    }
                    os << "  );\n";
                }
                break;
            }
            }
        }
        os << "endmodule\n";
    }
};

}  // namespace

//######################################################################
// V3EmitStruct class functions

static void emitStructTo(std::ostream& os);

bool V3EmitStruct::isBlackbox(const AstNodeModule* modp) {
    const auto& bb = v3Global.opt.structOnlyBlackbox();
    if (bb.empty()) return false;
    if (bb.count(modp->prettyName())) return true;
    return bb.count(AstNode::prettyName(modp->origName())) > 0;
}

std::string V3EmitStruct::cellTypeName(const AstNodeModule* modp) {
    if (isBlackbox(modp)) return sanitizeName(AstNode::prettyName(modp->origName()));
    return sanitizeName(modp->prettyName());
}

void V3EmitStruct::emit(const std::string& filename) {
    UINFO(2, __FUNCTION__ << ":");
    std::ofstream os{filename};
    if (!os) {
        v3fatal("Can't write file: " << filename);
        return;
    }
    emitStructTo(os);
}

std::string V3EmitStruct::emitString() {
    std::ostringstream os;
    emitStructTo(os);
    return os.str();
}

//######################################################################
// Interface lowering
//
// The structural flow stops after elaboration, before V3Scope, so the
// design still has interface instances, interface ports and VARXREFs into
// them (V3Param has already split interface arrays into one cell / port per
// element, named x__BRA__i__KET__).  Each interface instance and port
// becomes one plain variable per interface signal, named <owner>__<signal>:
// ports take their direction from the modport, or without one from use
// (written here or by a submodule's output: output, else input).  VARXREFs
// become VARREFs to those variables and every interface pin becomes one pin
// per signal.  The interface cells and IFACEREF vars stay in the tree;
// declareVar and lowerCell skip them.

namespace {

class StructIfaceLower final {
    struct Exp final {
        std::map<std::string, AstVar*> sig;  // signal name -> lowered var
    };
    std::unordered_map<const AstNode*, Exp> m_exp;  // iface port var / iface cell -> its vars
    std::unordered_set<const AstNodeModule*> m_done;

    static std::vector<AstVar*> signals(const AstIface* ifacep) {
        std::vector<AstVar*> out;
        for (AstNode* sp = ifacep->stmtsp(); sp; sp = sp->nextp()) {
            AstVar* const vp = VN_CAST(sp, Var);
            if (!vp) {
                if (VN_IS(sp, AssignW) || VN_IS(sp, Always) || VN_IS(sp, Cell)) {
                    sp->v3warn(E_UNSUPPORTED, "Unsupported: logic inside an interface"
                                              " (structural flow)");
                }
                continue;
            }
            if (vp->isParam() || vp->isIfaceRef() || vp->isGenVar()) continue;
            if (vp->varType() == VVarType::GENVAR) continue;
            out.push_back(vp);
        }
        return out;
    }
    static AstIfaceRefDType* ifaceDType(const AstVar* varp) {
        return VN_CAST(varp->dtypep()->skipRefp(), IfaceRefDType);
    }
    static bool isIfacePort(const AstVar* varp) {
        if (!varp->isIfaceRef()) return false;
        const AstIfaceRefDType* const dtp = ifaceDType(varp);
        return dtp && !dtp->cellp();
    }
    static AstNode* parentOf(AstNode* nodep) {
        while (nodep->backp() && nodep->backp()->nextp() == nodep) nodep = nodep->backp();
        return nodep->backp();
    }
    static AstNode* listOf(AstNode* scopep) {
        if (AstGenBlock* const gp = VN_CAST(scopep, GenBlock)) return gp->itemsp();
        if (AstNodeModule* const mp = VN_CAST(scopep, NodeModule)) return mp->stmtsp();
        return nullptr;
    }
    static AstNode* findIn(AstNode* listp, const std::string& name) {
        for (AstNode* np = listp; np; np = np->nextp()) {
            if (np->name() != name) continue;
            if (VN_IS(np, Cell) || VN_IS(np, GenBlock)) return np;
            if (const AstVar* const vp = VN_CAST(np, Var)) {
                if (vp->isIfaceRef()) return np;
            }
        }
        return nullptr;
    }
    // The interface cell or port a VARXREF's dotted path names, searched
    // from the reference's own generate scope outward
    AstNode* resolve(AstNodeModule* modp, AstVarXRef* xp) {
        std::vector<std::string> parts;
        const std::string dotted = xp->dotted();
        if (dotted.empty()) return nullptr;
        for (size_t b = 0;;) {
            const size_t e = dotted.find('.', b);
            parts.push_back(dotted.substr(b, e == std::string::npos ? e : e - b));
            if (e == std::string::npos) break;
            b = e + 1;
        }
        AstNode* hitp = nullptr;
        for (AstNode* sp = parentOf(xp); sp && !hitp; sp = parentOf(sp)) {
            if (VN_IS(sp, GenBlock) || sp == modp) hitp = findIn(listOf(sp), parts[0]);
            if (sp == modp) break;
        }
        for (size_t i = 1; hitp && i < parts.size(); ++i) {
            hitp = VN_IS(hitp, GenBlock) ? findIn(listOf(hitp), parts[i]) : nullptr;
        }
        if (!hitp) return nullptr;
        if (const AstCell* const cp = VN_CAST(hitp, Cell)) {
            return VN_IS(cp->modp(), Iface) ? hitp : nullptr;
        }
        if (const AstVar* const vp = VN_CAST(hitp, Var)) {
            return isIfacePort(vp) ? hitp : nullptr;
        }
        return nullptr;
    }
    // The interface owner a pin expression connects (an iface port, or an
    // instance through its __Viftop var)
    const Exp* pinOwner(const AstPin* pinp) const {
        const AstVarRef* const rp = VN_CAST(pinp->exprp(), VarRef);
        if (!rp) return nullptr;
        const AstNode* ownerp = rp->varp();
        if (const AstIfaceRefDType* const dtp = ifaceDType(rp->varp())) {
            if (dtp->cellp()) ownerp = dtp->cellp();
        }
        const auto it = m_exp.find(ownerp);
        return it == m_exp.end() ? nullptr : &it->second;
    }

    void process(AstNodeModule* modp) {
        if (!m_done.insert(modp).second) return;
        std::vector<AstCell*> cells;  // submodule instances
        std::vector<AstCell*> ifaceCells;
        std::vector<AstVar*> ports;
        std::vector<AstVarXRef*> xrefs;
        modp->foreach([&](AstNode* np) {
            if (AstCell* const cp = VN_CAST(np, Cell)) {
                if (VN_IS(cp->modp(), Iface)) {
                    ifaceCells.push_back(cp);
                } else if (cp->modp()) {
                    cells.push_back(cp);
                }
            } else if (AstVarXRef* const xp = VN_CAST(np, VarXRef)) {
                xrefs.push_back(xp);
            }
        });
        for (AstNode* sp = modp->stmtsp(); sp; sp = sp->nextp()) {
            AstVar* const vp = VN_CAST(sp, Var);
            if (vp && isIfacePort(vp)) ports.push_back(vp);
        }
        // Submodules first: their port directions decide modport-less ones here
        for (AstCell* const cp : cells) process(cp->modp());

        std::vector<std::pair<AstVarXRef*, AstNode*>> owned;
        std::set<std::pair<const AstNode*, std::string>> written;
        for (AstVarXRef* const xp : xrefs) {
            AstNode* const ownerp = resolve(modp, xp);
            if (!ownerp) continue;
            owned.emplace_back(xp, ownerp);
            if (xp->access().isWriteOrRW()) written.emplace(ownerp, xp->varp()->name());
        }
        for (AstCell* const cp : cells) {
            for (AstPin* pinp = cp->pinsp(); pinp; pinp = VN_AS(pinp->nextp(), Pin)) {
                if (!pinp->modVarp() || !pinp->modVarp()->isIfaceRef()) continue;
                const AstVarRef* const rp = VN_CAST(pinp->exprp(), VarRef);
                const auto cit = m_exp.find(pinp->modVarp());
                if (!rp || cit == m_exp.end()) continue;
                for (const auto& kv : cit->second.sig) {
                    if (kv.second->direction() == VDirection::OUTPUT) {
                        written.emplace(rp->varp(), kv.first);
                    }
                }
            }
        }

        for (AstVar* const pp : ports) {
            const AstIfaceRefDType* const dtp = ifaceDType(pp);
            const AstIface* const ifacep = dtp->ifaceViaCellp();
            if (!ifacep) continue;
            std::map<std::string, VDirection> mpDir;
            if (const AstModport* const mpp = dtp->modportp()) {
                for (AstNode* np = mpp->varsp(); np; np = np->nextp()) {
                    if (const AstModportVarRef* const mvp = VN_CAST(np, ModportVarRef)) {
                        mpDir[mvp->name()] = mvp->direction();
                    }
                }
            }
            Exp& exp = m_exp[pp];
            AstNode* afterp = pp;
            for (AstVar* const sigp : signals(ifacep)) {
                VDirection dir;
                if (dtp->modportp()) {
                    const auto it = mpDir.find(sigp->name());
                    if (it == mpDir.end()) continue;  // not in this modport: no port
                    dir = it->second;
                    // A modport output this module never drives (the parent
                    // assigns the interface signal itself) must not become a
                    // driver: an undriven output pin would short the parent's
                    if (dir == VDirection::OUTPUT && !written.count({pp, sigp->name()})) {
                        dir = VDirection::INPUT;
                    }
                } else {
                    dir = written.count({pp, sigp->name()}) ? VDirection::OUTPUT
                                                            : VDirection::INPUT;
                }
                AstVar* const nvp = new AstVar{pp->fileline(), VVarType::PORT,
                                               pp->name() + "__" + sigp->name(), sigp};
                nvp->direction(dir);
                nvp->declDirection(dir);
                afterp->addNextHere(nvp);
                afterp = nvp;
                exp.sig[sigp->name()] = nvp;
            }
        }
        for (AstCell* const cp : ifaceCells) {
            Exp& exp = m_exp[cp];
            AstNode* afterp = cp;
            for (AstVar* const sigp : signals(VN_AS(cp->modp(), Iface))) {
                AstVar* const nvp = new AstVar{cp->fileline(), VVarType::VAR,
                                               cp->name() + "__" + sigp->name(), sigp};
                afterp->addNextHere(nvp);
                afterp = nvp;
                exp.sig[sigp->name()] = nvp;
            }
        }

        for (const auto& kv : owned) {
            AstVarXRef* const xp = kv.first;
            const Exp& exp = m_exp[kv.second];
            const auto it = exp.sig.find(xp->varp()->name());
            if (it == exp.sig.end()) {
                xp->v3warn(E_UNSUPPORTED, "Unsupported: interface signal "  // LCOV_EXCL_LINE
                                              << xp->prettyNameQ()
                                              << " is not in the port's modport");
                continue;
            }
            xp->replaceWith(new AstVarRef{xp->fileline(), it->second, xp->access()});
            VL_DO_DANGLING(xp->deleteTree(), xp);
        }

        for (AstCell* const cp : cells) {
            for (AstPin *pinp = cp->pinsp(), *nextp; pinp; pinp = nextp) {
                nextp = VN_AS(pinp->nextp(), Pin);
                if (!pinp->modVarp() || !pinp->modVarp()->isIfaceRef()) continue;
                const auto cit = m_exp.find(pinp->modVarp());
                const Exp* const parentp = pinOwner(pinp);
                if (cit != m_exp.end() && parentp) {
                    for (const auto& kv : cit->second.sig) {
                        const auto pit = parentp->sig.find(kv.first);
                        if (pit == parentp->sig.end()) continue;
                        const bool out = kv.second->direction() == VDirection::OUTPUT;
                        AstPin* const npinp
                            = new AstPin{pinp->fileline(), pinp->pinNum(), kv.second->name(),
                                         new AstVarRef{pinp->fileline(), pit->second,
                                                       out ? VAccess::WRITE : VAccess::READ}};
                        npinp->modVarp(kv.second);
                        pinp->addNextHere(npinp);
                    }
                } else if (pinp->exprp()) {
                    pinp->v3warn(E_UNSUPPORTED,
                                 "Unsupported: interface pin connection"  // LCOV_EXCL_LINE
                                 " (structural flow)");
                }
                VL_DO_DANGLING(pinp->unlinkFrBack()->deleteTree(), pinp);
            }
        }
    }

public:
    explicit StructIfaceLower(AstNetlist* rootp) {
        for (AstNodeModule* modp = rootp->modulesp(); modp;
             modp = VN_AS(modp->nextp(), NodeModule)) {
            if (VN_IS(modp, Module) && !modp->dead()) process(modp);
        }
    }
};

}  // namespace

static void emitStructTo(std::ostream& os) {
    static bool s_ifaceLowered = false;
    if (!s_ifaceLowered) {
        s_ifaceLowered = true;
        StructIfaceLower{v3Global.rootp()};
    }
    const bool xilinx = v3Global.opt.structOnlyXilinxRtl();
    if (xilinx) {
        os << "// Generated by xilinx_rtl backend\n"
              "// Cells use Vivado RTL elaboration vocabulary (RTL_INV, RTL_AND, RTL_REG_SYNC, "
              "...)\n\n";
    } else {
        os << "// Generated by structural converter\n"
              "// Primitives defined in: structural_primitives.sv\n\n";
    }
    bool first = true;
    std::set<std::string> bbDeclared;
    for (AstNodeModule* modp = v3Global.rootp()->modulesp(); modp;
         modp = VN_AS(modp->nextp(), NodeModule)) {
        if (!VN_IS(modp, Module)) continue;  // packages, interfaces, classes, $unit
        if (modp->dead()) continue;
        if (V3EmitStruct::isBlackbox(modp)) {
            // kept as instances only, but declared (ports and directions) so
            // the netlist tools know which pins are outputs
            const std::string name = V3EmitStruct::cellTypeName(modp);
            if (bbDeclared.count(name)) continue;
            bbDeclared.insert(name);
            os << "\n(* blackbox *)\nmodule " << name << " (";
            bool firstPort = true;
            for (AstNode* sp = modp->stmtsp(); sp; sp = sp->nextp()) {
                const AstVar* const vp = VN_CAST(sp, Var);
                if (!vp || !vp->isIO()) continue;
                os << (firstPort ? "\n" : ",\n") << "  " << vp->direction().verilogKwd();
                if (vp->width() > 1) os << " [" << (vp->width() - 1) << ":0]";
                os << " " << vp->prettyName();
                firstPort = false;
            }
            os << "\n);\nendmodule\n";
            continue;
        }
        if (!first) os << "\n";
        first = false;
        StructModule sm{modp, xilinx, v3Global.opt.structOnlyWidePackedMem(),
                        v3Global.opt.structOnlyReport()};
        sm.run(os);
        os.flush();
    }
}
