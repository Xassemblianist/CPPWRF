#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Which operand of WRF's MAX / MIN of two variables wins a tie, site by site, and whether the C++ port agrees.

gfortran 14.2 -O2 (WRF's build) lowers MAX(a, b, ...) / MIN to the middle end's MAX_EXPR / MIN_EXPR, and x86 expands
MAX_EXPR <x, y> as maxsd / maxss with x as the destination: x > y ? x : y, so y wins a tie (-0.0 against +0.0) and a
NaN. The operand order of the MAX_EXPR is not the source's: the front end writes MAX_EXPR <arg, accumulated>, then the
middle end puts commutative operands in SSA-version order (fold_stmt, tree_swap_operands_p), reassociates chains of
three or more operands, and the vectoriser can give a loop's vector body and its scalar epilogue different orders.
Measured (tools/varmax.py probe): MAX(a, b) of two dummy arguments gives b on a tie, MAX(USTARK / SIMM, CXCH) in Noah's
SFCDIF_OFF gives USTARK / SIMM (CXCH, a dummy argument loaded first, becomes the first operand), the scalar MAX(a, b, c)
gives a (MAX_EXPR <a, MAX_EXPR <b, c>>) while the vectorised loop gives c (left fold). So no source-level rule decides
a site; the compiler's own optimized GIMPLE does.

  varmax.py oracle --wrf-build DIR --out FILE.json [--only REGEX] [-j N] [--reparse]
      preprocesses and compiles WRF's Fortran (phys, dyn_em, share) as its build does (the make rule's cpp pipeline
      with the core switches ./compile sets, EM_CORE=1 and the rest 0; configure.wrf's own rule for
      module_sf_ruclsm; FCOPTIM, PROMOTION) with -fdump-tree-optimized-lineno -fdump-rtl-final (the objects are WRF's:
      their code is byte-identical to the build's) and records, for every MIN / MAX insn of the final RTL (scalar
      smax / smin, and UNSPEC_IEEE_MAX / MIN: maxpd / maxps / minpd / minps of a vectorised loop and maxsd of an
      if-converted compare; operand 2 wins a tie or a NaN, per lane alike), which source argument operand 2 holds:
      the operands' trees (a reload or spill traced to what was stored; automatic arrays named by the declaration
      their malloc points at), the GIMPLE node of the result (operand 1 tied to the destination), a plain load of the
      variable that heads an argument, the expression the statement itself computes against a plain variable, the
      leaves that hit the arguments' value-carrying names; a constant operand (a PARAMETER expression folded) is the
      call's constant argument. A call whose operands differ between code paths (vector body, scalar epilogue) is
      'mixed'; a call without a node whose GIMPLE MIN / MAX are integers is 'int' (no signed zero, no NaN).
  varmax.py [--root DIR] --oracle FILE.json [--bad] [--summary] [--dirs D ...]
      maps every C++ MIN / MAX call of two variables to the oracle's call (identifiers, kind, the directory's Fortran
      files) and compares the operand that wins a tie: 'ok', 'swap' (the C++ returns the other operand), 'mixed' (WRF
      itself differs between paths), 'ambiguous' (textually alike calls with different winners; resolved by the
      Fortran lines the C++ file's neighbouring calls port when the remaining candidates agree), 'unknown' (no node),
      'int', 'nomatch'. A line with `varmax: keep (reason)` is reported as 'keep'. --bad exits 1 on any 'swap'.
  varmax.py check --fix  rewrites the 'swap' sites for both precisions at once: c_max(a, b) -> c_max(b, a) (helpers
      that return the first operand on a tie likewise), c_m*_r4first(a, b) where the r4 and r8 builds differ.

A variable against a constant (a literal or a PARAMETER) is no different: the smax / smin insn is commutative, so the
register allocator decides whether the constant (a constant-pool load, a register set to it, a spilled copy) or the
variable is maxsd's source, i.e. which one a tie (-0.0 against 0.0) or a NaN returns; tools/maxlit.py's rule (the
constant) holds at most sites, not at all (tests/tools/varmax_probe/probe_const_lib.F90 has both outcomes).

  varmax.py const-oracle --work DIR --out FILE.json[.gz] [--wrf-build NAME]
      reads the dumps an `oracle` run left in DIR (preprocessed .f90, optimized GIMPLE, final RTL) and records, for
      every smax / smin insn and UNSPEC_IEEE_MAX / MIN (vectorised code) of a variable and a constant, which side is
      operand 2 ('C' or 'V'): the operand's RTL (constants, pseudos and stack slots only constants are stored to, the
      last set of the register or slot in the block), the insn's REG_EQUAL note, the GIMPLE definition of its tree.
      Records per Fortran call and variable operand: ws (the sides of all its insns), cw ('C', 'V', None: the code
      paths differ or undecided). The committed oracles: tools/data/varmaxc_{r4,r8,r8d8}.json.gz (WRF 4.8.0 built
      as WRF configures it, real*4, -r8, -r8 -fdefault-double-8; the dumps of `oracle --only` over the Fortran
      files SOURCES names).
  varmax.py const [--oracle FILE ...] [--bad] [--summary] [--fix] [--dirs D ...]
      maps every C++ MIN / MAX with a literal operand to the oracle's call (kind, the constant's value, the variable
      operand's identifiers, ties broken by the statement's identifiers, the Fortran file and the source order) and
      compares the operand that wins a tie: 'ok', 'swap', 'mixed', 'ambiguous', 'nomatch', 'keep' (a line with
      `varmax: keep (reason)`; `varmax: F90 [<file>:]<line>` on the call's line picks that Fortran statement, read
      by eye, for the literal and the two-variable checks alike; in LINE_TAGGED files (NSSL) the statement's
      `// <line>` tag limits the candidates to that statement).
      r4 applies to the FP32 build (not to FP64-only code), r8 / r8d8 to the FP64 build of
      each scheme. --fix rewrites the swaps: operand order, c_m*_r4first(a, b) where the r4 and r8 builds differ.
"""
import argparse
import concurrent.futures as cf
import json
import os
import re
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import maxlit  # noqa: E402

# ---------------------------------------------------------------------------------------------------------------------
# the oracle: WRF's optimized GIMPLE

FINTR = {'max', 'min', 'amax1', 'amin1', 'dmax1', 'dmin1', 'max0', 'min0', 'max1', 'min1', 'amax0', 'amin0', 'real',
         'float', 'dble', 'sngl', 'int', 'nint', 'abs', 'sqrt', 'exp', 'log', 'log10', 'sign', 'mod', 'kind', 'sin',
         'cos', 'tan', 'atan', 'atan2', 'asin', 'acos', 'tanh', 'sinh', 'cosh', 'ifix', 'aint', 'anint', 'floor',
         'ceiling', 'merge', 'huge', 'tiny', 'epsilon', 'sum', 'maxval', 'minval', 'size', 'alog', 'alog10', 'dexp',
         'dlog', 'dsqrt', 'dabs', 'iabs', 'ishft', 'iand', 'ior', 'present', 'not', 'and', 'or', 'true', 'false',
         'eq', 'ne', 'lt', 'gt', 'le', 'ge', 'e', 'd', 'r8', 'r4', 'kind_phys', 'rkind', 'kind_noahmp', 'wp', 'dp', 'sp'}
GNOISE = {'real', 'kind', 'integer', 'logical', 'vector', 'void', 'mem', 'restrict', 'unsigned', 'long', 'int',
          'char', 'character', 'complex', 'sizetype', 'bit_field_ref', 'view_convert_expr', 'realpart_expr',
          'imagpart_expr', 'abs_expr', 'nop_expr', 'pow', 'sqrt', 'exp', 'log', 'log10', 'fabs', 'copysign',
          'D'}
SSA = re.compile(r'^(.*)_(\d+)(?:\(D\))?$')
LOC = re.compile(r'\[([^\]:]+):(\d+):(\d+)(?: discrim \d+)?\]\s*')
STMT = re.compile(r'^\s*(?:\[([^\]:]+):(\d+):(\d+)(?: discrim \d+)?\]\s*)?(#\s*)?([\w.$]+(?:\(D\))?)\s*=\s*(.*?);?\s*$')
NODE = re.compile(r'^(MAX|MIN)_EXPR\s*<\s*(.*)\s*>$')
CONST = re.compile(r'^[-+]?(?:\d|\.\d|inf|nan)', re.I)
VCTOR = re.compile(r'^\{\s*([^{}]*)\}$')


def const_tree(e):
    """Whether a GIMPLE operand is a constant: a number, or a vector of numbers ({ 1.0e+0, 1.0e+0 }; a vector of SSA
    names, {x_5, x_5}, is the loop-invariant splat of a variable)."""
    e = e.strip()
    m = VCTOR.match(e)
    if m:
        el = [x.strip() for x in m.group(1).split(',') if x.strip()]
        return bool(el) and all(CONST.match(x) for x in el)
    return bool(CONST.match(e))


def temp_base(base):
    """Whether an SSA base name is a compiler temporary (its value is traced through its definition)."""
    if base == '' or base.startswith('_') or base.startswith(('M.', 'D.', 'ivtmp', 'prephitmp', 'pretmp', 'iftmp',
                                                               'cstore', 'stmp', 'vect_', 'mask_', 'patt_', 'slp',
                                                               '_ifc', 'ret', 'retval', 'tmp', 'saved', 'S.', 'A.',
                                                               'parm.', 'atmp', 'val.', 'ivtmp')):
        return True
    return '.' in base and '__lsm' not in base


def clean_base(base):
    b = re.sub(r'__lsm\d*\.\d+$', '', base)  # qmin__lsm0.3653: a load motion copy of qmin
    b = re.sub(r'^__\w+?_MOD_', '', b)
    b = re.sub(r'\.\d+$', '', b)
    return b.lower()


def split_top(s):
    """Splits 'a, b' of a MAX_EXPR's operands at the top-level comma."""
    depth = 0
    for i, c in enumerate(s):
        if c in '<([{':
            depth += 1
        elif c in '>)]}':
            depth -= 1
        elif c == ',' and depth == 0:
            return s[:i].strip(), s[i + 1:].strip()
    return None


class Func:
    def __init__(self, name):
        self.name, self.types, self.defs, self.nodes, self.heap, self.stores = name, {}, {}, [], {}, {}
        self.dline = {}  # the source line of an SSA name's definition


STORE = re.compile(r'^\s*(?:\[[^\]]*\]\s*)*(MEM\b.*?|\*?[\w.$]+(?:\(D\))?\[.*?\]|\*[\w.$]+(?:\(D\))?)\s*=\s*'
                   r'([\w.$]+(?:\(D\))?);\s*$')


def heap_name(lines, ln, col):
    """The array an automatic-array __builtin_malloc allocates: its location is the declaration's, the column on the
    declarator's closing parenthesis (`zodetr(klon,klev)`) or on the name."""
    if not lines or ln < 1 or ln > len(lines):
        return None
    s = lines[ln - 1]
    i = col - 1
    if i < 0 or i >= len(s):
        return None
    if s[i] == ')':
        depth = 0
        while i >= 0:
            if s[i] == ')':
                depth += 1
            elif s[i] == '(':
                depth -= 1
                if depth == 0:
                    break
            i -= 1
        i -= 1
        while i >= 0 and s[i] == ' ':
            i -= 1
    if i < 0 or not (s[i].isalnum() or s[i] == '_'):
        return None
    j = i
    while j >= 0 and (s[j].isalnum() or s[j] == '_'):
        j -= 1
    k = i
    while k < len(s) and (s[k].isalnum() or s[k] == '_'):
        k += 1
    name = s[j + 1:k].lower()
    return name if re.match(r'^[a-z]\w*$', name) else None


def parse_dump(path, lines=None):
    """The functions of an optimized GIMPLE dump; lines (the preprocessed source) names the malloc'd arrays."""
    funcs, f, in_decl = [], None, False
    for raw in open(path, encoding='latin-1'):
        if raw.startswith(';; Function '):
            f = Func(raw.split()[2]); funcs.append(f); in_decl = True
            continue
        if f is None:
            continue
        line = raw.rstrip('\n')
        m = re.match(r'^\s+([\w()=,\[\] *]+?)\s+([\w.$]+);$', line)
        if in_decl and m and '=' not in line.split('(')[0]:
            f.types[m.group(2)] = m.group(1)
            continue
        if line.startswith('  <bb'):
            in_decl = False
            continue
        m = STMT.match(line)
        if not m:
            st = STORE.match(line)
            if st and SSA.match(st.group(2)):  # a value stored to a variable / an array element
                f.stores.setdefault(st.group(2), []).append(LOC.sub('', st.group(1)))
            continue
        file_, ln, col, phi, lhs, rhs = m.groups()
        rhs = LOC.sub('', rhs)
        if file_ and lines is not None and ('__builtin_malloc' in rhs or '__builtin_alloca' in rhs):
            nm = heap_name(lines, int(ln), int(col))
            if nm:
                f.heap[lhs] = nm
        if phi:
            rhs = 'PHI ' + rhs[rhs.find('<'):] if 'PHI' in rhs else rhs
        f.defs.setdefault(lhs, []).append(rhs)
        if file_:
            f.dline.setdefault(lhs, set()).add(int(ln))
        n = NODE.match(rhs)
        if n and file_:
            ops = split_top(n.group(2))
            if ops:
                f.nodes.append((n.group(1).lower(), int(ln), lhs, ops[0], ops[1]))
    return funcs


def is_real(f, name):
    base = SSA.match(name).group(1) if SSA.match(name) else name
    t = f.types.get(base) or f.types.get(name) or ''
    return 'real' in t


def leaves(f, expr, depth=0, seen=None):
    """The variables an operand's value is computed from: named SSA values and the arrays / module variables it loads
    (index expressions skipped); 'CONST' for a constant."""
    seen = set() if seen is None else seen
    expr = expr.strip()
    if const_tree(expr):
        return {'CONST'}
    out = set()
    if depth > 40:
        return out
    mv = VCTOR.match(expr)
    if mv:  # a vector of variables (the splat of a loop invariant)
        for x in mv.group(1).split(','):
            if x.strip():
                out |= leaves(f, x, depth + 1, seen)
        return out - {'CONST'}
    # MEM <type> [(type *) base + off]: the base pointer
    for m in re.finditer(r'MEM\s*(?:<[^\[]*?>)?\s*\[\((?:[^()]|\([^()]*\))*\)\s*&?([\w.$]+(?:\(D\))?)', expr):
        out |= name_leaves(f, m.group(1), depth, seen)
    e = re.sub(r'MEM\s*(?:<[^\[]*?>)?\s*\[[^\]]*\]', ' ', expr)
    prev = None
    while prev != e:  # array indices
        prev = e
        e = re.sub(r'\[[^\[\]]*\]', ' ', e)
    e = re.sub(r'\((?:real|integer|logical|vector)\([^)]*\)[^)]*\)', ' ', e)  # casts
    e = re.sub(r'<[^<>]*>', lambda mm: ' ' + mm.group(0)[1:-1] + ' ', e) if e.startswith(('PHI', 'VEC_PERM')) else e
    e = re.sub(r'\(\d+\)', ' ', e)  # PHI edges
    for tok in re.findall(r'[A-Za-z_$][\w.$]*(?:\(D\))?', e):
        if tok in ('PHI', 'MAX_EXPR', 'MIN_EXPR', 'VEC_PERM_EXPR', 'REDUC_MAX', 'REDUC_MIN', 'MEM') or tok.startswith('__builtin'):
            continue
        if tok.lower() in GNOISE:
            continue
        out |= name_leaves(f, tok, depth, seen)
    return out


def name_leaves(f, tok, depth, seen):
    m = SSA.match(tok)
    if not m:  # a declaration in memory (a module variable, a local the optimiser kept in memory)
        if tok.startswith(('_', 'D.')) and not tok.startswith('__'):
            return set()
        return {clean_base(tok)}
    base = m.group(1)
    if base.startswith('vect_') and not base.startswith(('vect__', 'vect_M.', 'vect_cst', 'vect_patt')):
        inner = SSA.match(base[5:].rsplit('.', 1)[0]) if '.' in base else None
        if inner and not temp_base(inner.group(1)):
            return {clean_base(inner.group(1))}
    if not temp_base(base):
        return {clean_base(base)}
    key = tok.replace('(D)', '')
    if key in seen:
        return set()
    seen.add(key)
    out = set()
    for rhs in f.defs.get(tok, []) + (f.defs.get(key, []) if key != tok else []):
        if '__builtin_malloc' in rhs or '__builtin_alloca' in rhs:
            nm = f.heap.get(tok) or f.heap.get(key)  # an automatic array: named by its declaration (parse_dump)
            return {nm} if nm else {'?heap'}
        out |= leaves(f, rhs, depth + 1, seen)
    return out


def direct(f, tree, depth=0):
    """The variable an operand is a plain load of (pretmp_7 = xvmn[ls] -> xvmn; a copy, a conversion followed), an
    empty set for a computed value."""
    tree = tree.strip()
    if depth > 4 or const_tree(tree):
        return set()
    m = SSA.match(tree)
    if not m:
        return leaves(f, tree) - {'?heap', 'CONST'}  # a declaration / memory reference
    if not temp_base(m.group(1)):
        return {clean_base(m.group(1))}
    rhss = f.defs.get(tree, []) + (f.defs.get(tree.replace('(D)', ''), []) if '(D)' in tree else [])
    if len(rhss) != 1:
        return set()
    rhs = rhss[0].strip()
    rhs = re.sub(r'^\((?:real|integer)\(kind=\d+\)\)\s*', '', rhs)  # a conversion
    if re.match(r'^[\w.$]+(?:\(D\))?$', rhs):
        return direct(f, rhs, depth + 1)
    if re.match(r'^(?:MEM\b|\*|[\w.$]+\s*\[)', rhs) and not re.search(r'[-+*/] [\w.$]+_\d+\s*;?$', rhs.split(']')[-1]):
        return leaves(f, rhs) - {'?heap', 'CONST'}
    return set()


ARITH = re.compile(r' [-+*/] |^-|^\(\(|__builtin_|\.(?:SQRT|FMA|POW)|(?:MAX|MIN)_EXPR|^[\w.]+\s*\(')


def computed_at(f, tree, first, last):
    """Whether an operand is an expression computed by the statement at lines first..last (not a load, a copy or a
    value from another statement)."""
    tree = tree.strip()
    if not SSA.match(tree) or not temp_base(SSA.match(tree).group(1)):
        return False
    rhss = f.defs.get(tree, [])
    ls = f.dline.get(tree, set())
    if len(rhss) != 1 or not ls or not all(first <= x <= last for x in ls):
        return False
    rhs = re.sub(r'^\((?:real|integer)\(kind=\d+\)\)\s*', '', rhss[0].strip())
    return bool(ARITH.search(rhs)) and not rhs.startswith(('MEM', 'PHI'))


PLAIN = re.compile(r'^\s*[A-Za-z_][\w%]*\s*(?:\([^()]*\))?\s*$')


def stored(f, tree):
    """The variables an SSA value is stored to (praut(i,k) = ... keeps its value in a register for a later MIN):
    the bases of the stores' memory references."""
    out = set()
    for lhs in f.stores.get(tree.strip(), []):
        out |= leaves(f, lhs)
    return out - {'?heap', 'CONST'}


RTL_START = re.compile(r'^\((insn|jump_insn|call_insn|debug_insn|note|barrier|code_label|jump_table_data)[: ]')


def sexpr(s, i):
    """The balanced (...) or [...] starting at s[i]; returns (text, end)."""
    depth, j = 0, i
    while j < len(s):
        c = s[j]
        if c in '([':
            depth += 1
        elif c in ')]':
            depth -= 1
            if depth == 0:
                return s[i:j + 1], j + 1
        j += 1
    return s[i:], len(s)


def rtl_operand(op):
    """The tree an RTL operand of the final insn stands for: a register's original pseudo (its SSA name), a memory
    reference's MEM_EXPR, None for a constant or an operand without one."""
    op = op.strip()
    if op.startswith('(mem'):
        m = re.search(r'\[\d+ (.*?)(?:\+-?\d+)? S\d+ A\d+\]', op)
        if m and not m.group(1).startswith('*.LC'):
            return m.group(1)
        return None
    if op.startswith('(reg') or op.startswith('(subreg'):
        m = re.search(r'\[orig:\d+ ([^\]]+?) \]', op) or re.search(r'\[ ([^\]]+?) \]', op)
        return m.group(1) if m else None
    if op.startswith('(vec_select') or op.startswith('(vec_duplicate'):
        inner = op[op.index(' ') + 1:]
        k = inner.find('(')
        return rtl_operand(sexpr(inner, k)[0]) if k >= 0 else None
    return None


def parse_final(path):
    """The smax / smin insns of the final RTL (x86: maxsd / minsd and the packed forms, operand 2 the source, which the
    instruction returns on a tie or a NaN): [(function, kind, line, operand 1 tree, operand 2 tree)]."""
    out, fn, cur = [], None, []

    def flush():
        if not cur:
            return
        t = ' '.join(x.strip() for x in cur)
        m = re.search(r'\(set \(', t)
        k = re.search(r'\((smax|smin):(?:DF|SF|V\dDF|V\dSF|V\d+SF|V\d+DF) ', t)
        loc = re.search(r'"([^"]+)":(\d+):\d+', t)
        if m and k and loc:
            ops, i = [], k.end()
            while len(ops) < 2 and i < len(t):
                while i < len(t) and t[i] == ' ':
                    i += 1
                if i >= len(t) or t[i] != '(':
                    break
                e, i = sexpr(t, i)
                ops.append(e)
            if len(ops) == 2:
                out.append((fn, k.group(1)[1:], int(loc.group(2)), rtl_operand(ops[0]), rtl_operand(ops[1]), ops[1]))
        cur.clear()
    for raw in open(path, encoding='latin-1'):
        if raw.startswith(';; Function '):
            flush(); fn = raw.split()[2]
            continue
        if RTL_START.match(raw):
            flush(); cur.append(raw)
        elif cur:
            cur.append(raw)
    flush()
    return out


def fortran_stmt(lines, ln):
    """The whole statement (continuations joined) that contains line ln (1-based) of a preprocessed .f90."""
    a = ln - 1
    while a > 0 and lines[a - 1].split('!')[0].rstrip().endswith('&'):
        a -= 1
    b = ln - 1
    while b < len(lines) - 1 and lines[b].split('!')[0].rstrip().endswith('&'):
        b += 1
    parts = []
    for l in lines[a:b + 1]:
        l = re.sub(r"!.*", '', l).strip()
        if l.startswith('&'):
            l = l[1:]
        if l.endswith('&'):
            l = l[:-1]
        parts.append(l)
    return ' '.join(parts), a + 1


def fcalls(stmt):
    """The MAX / MIN calls of a statement: (kind, [args], [ids per arg], start offset)."""
    out = []
    for m in maxlit.FCALL.finditer(stmt):
        if m.start() > 0 and (stmt[m.start() - 1].isalnum() or stmt[m.start() - 1] in '_%'):
            continue
        args, _ = maxlit.split_args(stmt, m.end())
        if not args or len(args) < 2:
            continue
        kind = 'max' if 'max' in m.group(1).lower() else 'min'
        ids = [set(w.lower() for w in re.findall(r'[A-Za-z_]\w*', a)) - FINTR for a in args]
        out.append((kind, args, ids, m.start()))
    return out


def heads(arg):
    """The names of an argument that carry its value: not the subscripts of an array (qx(mgs,li) -> qx), but the
    arguments of an intrinsic (exp(alpha * supcol) -> alpha, supcol)."""
    out, stack, prev = set(), [], None
    for m in re.finditer(r'[A-Za-z_]\w*|\(|\)|%', arg):
        tok = m.group(0)
        if tok == '(':
            stack.append(prev is not None and prev.lower() not in FINTR)
        elif tok == ')':
            if stack:
                stack.pop()
        elif tok != '%' and not any(stack):
            out.add(tok.lower())
        prev = tok if tok not in '()%' else None
    return out - FINTR


def assign(lv, ids):
    """The arguments a set of leaves comes from (a leaf found in several arguments counts for none)."""
    s = set()
    for x in lv:
        hit = [i for i, a in enumerate(ids) if x in a]
        if len(hit) == 1:
            s.add(hit[0])
    return s


def oracle_file(f90, dump, final=None, params=frozenset()):
    lines = open(f90, encoding='latin-1').read().split('\n')
    if final:
        return oracle_final(lines, dump, final, params)
    sites = {}
    for fn in parse_dump(dump, lines):
        for kind, ln, lhs, op0, op1 in fn.nodes:
            if not is_real(fn, lhs):
                continue
            l0, l1 = leaves(fn, op0), leaves(fn, op1)
            if 'CONST' in l0 or 'CONST' in l1:
                continue
            if not l0 or not l1:
                continue
            stmt, start = fortran_stmt(lines, ln)
            best = None
            for ci, (k, args, ids, off) in enumerate(fcalls(stmt)):
                if k != kind:
                    continue
                a0, a1 = assign(l0, ids), assign(l1, ids)
                var = [i for i, x in enumerate(ids) if x]
                if len(var) == 2 and len(args) == 2:  # one operand traced to the expression a variable was set from
                    if a0 and not a1 and len(a0) == 1:
                        a1 = set(var) - a0
                    elif a1 and not a0 and len(a1) == 1:
                        a0 = set(var) - a1
                if not a0 or not a1 or a0 & a1:
                    continue
                cov = sum(1 for x in l0 | l1 if any(x in i for i in ids))
                # the innermost call that holds both operands: the fewest arguments, then the best coverage
                key = (cov, -len(args), -ci)
                if best is None or key > best[0]:
                    best = ((key), ci, args, ids, sorted(a0), sorted(a1))
            rec_key = (start, kind, best[1] if best else -1)
            r = sites.setdefault(rec_key, {'line': start, 'kind': kind, 'func': fn.name, 'stmt': stmt[:300],
                                           'args': best[2] if best else None,
                                           'ids': [sorted(i) for i in best[3]] if best else None, 'nodes': []})
            node = [best[4], best[5]] if best else [sorted(l0), sorted(l1), 'unmapped']
            if node not in r['nodes']:
                r['nodes'].append(node)
    return list(sites.values())


def oracle_final(lines, dump, final, params=frozenset()):
    """The tie side of each MAX / MIN from the final RTL: operand 2 of the smax / smin insn, or of the UNSPEC_IEEE_MAX /
    MIN insn (maxpd / maxps of a vectorised loop, maxsd of an if-converted compare: the same operand order per lane),
    wins; its tree (an SSA name or a memory reference; a reload or spill traced to what was stored) traced through the
    optimized GIMPLE to the variables, which name the source argument. An operand that is a constant (a literal or a
    PARAMETER folded, params: the PARAMETER names) wins as the call's constant argument when the call has one (`MIN(x,
    n0smax / n0s)`); calls whose constant arguments are literals only are the constant-operand oracle's."""
    funcs = {f.name: f for f in parse_dump(dump, lines)}
    sites = {}
    for rf in parse_final_funcs(final):
        g = funcs.get(rf.name)
        if g is None:
            continue
        for idx, t in enumerate(rf.insns):
            if t is None:
                continue
            mm = _minmax_ops(t)
            if not mm:
                continue
            loc = re.search(r'"([^"]+)":(\d+):\d+', t)
            if not loc:
                continue
            kind, o1, o2 = mm
            k1, k2 = op_kind(rf, g, o1, idx, True), op_kind(rf, g, o2, idx)
            if k1 == 'C' and k2 == 'C':
                continue
            t1, t2 = op_trees(rf, o1, idx), op_trees(rf, o2, idx)
            l1 = set().union(*(leaves(g, x) for x in t1)) - {'?heap', 'CONST'}
            l2 = set().union(*(leaves(g, x) for x in t2)) - {'?heap', 'CONST'}
            # the GIMPLE node of the insn's result, MAX_EXPR <x, y>: operand 1 is often the result's own register
            # (the destination is tied to it, so its tree names the result); an operand whose tree is x or y makes
            # the other operand the other one; an untraced operand is the other one of the traced
            dt = rtl_operand(_strip_vec(_insn_parts(t)[0] or ''))
            nops = None
            for rhs in (g.defs.get(dt, []) if dt else []):
                n = NODE.match(rhs)
                if n and n.group(1).lower() == kind:
                    nops = split_top(n.group(2))
                    break
            tied = dt is not None and dt in t1
            e1 = e2 = []
            if tied:
                l1 = set()
            if nops and not any(const_tree(x) for x in nops):
                nl = [leaves(g, x) - {'?heap', 'CONST'} for x in nops]
                ns = nl

                def near(l):  # which of the node's operands a leaf set is (0, 1), None when undecided
                    ja, jb = (len(l & x) / max(1, len(l | x)) for x in nl)
                    return 0 if ja > jb else (1 if jb > ja else None)
                e2 = [i for i in (0, 1) if nops[i].strip() in t2]
                e1 = [i for i in (0, 1) if nops[i].strip() in t1] if not tied else []
                if len(e2) == 1:
                    l2, l1 = ns[e2[0]], ns[1 - e2[0]]
                elif len(e1) == 1:
                    l1, l2 = ns[e1[0]], ns[1 - e1[0]]
                elif l2 and not l1:
                    w = near(l2)
                    if w is not None:
                        l2, l1 = ns[w], ns[1 - w]
                elif l1 and not l2:
                    w = near(l1)
                    if w is not None:
                        l1, l2 = ns[w], ns[1 - w]
            d1 = set().union(*(direct(g, x) for x in t1)) if not tied else set()
            d2 = set().union(*(direct(g, x) for x in t2))
            ct1 = ct2 = None
            if nops and not any(const_tree(x) for x in nops):
                if len(e2) == 1:
                    d2, d1 = direct(g, nops[e2[0]]), direct(g, nops[1 - e2[0]])
                    ct2, ct1 = [nops[e2[0]]], [nops[1 - e2[0]]]
                elif len(e1) == 1:
                    d1, d2 = direct(g, nops[e1[0]]), direct(g, nops[1 - e1[0]])
                    ct1, ct2 = [nops[e1[0]]], [nops[1 - e1[0]]]
                elif tied and l2:
                    w = None
                    ja, jb = (len(l2 & x) / max(1, len(l2 | x)) for x in nl)
                    w = 0 if ja > jb else (1 if jb > ja else None)
                    if w is not None:
                        ct2, ct1 = [nops[w]], [nops[1 - w]]
            s1, s2 = set(l1), set(l2)  # with the variables the operands were stored to (a tie-breaker)
            for x in ([] if tied else t1):
                s1 |= stored(g, x)
            for x in t2:
                s2 |= stored(g, x)
            stmt, start = fortran_stmt(lines, int(loc.group(2)))
            last = start
            while last < len(lines) and lines[last - 1].split('!')[0].rstrip().endswith('&'):
                last += 1
            best = None
            for ci, (k, args, ids, off) in enumerate(fcalls(stmt)):
                if k != kind:
                    continue
                var = [i for i, x in enumerate(ids) if x]
                if len(var) < 2:
                    continue
                cargs = [i for i, a in enumerate(args) if fnum(a) is not None or (ids[i] and ids[i] <= params)]
                a1, a2 = assign(l1, ids), assign(l2, ids)
                if 'C' in (k1, k2) and cargs:
                    if not any(ids[i] for i in cargs):
                        continue  # a literal against a variable: the constant-operand oracle's
                    if k2 == 'C':
                        a2 = set(cargs) if len(cargs) == 1 else set()
                    else:
                        a2 = a2 - set(cargs)
                        if not a2 and len(args) == 2:
                            a2 = {1 - cargs[0]} if len(cargs) == 1 else set()
                    a1 = set(cargs) if k1 == 'C' and len(cargs) == 1 else a1
                elif len(args) == 2 and len(var) == 2:
                    # two operands, two arguments: the pairing whose leaves hit the names that carry the arguments'
                    # values more (then with the stored-to variables)
                    hd = [heads(x) for x in args]
                    a2 = set()
                    # an operand that is a plain load of a variable heading one argument
                    h2 = [i for i in (0, 1) if d2 & hd[i]]
                    h1 = [i for i in (0, 1) if d1 & hd[i]]
                    if len(h2) == 1 and h1 != h2:
                        a2 = set(h2)
                    elif len(h1) == 1 and h2 != h1:
                        a2 = {1 - h1[0]}
                    if not a2:
                        # a plain variable against an expression: the operand this statement computes is the expression
                        plain = [bool(PLAIN.match(x)) for x in args]
                        if plain[0] != plain[1]:
                            ex = plain.index(False)
                            c1 = (not tied) and any(computed_at(g, x, start, last) for x in (ct1 or t1))
                            c2 = any(computed_at(g, x, start, last) for x in (ct2 or t2))
                            if c1 != c2:
                                a2 = {ex} if c2 else {1 - ex}
                    for la, lb in (((l1, l2), (s1, s2)) if not a2 else ()):
                        h = [[len(l & hd[i]) for i in (0, 1)] for l in (la, lb)]
                        sa, sb = h[0][0] + h[1][1], h[0][1] + h[1][0]
                        if sa != sb:
                            a2 = {1} if sa > sb else {0}
                            break
                    a1 = {1 - next(iter(a2))} if a2 else set()
                full = len(a1) == 1 and len(a2) == 1 and a1 != a2
                key = (1 if full else 0, 1 if len(a2) == 1 else 0, -len(args), -ci)
                if best is None or key > best[0]:
                    best = (key, ci, args, ids, sorted(a2))
            if best is None:
                continue
            rec = sites.setdefault((start, kind, best[1]), {'line': start, 'kind': kind, 'func': rf.name,
                                                            'stmt': stmt[:300], 'args': best[2],
                                                            'ids': [sorted(i) for i in best[3]], 'nodes': []})
            node = best[4] if len(best[4]) == 1 else ['?'] + sorted(l2)[:6]
            if node not in rec['nodes']:
                rec['nodes'].append(node)
            if re.search(r'\((?:smax|smin|unspec):V\d', t):
                rec['vector'] = True
    return list(sites.values())


def _sub_ops(e):
    """The operands of an RTL expression (plus:DF a b) -> [a, b]."""
    i = e.find(' ')
    out = []
    while 0 <= i < len(e):
        while i < len(e) and e[i] == ' ':
            i += 1
        if i >= len(e) or e[i] != '(':
            break
        x, i = sexpr(e, i)
        out.append(x)
    return out


def op_trees(rf, op, idx, depth=0):
    """The GIMPLE trees an RTL operand of insn idx holds: the register's / memory reference's own tree; for a register
    without one (a reload, a pseudo the RTL passes made) the last set of the register in the block, else every set of
    its pseudo in the function; for a spill slot what was stored to it; for an expression its operands' trees."""
    op = _strip_vec(op)
    if CONST_SRC.match(op):
        return []
    t = rtl_operand(op)
    if t is not None and not t.startswith('%'):
        return [t]
    if depth > 5:
        return []
    if RTL_ARITH.match(op):
        out = []
        for x in _sub_ops(op):
            out += op_trees(rf, x, idx, depth + 1)
        return out
    hr, sl, ps = _hardreg(op), _slot(op), _pseudo(op)
    if hr is None and sl is None:
        return []
    for j in range(idx - 1, max(-1, idx - 400), -1):  # the last set in the block
        pj = rf.parts[j]
        if pj is None:
            break
        dest, src, notes = pj
        if dest is None:
            continue
        if (hr is not None and _hardreg(dest) == hr and dest.lstrip().startswith(('(reg', '(subreg'))) or \
                (sl is not None and _slot(dest) == sl):
            dt = rtl_operand(_strip_vec(dest))
            if dt is not None and not dt.startswith('%'):
                return [dt]
            return op_trees(rf, src, j, depth + 1) if src else []
    if not hasattr(rf, 'sets_of'):  # the sets of each pseudo and stack slot of the function
        rf.sets_of = {}
        for j, pj in enumerate(rf.parts):
            if not pj or pj[0] is None or pj[1] is None:
                continue
            p, q = _pseudo(pj[0]), _slot(pj[0])
            if q is not None:
                rf.sets_of.setdefault(('s', q), []).append(j)
            elif p is not None:
                rf.sets_of.setdefault(('p', p), []).append(j)
        rf.memo = {}
    key = ('s', sl) if sl is not None else ('p', ps)
    if key in rf.memo:
        return rf.memo[key]
    rf.memo[key] = []  # a cycle (x = x * y) adds nothing
    out = []
    for j in rf.sets_of.get(key, []):  # live into the block: every set
        for t in op_trees(rf, rf.parts[j][1], j, depth + 1):
            if t not in out:
                out.append(t)
    rf.memo[key] = out
    return out


def op_leaves(rf, g, op, idx):
    lv = set()
    for t in op_trees(rf, op, idx):
        lv |= leaves(g, t)
    return lv - {'?heap', 'CONST'}


# ---------------------------------------------------------------------------------------------------------------------
# MAX / MIN with a constant operand (a literal or a PARAMETER): the final RTL again. MAX_EXPR <x, 0.0> becomes an smax
# insn (or, in vectorised code, UNSPEC_IEEE_MAX) whose pattern is commutative, so the register allocator may put the
# constant in operand 1 (the destination) and the variable in operand 2: the variable then wins a tie (-0.0 against
# 0.0) and a NaN. tools/maxlit.py's rule (the constant wins) holds only where the constant is operand 2.

CONST_SRC = re.compile(r'^\((const_double|const_vector|const_int|const:|mem/u/c|mem/u:|float:\w+ \(const_int)')
FNUM = re.compile(r'^[-+]?(?:\d+\.?\d*|\.\d+)(?:[edq][-+]?\d+)?(?:_\w+)?$', re.I)


def fnum(a):
    """The value of a Fortran numeric literal argument (kind suffix, d exponents), None for anything else."""
    a = a.replace(' ', '')
    if a.startswith('(') and a.endswith(')'):
        a = a[1:-1]
    if not FNUM.match(a):
        return None
    try:
        return float(re.sub(r'_\w+$', '', a).lower().replace('d', 'e').replace('q', 'e'))
    except ValueError:
        return None


def _insn_parts(t):
    """(dest, src, notes) of an insn's single set; notes: [(kind, rtx)]."""
    i = t.find('(set ')
    if i < 0:
        return None, None, []
    j = t.index('(', i + 5)
    dest, j = sexpr(t, j)
    while j < len(t) and t[j] == ' ':
        j += 1
    src = sexpr(t, j)[0] if j < len(t) and t[j] == '(' else None
    notes = []
    for m in re.finditer(r'\(expr_list:(REG_EQUAL|REG_EQUIV) ', t):
        k = m.end()
        while k < len(t) and t[k] == ' ':
            k += 1
        if k < len(t) and t[k] == '(':
            notes.append((m.group(1), sexpr(t, k)[0]))
    return dest, src, notes


def _pseudo(op):
    m = re.search(r'\[(\d+)\]\)*$', op.strip())
    return int(m.group(1)) if m and op.lstrip().startswith(('(reg', '(subreg')) else None


def _hardreg(op):
    m = re.match(r'^\((?:reg|subreg)(?:/[\w/]+)?:\w+ (?:\(reg(?:/[\w/]+)?:\w+ )?(\d+)', op.strip())
    return int(m.group(1)) if m else None


def _slot(op):
    m = re.search(r'%sfp\+?(-?\d+)', op)
    return m.group(1) if m and op.lstrip().startswith('(mem') else None


def _strip_vec(op):
    op = op.strip()
    while op.startswith(('(vec_duplicate', '(vec_select', '(subreg')) and not re.match(r'^\(subreg:\w+ \(reg', op):
        k = op.find('(', 1)
        if k < 0:
            break
        op = sexpr(op, k)[0]
    return op


def _minmax_ops(t):
    """(kind, op1, op2) of an smax / smin insn or of UNSPEC_IEEE_MAX / MIN (maxsd / minsd and the packed forms: op2 is
    the source, returned on a tie or a NaN); None for other insns."""
    if not re.search(r'\(set \(', t):
        return None
    k = re.search(r'\((smax|smin):(?:DF|SF|V\d+DF|V\d+SF) ', t)
    if k:
        kind, i = k.group(1)[1:], k.end()
    else:
        k = re.search(r'\(unspec:(?:DF|SF|V\d+DF|V\d+SF) \[', t)
        u = re.search(r'\] UNSPEC_IEEE_(MAX|MIN)\)', t)
        if not k or not u:
            return None
        kind, i = u.group(1).lower(), k.end()
    ops = []
    while len(ops) < 2 and i < len(t):
        while i < len(t) and t[i] == ' ':
            i += 1
        if i >= len(t) or t[i] != '(':
            break
        e, i = sexpr(t, i)
        ops.append(e)
    return (kind, ops[0], ops[1]) if len(ops) == 2 else None


class RtlFunc:
    """The insns of one function of the final RTL and what is known to hold a constant: pseudos whose every set is a
    constant (or carries a constant REG_EQUIV / REG_EQUAL note) and stack slots only constants are stored to."""

    def __init__(self, name, insns):
        self.name, self.insns = name, insns  # [(text or None for a code_label / barrier)]
        sets_p, sets_s = {}, {}
        self.parts = []
        for t in insns:
            if t is None:
                self.parts.append(None)
                continue
            dest, src, notes = _insn_parts(t)
            self.parts.append((dest, src, notes))
            if dest is None or src is None:
                continue
            cn = any(CONST_SRC.match(_strip_vec(n)) for _, n in notes)
            p = _pseudo(dest)
            if p is not None:
                sets_p.setdefault(p, []).append((src, cn))
            sl = _slot(dest)
            if sl is not None:
                sets_s.setdefault(sl, []).append((src, cn))
        self.cp, self.cs = set(), set()
        for _ in range(3):  # copies of constant pseudos
            for p, ss in sets_p.items():
                if all(cn or self.is_const(src) for src, cn in ss):
                    self.cp.add(p)
            for sl, ss in sets_s.items():
                if all(cn or self.is_const(src) for src, cn in ss):
                    self.cs.add(sl)

    def is_const(self, op):
        op = _strip_vec(op)
        if CONST_SRC.match(op):
            return True
        p = _pseudo(op)
        if p is not None:
            return p in self.cp
        sl = _slot(op)
        return sl is not None and sl in self.cs

    def classify(self, op, idx, depth=0):
        """'C' (a constant), 'V' (a variable) or '?' for an operand of insn idx."""
        op = _strip_vec(op)
        if self.is_const(op):
            return 'C'
        if _pseudo(op) is not None:
            return 'V'
        if op.startswith('(mem'):
            if _slot(op) is None:
                return 'V'  # an array element / a variable in memory
            return 'V' if any(_slot(p[0]) == _slot(op) and p[1] is not None and not self.is_const(p[1])
                              and not any(CONST_SRC.match(_strip_vec(n)) for _, n in p[2])
                              for p in self.parts if p and p[0]) else '?'
        hr = _hardreg(op)
        if hr is None or depth > 3:
            return '?'
        for j in range(idx - 1, max(-1, idx - 400), -1):  # a reload register: its last set in the same block
            pj = self.parts[j]
            if pj is None:
                return '?'
            dest, src, notes = pj
            if dest is not None and _hardreg(dest) == hr and dest.lstrip().startswith(('(reg', '(subreg')):
                if any(CONST_SRC.match(_strip_vec(n)) for _, n in notes):
                    return 'C'
                return self.classify(src, j, depth + 1) if src else '?'
        return '?'


def parse_final_funcs(path):
    funcs, fn, insns, cur = [], None, [], []

    def flush():
        if cur:
            insns.append(' '.join(x.strip() for x in cur))
            cur.clear()

    for raw in open(path, encoding='latin-1'):
        if raw.startswith(';; Function '):
            flush()
            if fn is not None:
                funcs.append(RtlFunc(fn, insns))
            fn, insns = raw.split()[2], []
            continue
        m = RTL_START.match(raw)
        if m:
            flush()
            if m.group(1) in ('code_label', 'barrier', 'jump_insn', 'call_insn', 'jump_table_data'):
                insns.append(None)  # a block boundary (a call clobbers the registers): a backward search stops
                continue
            if m.group(1) in ('note', 'debug_insn'):
                continue
            cur.append(raw)
        elif cur:
            cur.append(raw)
    flush()
    if fn is not None:
        funcs.append(RtlFunc(fn, insns))
    return funcs


def gimple_kind(g, tree, depth=0):
    """'C' / 'V' / '?' for an SSA name or a declaration of the optimized GIMPLE: a constant assignment or a PHI of
    constants is 'C'; a MAX_EXPR / MIN_EXPR (the insn's own result, coalesced with its tied operand) is '?'."""
    if g is None or tree is None or depth > 6:
        return '?'
    tree = tree.strip()
    if const_tree(tree):
        return 'C'
    if VCTOR.match(tree):
        return 'V'  # a splat of a variable
    if not SSA.match(tree):
        return 'V'  # a declaration in memory (a variable, an array element)
    rhss = g.defs.get(tree, []) + g.defs.get(tree.replace('(D)', ''), [])
    if not rhss:
        return 'V'  # a default definition (a dummy argument)
    ks = set()
    for rhs in rhss:
        rhs = rhs.strip()
        if NODE.match(rhs):
            ks.add('?')
        elif rhs.startswith('PHI'):
            args = [x.strip() for x in re.sub(r'\(\d+\)', '', rhs[rhs.find('<') + 1:rhs.rfind('>')]).split(',')]
            sub = {gimple_kind(g, x, depth + 1) if not const_tree(x) else 'C' for x in args if x}
            ks.add(sub.pop() if len(sub) == 1 else '?')
        elif const_tree(rhs):
            ks.add('C')
        elif re.match(r'^[\w.$]+(?:\(D\))?$', rhs):
            ks.add(gimple_kind(g, rhs, depth + 1))
        else:
            ks.add('V')  # arithmetic, a load, a call: not a literal (constants are folded)
    return ks.pop() if len(ks) == 1 else '?'


RTL_ARITH = re.compile(r'^\((plus|minus|mult|div|neg|abs|sqrt|fma|smax|smin|float|unsigned_float|fix|float_extend|'
                       r'float_truncate|unspec|vec_concat|vec_merge|if_then_else|and|ior|xor|not|ashift|lshiftrt|'
                       r'copysign|call)[:/ ]')


def op_kind(rf, g, op, idx, tied=False, depth=0):
    """'C', 'V' or '?' for an operand of insn idx: the RTL first (constants, constant pseudos, the last set of the
    register or stack slot in the block: a load, an expression, a copy), then the GIMPLE definition of the operand's
    tree (a pseudo or slot live into the block)."""
    op = _strip_vec(op)
    if CONST_SRC.match(op):
        return 'C'
    if RTL_ARITH.match(op):
        return 'V'  # computed (an expression of constants is folded)
    if op.startswith('(mem') and _slot(op) is None:
        return 'V'  # an array element / a variable in memory
    if depth > 4:
        return '?'
    hr, sl = _hardreg(op), _slot(op)
    for j in range(idx - 1, max(-1, idx - 400), -1):  # the last set in the block
        pj = rf.parts[j]
        if pj is None:
            break
        dest, src, notes = pj
        if dest is None:
            continue
        if (hr is not None and _hardreg(dest) == hr and dest.lstrip().startswith(('(reg', '(subreg'))) or \
                (sl is not None and _slot(dest) == sl):
            if any(CONST_SRC.match(_strip_vec(n)) for _, n in notes):
                return 'C'
            if src is None:
                return '?'
            return op_kind(rf, g, src, j, False, depth + 1)
    if rf.is_const(op):
        return 'C'  # a constant pseudo / slot (all its sets constants) live into the block
    if sl is not None:
        return rf.classify(op, idx)
    tree = rtl_operand(op)
    if tree is not None:
        k = gimple_kind(g, tree)
        if k != '?':
            return k
    return '?'


def const_file(f90, dump, final, params=frozenset()):
    """The MAX / MIN calls with a constant operand and, per insn, which side wins a tie: 'C' (the constant is operand
    2) or 'V' (the variable is). Records: args, ids, cidx (the constant arguments), vset (the arguments the variable
    operand holds), ws (the winners of all the call's insns for that vset), cw ('C', 'V', None: mixed or unknown)."""
    lines = open(f90, encoding='latin-1').read().split('\n')
    gfun = {f.name: f for f in parse_dump(dump, lines)}
    sites = {}
    for rf in parse_final_funcs(final):
        g = gfun.get(rf.name)
        for idx, t in enumerate(rf.insns):
            if t is None:
                continue
            mm = _minmax_ops(t)
            if not mm:
                continue
            loc = re.search(r'"([^"]+)":(\d+):\d+', t)
            if not loc:
                continue
            kind, o1, o2 = mm
            _, _, notes = rf.parts[idx]
            nv = None  # the REG_EQUAL note: MAX (x, const): x's pseudo
            for nk, n in notes:
                nn = _minmax_ops('(set (x) ' + n + ')')
                if nn and nn[0] == kind:
                    a, b = rf.is_const(nn[1]), rf.is_const(nn[2])
                    if a != b:
                        nv = nn[2] if a else nn[1]
            c1 = c2 = None
            if nv is not None and _pseudo(nv) is not None and _pseudo(o1) != _pseudo(o2):
                # the note states the insn's value: MAX (x, constant) with x the operand of x's pseudo, so the other
                # operand holds the constant (a pseudo set elsewhere to other values, a cstore / prephitmp)
                if _pseudo(o1) == _pseudo(nv):
                    c1, c2 = 'V', 'C'
                elif _pseudo(o2) == _pseudo(nv):
                    c1, c2 = 'C', 'V'
            if c1 is None:
                c1, c2 = op_kind(rf, g, o1, idx, True), op_kind(rf, g, o2, idx)
            if c1 == c2 and c1 != '?' and nv is None:
                continue  # two variables (varmax's oracle) or two constants
            if c2 in ('C', 'V') and c1 != c2:
                w = c2
            elif c2 == '?' and c1 in ('C', 'V'):
                w = 'V' if c1 == 'C' else 'C'
            else:
                w = '?'
            # the operand that holds the variable, for the argument mapping; the GIMPLE node of the insn's result
            vop = o1 if w == 'C' else (o2 if w == 'V' else (nv or o1))
            dest = _insn_parts(t)[0]
            dnode = None
            if g is not None and dest:
                dt = rtl_operand(_strip_vec(dest))
                for rhs in (g.defs.get(dt, []) if dt else []):
                    n = NODE.match(rhs)
                    if n and n.group(1).lower() == kind:
                        dnode = split_top(n.group(2))
            tree = rtl_operand(_strip_vec(vop)) or (rtl_operand(nv) if nv else None)
            lv = set()
            if g is not None and tree:
                lv = leaves(g, tree)
            if g is not None and dnode and (not lv or lv <= {'?heap', 'CONST'}):
                for x in dnode:
                    if not const_tree(x):
                        lv |= leaves(g, x)
            lv.discard('?heap')
            lv.discard('CONST')
            ln = int(loc.group(2))
            stmt, start = fortran_stmt(lines, ln)
            cands = []
            for ci, (k, args, ids, off) in enumerate(fcalls(stmt)):
                if k != kind:
                    continue
                vs = assign(lv, ids)
                lit = [i for i, a in enumerate(args) if fnum(a) is not None or (ids[i] and ids[i] <= params)]
                if not lit:
                    continue
                if len(args) == 2:
                    if not vs and len(lit) == 1:
                        vs = {1 - lit[0]}
                    if len(vs) != 1 or (1 - next(iter(vs))) not in lit:
                        continue
                    cidx = [1 - next(iter(vs))]
                else:
                    if not vs:
                        continue
                    cidx = [i for i in lit if i not in vs]
                    if not cidx:
                        continue
                cov = sum(1 for x in lv if any(x in i for i in ids))
                cands.append(((cov, 1 if lit else 0, -len(args), -ci), ci, args, ids, sorted(vs), cidx))
            if not cands:
                rec = sites.setdefault((start, kind, -1, ()), {'line': start, 'kind': kind, 'func': rf.name,
                                                              'stmt': stmt[:300], 'args': None, 'ids': None,
                                                              'cidx': [], 'vset': [], 'ws': []})
                if w not in rec['ws']:
                    rec['ws'].append(w)
                continue
            cands.sort(key=lambda c: c[0], reverse=True)
            if len(cands) > 1 and cands[0][0][:2] == cands[1][0][:2] and cands[0][4] != cands[1][4]:
                w = '?'
            _, ci, args, ids, vs, cidx = cands[0]
            rec = sites.setdefault((start, kind, ci, tuple(vs)), {'line': start, 'kind': kind, 'func': rf.name,
                                                                  'stmt': stmt[:300], 'args': args,
                                                                  'ids': [sorted(i) for i in ids], 'cidx': cidx,
                                                                  'vset': vs, 'ws': []})
            if w not in rec['ws']:
                rec['ws'].append(w)
    out = []
    for r in sites.values():
        r['ws'].sort()
        r['cw'] = r['ws'][0] if len(r['ws']) == 1 and r['ws'][0] != '?' else None
        r['cval'] = [fnum(r['args'][i]) for i in r['cidx']] if r['args'] else []
        # the varmax record fields: the argument that wins a tie
        r['winner'] = (r['cidx'][0] if r['cw'] == 'C' and len(r['cidx']) == 1 else
                       r['vset'][0] if r['cw'] == 'V' and len(r['vset']) == 1 else None)
        r['mixed'] = r['cw'] is None
        r['nodes'] = [[r['winner']]] if r['winner'] is not None else []
        r['const'] = True
        out.append(r)
    return out


def parameter_names(work):
    """The names of the named constants (PARAMETER) of the preprocessed sources in an oracle work directory (one set
    for all files: modules share theirs)."""
    out = set()
    for dp, _, fs in os.walk(work):
        for x in fs:
            if not x.endswith('.f90'):
                continue
            stmt = ''
            for raw in open(os.path.join(dp, x), encoding='latin-1'):
                l = raw.split('!')[0].rstrip()
                stmt += ' ' + l.strip().lstrip('&')
                if stmt.endswith('&'):
                    stmt = stmt[:-1]
                    continue
                st, stmt = stmt.strip(), ''
                low = st.lower()
                if 'parameter' not in low:
                    continue
                m = re.match(r'^parameter\s*\((.*)\)\s*$', low)
                body = m.group(1) if m else (low.split('::', 1)[1] if '::' in low and re.search(
                    r'\bparameter\b', low.split('::', 1)[0]) else None)
                if body is None:
                    continue
                depth, cur, parts = 0, '', []
                for c in body:
                    if c in '([':
                        depth += 1
                    elif c in ')]':
                        depth -= 1
                    if c == ',' and depth == 0:
                        parts.append(cur); cur = ''
                    else:
                        cur += c
                parts.append(cur)
                for part in parts:
                    nm = re.match(r'^\s*([a-z_]\w*)\s*(?:\([^=]*\))?\s*=', part)
                    if nm:
                        out.add(nm.group(1))
    return out


def const_oracle(a):
    """Reads the dumps of an `oracle` run's --work directory (preprocessed .f90, optimized GIMPLE, final RTL)."""
    work = os.path.abspath(a.work)
    recs, nf = [], 0
    params = parameter_names(work)
    for dp, _, fs in os.walk(work):
        for x in sorted(fs):
            if not x.endswith('.final') or '.f90.' not in x:
                continue
            stem = x.split('.f90.')[0]
            if stem in NOOPT_RULE:
                continue
            f90 = os.path.join(dp, stem + '.f90')
            dumps = [y for y in fs if y.startswith(stem + '.f90.') and y.endswith('optimized')]
            if not os.path.exists(f90) or not dumps:
                continue
            src = [y for y in fs if y.startswith(stem + '.') and y.endswith(('.F', '.F90'))]
            rel = os.path.relpath(os.path.join(dp, src[0] if src else stem + '.F'), work)
            nf += 1
            for r in const_file(f90, os.path.join(dp, dumps[0]), os.path.join(dp, x), params):
                r['file'] = rel
                recs.append(r)
    recs.sort(key=lambda r: (r['file'], r['line'], r['kind']))
    out = {'wrf_build': a.wrf_build or os.path.basename(work), 'sites': recs}
    if a.out.endswith('.gz'):
        import gzip
        json.dump(out, gzip.open(a.out, 'wt'), indent=0)
    else:
        json.dump(out, open(a.out, 'w'), indent=0)
    print(f'const-oracle: {nf} files, {len(recs)} calls: {sum(1 for r in recs if r["cw"] == "C")} constant wins, '
          f'{sum(1 for r in recs if r["cw"] == "V")} variable wins, {sum(1 for r in recs if r["cw"] is None)} mixed / '
          f'unknown, {sum(1 for r in recs if not r["args"])} unmapped')
    return 0


def source_calls(f90, rel, recs, dump=None):
    """Adds the MAX / MIN calls of two or more non-constant arguments that the optimized GIMPLE has no node for (folded
    into other code, or real operands the trace did not reach): a C++ site that ports one is 'unknown', not matched to
    a neighbour."""
    lines = open(f90, encoding='latin-1').read().split('\n')
    kinds = {}  # (line, kind) -> the types of the GIMPLE MAX_EXPR / MIN_EXPR at that line ('int' / 'real')
    if dump:
        for fn in parse_dump(dump, lines):
            for kind, ln, lhs, op0, op1 in fn.nodes:
                kinds.setdefault((ln, kind), set()).add('real' if is_real(fn, lhs) else 'int')
    have = {(r['line'], r['kind'], r['stmt'][:300]) for r in recs if r['file'] == rel and r['args']}
    seen_lines = {r['line'] for r in recs if r['file'] == rel}
    out, n = [], 0
    while n < len(lines):
        stmt, start = fortran_stmt(lines, n + 1)
        nxt = n + 1
        while nxt < len(lines) and lines[nxt - 1].split('!')[0].rstrip().endswith('&'):
            nxt += 1
        n = nxt
        for ci, (k, args, ids, off) in enumerate(fcalls(stmt)):
            if sum(1 for i in ids if i) < 2:
                continue
            if start in seen_lines and any(h[0] == start and h[1] == k for h in have):
                continue
            ty = set()
            for ln in range(start, nxt + 1):
                ty |= kinds.get((ln, k), set())
            out.append({'file': rel, 'line': start, 'kind': k, 'func': '', 'stmt': stmt[:300], 'args': args,
                        'ids': [sorted(i) for i in ids], 'nodes': [], 'winner': None, 'mixed': False,
                        'no_node': True, 'int': ty == {'int'}})
    return out


def winner(rec):
    """Which source argument wins a tie of all the call's operands: final-RTL records (nodes: the arguments operand 2
    holds, one per insn) when every insn's operand 2 is the same single argument; GIMPLE records: the second operand
    of the root node, recursively. None when the code paths differ or the nodes are not mapped."""
    if rec['nodes'] and not isinstance(rec['nodes'][0][0], list):
        if len(rec['args']) > 2:
            # three or more operands, one insn per pair in program order: the last insn's operand 2 wins a tie of all
            # (other ties follow the order of the insns); several code paths: undecided
            if len(rec['nodes']) != len(rec['args']) - 1 or len(rec['nodes'][-1]) != 1 or rec['nodes'][-1][0] == '?':
                return None
            return rec['nodes'][-1][0]
        ws = {tuple(n) for n in rec['nodes']}
        if len(ws) != 1:
            return None
        w = ws.pop()
        if len(w) != 1 or w[0] == '?':
            return None
        return w[0]
    nodes = [n for n in rec['nodes'] if len(n) == 2]
    if not nodes or len(nodes) != len(rec['nodes']):
        return None
    n = len(rec['args'])
    var = set(i for i, ids in enumerate(rec['ids']) if ids)
    roots = [nd for nd in nodes if set(nd[0]) | set(nd[1]) >= var]
    if len(roots) != 1 and n == 2:
        return None if len(roots) > 1 else None
    ws = set()
    for nd in (roots or nodes):
        side = nd[1]
        while len(side) > 1:  # descend into the node that combines those arguments
            sub = [x for x in nodes if sorted(set(x[0]) | set(x[1])) == side]
            if not sub:
                break
            side = sub[0][1]
        ws.add(tuple(side))
    if len(ws) != 1:
        return None
    w = ws.pop()
    return w[0] if len(w) == 1 else None


# files configure.wrf builds with a rule of their own (standard.exe on the .F, one cpp pass; FCREDUCEDOPT = FCOPTIM)
OWN_RULE = {'module_sf_ruclsm'}
# files configure.wrf builds with FCNOOPT (-O0; I/O, no ported MIN / MAX): left out of the oracle
NOOPT_RULE = {'module_wps_io_arw', 'wrf_bdyout', 'wrf_bdyin', 'input_wrf', 'output_wrf'}


def build_one(job):
    src, wrf, out_dir, flags, modi = job[:5]
    params = job[6] if len(job) > 6 else frozenset()
    stem = os.path.splitext(os.path.basename(src))[0]
    rel = os.path.relpath(src, wrf)
    wd = os.path.join(out_dir, os.path.dirname(rel))
    if len(job) > 5 and job[5]:  # --reparse: the preprocessed source and the dump of an earlier run
        f90 = os.path.join(wd, stem + '.f90')
        dumps = [x for x in os.listdir(wd) if x.startswith(stem + '.f90.') and x.endswith('optimized')] \
            if os.path.isdir(wd) else []
        finals = [x for x in os.listdir(wd) if x.startswith(stem + '.f90.') and x.endswith('final')] \
            if os.path.isdir(wd) else []
        if not os.path.exists(f90) or not dumps or not finals:
            return rel, None, 'no earlier dump'
        recs = oracle_file(f90, os.path.join(wd, dumps[0]), os.path.join(wd, finals[0]), params)
        for r in recs:
            r['file'] = rel
        return rel, recs + source_calls(f90, rel, recs, os.path.join(wd, dumps[0])), ''
    os.makedirs(wd, exist_ok=True)
    f90 = os.path.join(wd, stem + '.f90')
    shutil.copy(src, os.path.join(wd, os.path.basename(src)))
    if stem in OWN_RULE:  # configure.wrf's own rule: $(SED_FTN) $*.F > $*.b; $(CPP) ... $*.b > $*.f90
        b = subprocess.run([os.path.join(wrf, 'tools', 'standard.exe'), os.path.basename(src)], cwd=wd,
                           capture_output=True, text=True).stdout
        open(os.path.join(wd, stem + '.b'), 'w').write(b)
        txt = subprocess.run(['/lib/cpp', '-P', '-nostdinc', '-I' + os.path.join(wrf, 'inc')] + flags['cpp'] +
                             [stem + '.b'], cwd=wd, capture_output=True, text=True).stdout
        open(f90, 'w').write(txt)
    else:
        sed = subprocess.run(['sed', '-e', r"s/^\!.*'.*//", '-e', r"s/^ *\!.*'.*//", os.path.basename(src)], cwd=wd,
                             capture_output=True, text=True).stdout
        open(os.path.join(wd, stem + '.G'), 'w').write(sed)
        bb = subprocess.run(['/lib/cpp', '-P', '-nostdinc', '-I' + os.path.join(wrf, 'inc')] + flags['cpp'] +
                            ['-I.', '-I' + os.path.dirname(src), stem + '.G'], cwd=wd, capture_output=True,
                            text=True).stdout
        open(os.path.join(wd, stem + '.bb'), 'w').write(bb)
        std = subprocess.run([os.path.join(wrf, 'tools', 'standard.exe'), stem + '.bb'], cwd=wd, capture_output=True,
                             text=True).stdout
        txt = subprocess.run(['/lib/cpp', '-P', '-nostdinc', '-traditional-cpp'] + flags['cpp2'], input=std, cwd=wd,
                             capture_output=True, text=True).stdout
        open(f90, 'w').write(txt)
    for x in os.listdir(wd):
        if x.startswith(stem + '.f90.') and x.endswith(('optimized', 'final')):
            os.remove(os.path.join(wd, x))
    p = subprocess.run(['gfortran', '-c'] + flags['fc'] + modi + ['-J', wd, stem + '.f90', '-o', stem + '.o',
                                                                   '-fdump-tree-optimized-lineno', '-fdump-rtl-final'],
                       cwd=wd, capture_output=True, text=True)
    dumps = [x for x in os.listdir(wd) if x.startswith(stem + '.f90.') and x.endswith('optimized')]
    finals = [x for x in os.listdir(wd) if x.startswith(stem + '.f90.') and x.endswith('final')]
    if p.returncode or not dumps or not finals:
        return rel, None, p.stderr[-400:]
    recs = oracle_file(f90, os.path.join(wd, dumps[0]), os.path.join(wd, finals[0]), params)
    for r in recs:
        r['file'] = rel
    return rel, recs + source_calls(f90, rel, recs, os.path.join(wd, dumps[0])), ''


def make_flags(wrf):
    # the core switches ./compile em_real exports (configure.wrf: -DEM_CORE=$(WRF_EM_CORE) ...): without them make -n
    # leaves -DEM_CORE= empty and cpp takes the #else of every `#if ( EM_CORE == 1 )` (WRF's compile.log has 1 / 0)
    out = subprocess.run(['make', '-n', '-W', 'module_mp_kessler.F', 'module_mp_kessler.o', 'WRF_SRC_ROOT_DIR=' + wrf,
                          'WRF_EM_CORE=1', 'WRF_NMM_CORE=0', 'WRF_DA_CORE=0', 'WRF_PLUS_CORE=0', 'WRF_NMM_NEST=0'],
                         cwd=os.path.join(wrf, 'phys'), capture_output=True, text=True).stdout.split('\n')
    cpp1 = next(l for l in out if l.startswith('/lib/cpp') and '.G' in l).split()
    cpp1 = [x for x in cpp1[3:] if x not in ('module_mp_kessler.G', '>', 'module_mp_kessler.bb') and not x.startswith('-I')]
    cpp2 = next(l for l in out if 'standard.exe' in l).split('|')[1].split('>')[0].split()[3:]
    fc = next(l for l in out if 'gfortran' in l and ' -c ' in l).split()
    i = fc.index('-c')
    fc = [x for x in fc[i + 1:] if x != 'module_mp_kessler.f90']
    return {'cpp': cpp1, 'cpp2': [x for x in cpp2 if x != '-traditional-cpp'], 'fc': fc}


def oracle(a):
    wrf = os.path.abspath(a.wrf_build)
    flags = make_flags(wrf) if not a.reparse else None
    modi = [] if a.reparse else sorted(set('-I' + d for d, _, fs in os.walk(wrf) if any(x.endswith('.mod') for x in fs)))
    srcs = []
    for sub in ('phys', 'dyn_em', 'share'):
        for d, _, fs in os.walk(os.path.join(wrf, sub)):
            for x in sorted(fs):
                if x.endswith(('.F', '.F90')) and os.path.exists(os.path.join(d, os.path.splitext(x)[0] + '.o')) \
                        and os.path.splitext(x)[0] not in NOOPT_RULE:
                    p = os.path.join(d, x)
                    if a.only and not re.search(a.only, os.path.relpath(p, wrf)):
                        continue
                    srcs.append(p)
    out_dir = os.path.abspath(a.work)
    params = frozenset(parameter_names(out_dir)) if os.path.isdir(out_dir) else frozenset()
    allrecs, fails = [], []
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        for rel, recs, err in ex.map(build_one, [(s, wrf, out_dir, flags, modi, a.reparse, params) for s in srcs]):
            if recs is None:
                fails.append((rel, err))
                print(f'oracle: {rel} failed: {err.strip()[-200:]}', file=sys.stderr)
            else:
                allrecs.extend(recs)
    for r in allrecs:
        if r.get('no_node'):
            continue
        w = winner(r) if r['args'] else None
        r['winner'] = w
        r['mixed'] = r['args'] is not None and w is None
    prev = []
    if a.merge and os.path.exists(a.out):
        done = {r['file'] for r in allrecs}
        prev = [r for r in json.load(open(a.out))['sites'] if r['file'] not in done]
    allrecs = prev + allrecs
    allrecs.sort(key=lambda r: (r['file'], r['line'], r['kind']))
    json.dump({'wrf_build': os.path.basename(wrf), 'fc': flags['fc'] if flags else None, 'sites': allrecs}, open(a.out, 'w'), indent=0)
    n = len(allrecs)
    print(f'oracle: {len(srcs)} files ({len(fails)} failed), {n} calls: '
          f'{sum(1 for r in allrecs if r["winner"] is not None)} with a winner, '
          f'{sum(1 for r in allrecs if r["mixed"])} mixed, {sum(1 for r in allrecs if not r["args"])} unmapped')
    return 1 if fails else 0


# ---------------------------------------------------------------------------------------------------------------------
# the C++ side

SOURCES = dict(maxlit.SOURCES)
SOURCES.update({
    'phys/bl_acm': ['module_bl_acm'], 'phys/bl_gwdo': ['module_bl_gwdo', 'bl_gwdo'], 'phys/bl_myj': ['module_bl_myjpbl'],
    'phys/bl_mynn': ['module_bl_mynnedmf'], 'phys/bl_shinhong': ['module_bl_shinhong', 'bl_shinhong'],
    'phys/bl_ysu': ['module_bl_ysu', 'bl_ysu'], 'phys/cu_bmj': ['module_cu_bmj'],
    'phys/cu_kf': ['module_cu_kfeta'], 'phys/cu_ntiedtke': ['module_cu_ntiedtke', 'cu_ntiedtke'],
    'phys/fdda': ['module_fdda', 'module_fddagd', 'module_fddaobs'], 'phys/fogdes': ['module_bl_fogdes', 'module_sf_fogdes'],
    'phys/lsm_noah': ['module_sf_noahlsm', 'module_sf_noahdrv', 'module_sf_noah_seaice'], 'phys/lsm_slab': ['module_sf_slab'],
    'phys/mp_lin': ['module_mp_lin'], 'phys/mp_radar': ['module_mp_radar', 'mp_radar'],
    'phys/mp_wsm6': ['module_mp_wsm6', 'mp_wsm6'], 'phys/ra_rrtmg_common': ['module_ra_rrtmg_lw', 'module_ra_rrtmg_sw'],
    'phys/ra_rrtmg_lw': ['module_ra_rrtmg_lw'], 'phys/ra_rrtmg_sw': ['module_ra_rrtmg_sw'], 'phys/ra_rrtm_lw': ['module_ra_rrtm'],
    'phys/ra_sw_dudhia': ['module_ra_sw'], 'phys/sf_myjsfc': ['module_sf_myjsfc'],
    'phys/sf_mynn': ['module_sf_mynnsfc'], 'phys/sf_pxsfclay': ['module_sf_pxsfclay'],
    'phys/sf_qnsesfc': ['module_sf_qnsesfc'], 'phys/sf_sfclayrev': ['module_sf_sfclayrev', 'sf_sfclayrev'],
    'phys/sf_urban': ['module_sf_urban'], 'phys/cu_gfl': ['module_cu_gfl'],
    'phys/driver': maxlit.SOURCES['phys/driver'] + ['module_physics_addtendc', 'module_diagnostics_driver', 'module_diag_'],
    'dyn': ['module_', 'solve_em', 'start_em'], 'dyn/diffusion': ['module_diffusion_em'],
    'nest': ['interp_fcn', 'module_'], 'core': ['module_'],
    'phys/lsm_px': ['module_sf_pxlsm'], 'phys/mp_fer': ['module_mp_fer_hires'],
    'phys/mp_gsfcgce': ['module_mp_gsfcgce_4ice_nuwrf'],
})
TIE2 = maxlit.SECOND | maxlit.LIBM  # helpers that return the second operand on a tie (glibc fmax(x, y): y)


# the schemes whose FP64 references come from WRF's -r8 -fdefault-double-8 build (tests/phys/<dir>/run_test.sh
# `wrf_need r8d8` / `run_kind r8d8`, docs/PHYSICS_SUITE.md; tests/tools/test_varmax.py keeps the two in step); the
# others from -r8. FP32: the real*4 build. (diag_nwp's column test is r8d8 too: phys/driver/diag_nwp.hpp, whose r8
# and r8d8 oracles agree, stays with phys/driver.)
R8D8_DIRS = {'phys/bl_mynn', 'phys/sf_mynn', 'phys/mp_thompson', 'phys/mp_radar', 'phys/cu_ntiedtke', 'phys/cu_gfl',
             'phys/mp_nssl', 'phys/mp_p3'}
# c_max_r4first(a, b) / c_min_r4first: b on a tie in FP64, a in FP32 (sites whose WRF r8 and r4 builds differ)
SPLIT = {'c_max_r4first', 'c_min_r4first'}


def flavor_of(path):
    m = re.search(r'(r8d8|r8|r4)', os.path.basename(path))
    return m.group(1) if m else None


def flavor_applies(flavor, d):
    if flavor == 'r8':
        return d not in R8D8_DIRS
    if flavor == 'r8d8':
        return d in R8D8_DIRS
    return True


def cxx_tie(fn, flavor=None):
    if fn in ('fmax_x86_k', 'fmin_x86_k'):
        return 1  # fmax_x86_k(k, x): k wins (passed second)
    if fn in SPLIT:
        return 0 if flavor == 'r4' else 1
    return 1 if fn in TIE2 else 0


def ids_of(arg):
    return maxlit.cxx_ids(arg) - FINTR


def cxx_sites(root, dirs=None):
    for p, line, fn, args, st, ae, end in maxlit.sites(root, True):
        rel = os.path.relpath(p, root)
        if dirs and not any(rel.startswith(d.rstrip('/') + '/') for d in dirs):
            continue
        if maxlit.is_lit(args[0]) or maxlit.is_lit(args[1]):
            continue
        yield rel, line, fn, args, st, ae, end


def fortran_pool(recs, d):
    pref = SOURCES.get(d)
    if pref is None:
        return []
    def ok(r):
        b = os.path.basename(r['file'])
        if b.startswith(('module_mp_wsm6r', 'module_mp_wsm7', 'module_mp_wdm7')):  # other schemes of the same prefix
            return False
        return any(b.startswith(x) or r['file'].startswith(x) for x in pref) or ('noahmp/' in pref and 'noahmp/' in r['file'])
    return [r for r in recs if ok(r)]


# C++ files whose statements end in `// <line>`: the line before the Fortran statement they port in the preprocessed
# .f90 the oracles read (the translator's numbering); the call is looked for in that statement only (its first
# LINE_TAG_SPAN lines: continuation lines)
LINE_TAGGED = {'phys/mp_nssl/nssl_kernel.hpp'}
LINE_TAG_SPAN = 12
LINE_TAG = re.compile(r'//\s*(\d+)\s*$')


def line_window(rel, src, st):
    """The Fortran lines (lo, hi, file) the call at offset st ports, or None: `varmax: F90 [<file>:]<line>` on the
    call's line names it (a C++ path that ports one of several alike Fortran statements, read by eye; <file>: the
    Fortran file's name without its suffix, for a call that ports another scheme's file), the `// <line>` tag of a
    LINE_TAGGED file's statement gives its statement."""
    ls = src.rfind('\n', 0, st) + 1
    le = src.find('\n', st)
    pin = re.search(r'varmax: F90 (?:([\w.]+):)?(\d+)', src[ls:le if le >= 0 else len(src)])
    if pin:
        return int(pin.group(2)), int(pin.group(2)), pin.group(1)
    if rel not in LINE_TAGGED:
        return None
    se = src.find(';', st)
    le = src.find('\n', se if se >= 0 else st)
    for l in reversed(src[ls:le if le >= 0 else len(src)].split('\n')):
        m = LINE_TAG.search(l)
        if m:
            return int(m.group(1)), int(m.group(1)) + LINE_TAG_SPAN, None
    return None


def pin_pool(recs, win):
    """The oracle calls of the Fortran file a pin names (None: no file named)."""
    if not win or not win[2]:
        return None
    return [r for r in recs if os.path.splitext(os.path.basename(r['file']))[0] == win[2]]


# pieces of numeric literals the oracle's identifier sets hold (0.5_kind_phys, 1.d0, 2.e6): no names
LITJUNK = re.compile(r'^(?:_\w+|[ed]\d+)$')


def match_site(fn, args, pool, tag=None):
    """The oracle call a C++ call ports: the same kind, the C++ operands' identifiers against the Fortran arguments'
    (tag: only the Fortran statement a LINE_TAGGED line names). Returns (score, rec, i0, i1, ambiguous, tied): the
    Fortran arguments the C++ operands port."""
    kind = maxlit.kind_of(fn)
    c0, c1 = ids_of(args[0]) - IDX, ids_of(args[1]) - IDX  # loop indices name no operand
    if not c0 or not c1:
        return None
    best, cands = None, []
    for r in pool:
        if r['kind'] != kind or not r['args']:
            continue
        if tag is not None and not tag[0] <= r['line'] <= tag[1]:
            continue
        ids = [set(t for t in i if not LITJUNK.match(t) and t not in IDX) for i in r['ids']]
        for i0 in range(len(ids)):
            for i1 in range(len(ids)):
                if i0 == i1 or not ids[i0] or not ids[i1]:
                    continue
                if len(ids) > 2:
                    continue
                s = (len(c0 & ids[i0]) + len(c1 & ids[i1])) / len((c0 | c1) | (ids[i0] | ids[i1]))
                if len(c0 & ids[i0]) == 0 or len(c1 & ids[i1]) == 0:
                    continue
                cands.append((s, r, i0, i1))
                if best is None or s > best[0]:
                    best = (s, r, i0, i1)
    if best is None:
        return None
    # the calls that match as well: when they disagree about the operand that wins a tie, the site is ambiguous
    tied = [c for c in cands if abs(c[0] - best[0]) < 1e-9]
    tie = {var_side(c) for c in tied}
    return best + (len(tie) > 1, tied)


def var_side(c):
    """What a candidate (score, rec, i0, i1) decides: the operand that wins a tie, mixed, no node (no MIN / MAX left in
    the object: its tie side is not known, so it never agrees with a call that has one)."""
    return (c[1]['winner'] == c[3], c[1]['mixed'], bool(c[1].get('no_node')))


def compare(root, recs, dirs=None, threshold=0.5, flavor=None):
    out = []
    pools = {}
    for rel, line, fn, args, st, ae, end in cxx_sites(root, dirs):
        d = os.path.dirname(rel)
        if flavor and not flavor_applies(flavor, d):
            continue
        if flavor == 'r4' and rel.startswith(FP64_ONLY):
            continue
        if d not in pools:
            pools[d] = fortran_pool(recs, d)
        src = open(os.path.join(root, rel), encoding='utf-8', errors='replace').read()
        ls = src.rfind('\n', 0, st) + 1
        le = src.find('\n', end)
        text = src[ls:le if le >= 0 else len(src)]
        keep = re.search(r'varmax: keep(?: \(([^)]*)\))?', text) or re.search(r'varmax: keep(?: \(([^)]*)\))?',
                                                                              src[src.rfind('\n', 0, ls - 1) + 1:ls])
        win = line_window(rel, src, st)
        pool = pin_pool(recs, win) or pools[d]
        m = match_site(fn, args, pool, win) if pool else None
        want = None
        if m is None or m[0] < threshold:
            v, r = 'nomatch', (m[1] if m else None)
        else:
            s, r, i0, i1, amb, tied = m
            w = r['winner']
            cw = i1 if cxx_tie(fn, flavor) == 1 else i0
            if w is not None and not amb and not r['mixed'] and not r.get('no_node'):
                want = 0 if w == i0 else 1  # the C++ operand that has to win a tie
            if r.get('no_node'):
                v = 'int' if r.get('int') else 'unknown'  # an integer MAX / MIN: no signed zero, no NaN
            elif amb:
                v = 'ambiguous'
            elif r['mixed'] or w is None:
                v = 'mixed'
            else:
                v = 'ok' if cw == w else 'swap'
        if keep and v == 'swap':
            v = 'keep'
        out.append({'file': rel, 'line': line, 'fn': fn, 'args': args, 'verdict': v, 'start': st, 'ae': ae,
                    'end': end, 'score': round(m[0], 2) if m else 0, 'want': want, 'keep': bool(keep),
                    'rec': r if m and m[0] >= threshold else None, 'tied': m[5] if m and v == 'ambiguous' else [],
                    'uniq': bool(m) and len({(c[1]['file'], c[1]['line']) for c in m[5]}) == 1,
                    'fortran': f"{r['file']}:{r['line']} {r['stmt'][:120]}" if r else '',
                    'wrf_nodes': r['nodes'] if r else None})
    var_order_resolve(out, flavor)
    return out


def order_between(r, prev, nxt):
    """Whether the Fortran call r lies between the nearest anchors (index, file, line) before and after a C++ call
    that port the same Fortran file (both needed, in order)."""
    lo = next((a[2] for a in reversed(prev) if a[1] == r['file']), None)
    hi = next((a[2] for a in nxt if a[1] == r['file']), None)
    return lo is not None and hi is not None and lo <= r['line'] <= hi


def var_order_resolve(out, flavor):
    """Ambiguous calls (textually alike Fortran calls with different winners) between two matched calls of the same
    C++ file: the candidates whose Fortran line lies between the lines those neighbours port (the ports keep the source
    order within a routine); resolved when the remaining candidates agree. The neighbours are calls matched to one
    Fortran line (not one of several alike lines that happen to agree), and the call needs one on each side in the
    same Fortran file, in order: a C++ routine placed before the routine it calls (slope_snow ahead of the kernel; its
    Fortran is after) has none before it."""
    byfile = {}
    for x in out:
        byfile.setdefault(x['file'], []).append(x)
    for xs in byfile.values():
        xs.sort(key=lambda y: y['start'])
        anchors = [(i, y['rec']['file'], y['rec']['line']) for i, y in enumerate(xs)
                   if y['verdict'] in ('ok', 'swap', 'mixed', 'keep') and y['rec'] and y.get('uniq')]
        for i, x in enumerate(xs):
            if x['verdict'] != 'ambiguous':
                continue
            prev = [a for a in anchors if a[0] < i]
            nxt = [a for a in anchors if a[0] > i]
            keep = []
            for c in x['tied']:
                if order_between(c[1], prev, nxt):
                    keep.append(c)
            if not keep or len({var_side(c) for c in keep}) != 1:
                continue
            _, r, i0, i1 = keep[0][:4]
            x['rec'], x['how'] = r, 'order'
            x['fortran'] = f"{r['file']}:{r['line']} {r['stmt'][:120]}"
            x['wrf_nodes'] = r['nodes']
            if r.get('no_node'):
                x['verdict'] = 'int' if r.get('int') else 'unknown'
            elif r['mixed'] or r['winner'] is None:
                x['verdict'] = 'mixed'
            else:
                x['want'] = 0 if r['winner'] == i0 else 1
                cw = i1 if cxx_tie(x['fn'], flavor) == 1 else i0
                x['verdict'] = 'ok' if cw == r['winner'] else ('keep' if x['keep'] else 'swap')


def fix(root, recs, dirs, min_score=0.0, flavor=None):
    res = [x for x in compare(root, recs, dirs, flavor=flavor) if x['verdict'] == 'swap' and x['score'] >= min_score]
    by = {}
    for x in res:
        by.setdefault(x['file'], []).append(x)
    n = 0
    for rel, xs in by.items():
        p = os.path.join(root, rel)
        s = open(p).read()
        done = []
        for x in sorted(xs, key=lambda y: y['ae'], reverse=True):
            ae, end, args = x['ae'], x['end'], x['args']
            if any(ae <= a0 < end or a0 <= ae < e0 for a0, e0 in done):
                continue  # nested: the next run takes it
            body = s[ae:end - 1]
            i0 = body.index(args[0]); i1 = body.rindex(args[1])
            s = s[:ae] + body[:i0] + args[1] + body[i0 + len(args[0]):i1] + args[0] + body[i1 + len(args[1]):] + s[end - 1:]
            done.append((ae, end))
            n += 1
        open(p, 'w').write(s)
    print(f'swapped {n} calls')
    return n


def var_results(root, oracles=None, dirs=None):
    """Per C++ call of two variables: the verdict under each oracle that applies and the operand each precision
    needs (fp64: r8 / r8d8, fp32: r4)."""
    res = {}
    for of in (oracles or default_oracles()):
        fl = flavor_of(of)
        for x in compare(root, load_oracle(of), dirs, flavor=fl):
            r = res.setdefault((x['file'], x['ae']), dict(x, fp64=None, fp32=None, verdicts={}))
            r['verdicts'][fl] = (x['verdict'], x['fortran'], x['wrf_nodes'])
            if x['want'] is not None and x['verdict'] in ('ok', 'swap'):
                r['fp32' if fl == 'r4' else 'fp64'] = x['want']
    return res


def var_fix(root, results):
    """Rewrites the C++ calls of two variables so that the operand WRF's builds return on a tie comes out (both
    precisions: operand order; c_m*_r4first(a, b) where the r4 and r8 builds differ)."""
    by = {}
    for x in results:
        by.setdefault(x['file'], []).append(x)
    n = 0
    for rel, xs in by.items():
        path = os.path.join(root, rel)
        s = open(path).read()
        done = []
        for x in sorted(xs, key=lambda y: y['ae'], reverse=True):
            fn, ae, end, args = x['fn'], x['ae'], x['end'], x['args']
            if any(ae <= a0 < end for a0 in done):
                continue  # holds a call rewritten in this pass: the next pass takes it
            w64, w32 = x['fp64'], x['fp32']
            cur64, cur32 = cxx_tie(fn, 'r8'), cxx_tie(fn, 'r4')
            if w64 is None:
                w64 = w32 if fn not in SPLIT else cur64
            if w32 is None:
                w32 = w64 if fn not in SPLIT else cur32
            if w64 is None or (cur64, cur32) == (w64, w32):
                continue
            body = s[ae:end - 1]
            i0 = body.index(args[0]); i1 = body.rindex(args[1])
            fs = x['start']
            if w64 == w32:
                if fn in SPLIT:  # c_m*_r4first -> c_m*: the second operand in both
                    newfn, sw = fn.replace('_r4first', ''), (w64 == 0)
                else:
                    newfn, sw = fn, True
            else:  # c_m*_r4first(a, b): b in FP64, a in FP32
                if fn not in maxlit.SECOND | maxlit.FIRST or 'x86' in fn or fn.startswith(('fm', 'sel_')):
                    print(f'{rel}:{x["line"]}: {fn}: r8 and r4 differ; left for a hand fix'); continue
                newfn = 'c_' + maxlit.kind_of(fn) + '_r4first'
                sw = (w64 == 0)
            a0, a1 = (args[1], args[0]) if sw else (args[0], args[1])
            newbody = body[:i0] + a0 + body[i0 + len(args[0]):i1] + a1 + body[i1 + len(args[1]):]
            head = s[fs:ae]
            if newfn != fn:
                head = newfn + head[len(fn):]
            s = s[:fs] + head + newbody + s[end - 1:]
            done.append(fs)
            n += 1
        open(path, 'w').write(s)
    return n


# ---------------------------------------------------------------------------------------------------------------------
# the C++ calls with a literal operand against the constant-operand oracle (tools/data/varmaxc_<flavor>.json.gz)

LIBM_LIKE = maxlit.LIBM | {'fmax_x86', 'fmin_x86'}  # g++ passes a constant second: glibc returns it on a tie / NaN


def lit_value(a):
    m = re.search(r'(\d+\.\d*(?:[eE][-+]?\d+)?|\.\d+(?:[eE][-+]?\d+)?|\d+[eE][-+]?\d+)', a)
    if not m:
        return None
    v = float(m.group(1))
    return -v if re.match(r'^\(*\s*-', a.replace('\n', ' ')) or re.search(r'\(\s*-\s*' + re.escape(m.group(1)), a) else v


def cxx_lit_tie(fn, li, flavor):
    """The operand (0, 1) a C++ call with its literal at li returns on a tie or a NaN."""
    if fn in LIBM_LIKE:
        return li
    if fn in SPLIT:
        return 0 if flavor == 'r4' else 1
    if fn in maxlit.SECOND:
        return 1
    return 0  # maxlit.FIRST (std::max, fmax_, fmax_x86_k(k, x): k)


IDX = {'ii', 'jj', 'kk', 'll', 'ke', 'kk1', 'kts', 'kte', 'its', 'ite', 'jts', 'jte', 'ims', 'ime', 'jms', 'jme', 'kms',
       'kme', 'ids', 'ide', 'jds', 'jde', 'kds', 'kde', 'iz', 'ix', 'jx', 'kx', 'ks', 'is', 'js', 'iv', 'kp', 'km', 'k1',
       'k2', 'i1', 'j1', 'nk', 'in', 'col', 'domain', 'grid', 'self', 'st', 'loc', 'g', 'w', 'a', 'v', 'p', 's', 'm',
       'nz', 'kz', 'lev', 'idx', 'k0', 'kl', 'lp', 'lm', 'jj1', 'kz1', 'mgs'}  # mgs: NSSL's gathered-point index


def _toks(ids):
    return {t for t in ids if len(t) > 1 and t not in IDX}


def _norm(t):
    t = re.sub(r'(1d|_1d|2d|3d|_col|col|_f|_)$', '', t.lower())
    return t


def _fuzzy(a, b):
    a, b = _norm(a), _norm(b)
    if a == b:
        return True
    if min(len(a), len(b)) >= 3 and (a.startswith(b) or b.startswith(a) or a.endswith(b) or b.endswith(a)):
        return True
    return False


def tok_score(c, u, exact=False):
    """Identifier overlap of a C++ operand and the Fortran arguments, names matched loosely (exch1D / exch,
    tkem_f / ztkem_f); exact: names matched as they are (qcw is not qcw1), the tie-break among loose matches."""
    c, u = _toks(c), _toks(u)
    if not c or not u:
        return 0.0
    same = (lambda a, b: _norm(a) == _norm(b)) if exact else _fuzzy
    mc = sum(1 for x in c if any(same(x, y) for y in u))
    mu = sum(1 for y in u if any(same(x, y) for x in c))
    return (mc + mu) / (len(c) + len(u))


def _arg_toks(arg):
    """Identifiers of a Fortran argument, and qrs(i,k,2) as qrs2 (the ports name the slices)."""
    out = set(w.lower() for w in re.findall(r'[A-Za-z_]\w*', maxlit.NUMLIT.sub(' ', arg))) - FINTR
    for m in re.finditer(r'([A-Za-z_]\w*)\s*\([^()]*?,\s*(\d+)\s*\)', arg):
        out.add((m.group(1) + m.group(2)).lower())
    return out


def same_value(x, v):
    """A Fortran constant and a C++ literal alike: relatively close (a real*4 constant against the C++ double
    literal), so 0, 1e-15 and 1e-25 are three values."""
    return abs(x - v) <= 1e-6 * max(abs(x), abs(v))


def const_match(fn, var, val, pool, affinity=None, ctx=None, line_tag=None):
    """The oracle call a C++ literal call ports: the same kind, the variable operand's identifiers against the Fortran
    arguments the variable side holds, the literal's value against the Fortran constant (a PARAMETER: any value).
    Equal scores are broken by the statement's other identifiers (ctx against the Fortran statement), then by the
    Fortran file the C++ file's other calls port (affinity). Returns (score, rec, ambiguous, how, candidates) or None;
    how is 'ids' or 'value' (no identifier match: every call of the kind and the constant's value in the scheme's
    Fortran agrees)."""
    kind = maxlit.kind_of(fn)
    c = ids_of(var)
    cands, byval = [], []
    for r in pool:
        if r['kind'] != kind or not r['args'] or not r['vset'] or re.match(r'^\s*(write|print)\b', r['stmt'], re.I):
            continue
        cv = [x for x in r.get('cval', []) if x is not None]
        if cv and val is not None and not any(same_value(x, val) for x in cv):
            continue
        if cv:
            byval.append(r)
        u = set()
        for i in r['vset']:
            u |= _arg_toks(r['args'][i])
        sc = tok_score(c, u)
        if sc == 0:
            continue
        cands.append((sc - (0.0 if cv else 0.05), r, tok_score(c, u, True)))
    if not cands:
        if line_tag is not None:
            byval = [r for r in byval if line_tag[0] <= r['line'] <= line_tag[1]]
        if byval and val is not None and val not in (0.0, 1.0) and len({(r['cw'], r['mixed']) for r in byval}) == 1:
            return 0.5, byval[0], False, 'value', [byval[0]]
        return None
    if line_tag is not None:  # the Fortran statement the C++ line names (a port that tags its lines)
        cands = [x for x in cands if line_tag[0] <= x[1]['line'] <= line_tag[1]]
        if not cands:
            return None
    top = max(x[0] for x in cands)
    best = [x for x in cands if abs(x[0] - top) < 1e-9]
    ex = max(x[2] for x in best)  # loose matches alike: the exact names decide (qcw against qcw1)
    best = [x for x in best if abs(x[2] - ex) < 1e-9]
    if ctx and len({(x[1]['cw'], x[1]['mixed']) for x in best}) > 1:
        cs = [((tok_score(ctx, _arg_toks(x[1]['stmt'])), tok_score(ctx, _arg_toks(x[1]['stmt']), True)), x)
              for x in best]
        ct = max(y[0] for y in cs)
        best = [x for y, x in cs if y == ct]
    if affinity and len({(x[1]['cw'], x[1]['mixed']) for x in best}) > 1:
        aff = max(affinity.get(x[1]['file'], 0) for x in best)
        if aff > 0:
            best = [x for x in best if affinity.get(x[1]['file'], 0) == aff]
    if line_tag is not None:
        best.sort(key=lambda x: x[1]['line'])
    tie = {(x[1]['cw'], x[1]['mixed']) for x in best}
    return top, best[0][1], len(tie) > 1, 'line' if line_tag is not None else 'ids', [x[1] for x in best]


# FP64-only code (the FP32 build refuses it: no real*4 reference): the real*4 oracle does not apply
FP64_ONLY = ('phys/mp_gsfcgce/', 'phys/mp_fer/', 'phys/lsm_px/', 'cases/plz_diags.')


def const_compare(root, recs, dirs=None, threshold=0.5, flavor=None, affinity=None):
    if affinity is None:  # the Fortran files each C++ file's unambiguous calls port
        affinity = {}
        for x in const_compare(root, recs, dirs, threshold, flavor, affinity={}):
            if x['verdict'] in ('ok', 'swap', 'mixed') and x['fortran']:
                fa = affinity.setdefault(x['file'], {})
                ff = x['fortran'].split(':')[0]
                fa[ff] = fa.get(ff, 0) + 1
    out, pools = [], {}
    crecs = [r for r in recs if r.get('const')]
    for p, line, fn, args, st, ae, end in maxlit.sites(root, True):
        rel = os.path.relpath(p, root)
        if dirs and not any(rel.startswith(d.rstrip('/') + '/') for d in dirs):
            continue
        l0, l1 = maxlit.is_lit(args[0]), maxlit.is_lit(args[1])
        if l0 == l1:
            continue
        d = os.path.dirname(rel)
        if flavor and not flavor_applies(flavor, d):
            continue
        if flavor == 'r4' and rel.startswith(FP64_ONLY):
            continue
        if d not in pools:
            pools[d] = fortran_pool(crecs, d)
        li = 0 if l0 else 1
        val = lit_value(args[li])
        src = open(p, encoding='utf-8', errors='replace').read()
        ls = src.rfind('\n', 0, st) + 1
        le = src.find('\n', end)
        text = src[ls:le if le >= 0 else len(src)]
        keep = 'varmax: keep' in text or 'varmax: keep' in src[src.rfind('\n', 0, max(ls - 1, 0)) + 1:ls]
        ss = max(src.rfind(';', 0, st), src.rfind('{', 0, st), src.rfind('}', 0, st)) + 1
        se = src.find(';', end)
        ctx = maxlit.cxx_ids(src[ss:se if se >= 0 else len(src)]) - FINTR
        win = line_window(rel, src, st)
        pool = pin_pool(crecs, win) or pools[d]
        m = const_match(fn, args[1 - li], val, pool, affinity.get(rel) if affinity else None, ctx, win) \
            if pool else None
        want = None
        if m is None or m[0] < threshold:
            v, r = 'nomatch', (m[1] if m else None)
        else:
            sc, r, amb, how, _ = m
            if amb:
                v = 'ambiguous'
            elif r['cw'] is None:
                v = 'mixed'
            else:
                want = li if r['cw'] == 'C' else 1 - li
                v = 'ok' if cxx_lit_tie(fn, li, flavor) == want else 'swap'
        if keep and v == 'swap':
            v = 'keep'
        out.append({'file': rel, 'line': line, 'fn': fn, 'args': args, 'li': li, 'zero': val == 0.0, 'keep': keep,
                    'verdict': v, 'want': want, 'start': st, 'ae': ae, 'end': end,
                    'score': round(m[0], 2) if m else 0, 'how': m[3] if m else None,
                    'cands': m[4] if m else [], 'rec': r,
                    'fortran': f"{r['file']}:{r['line']} {r['stmt'][:120]}" if r else '',
                    'cw': r['cw'] if r else None, 'ws': r['ws'] if r else None})
    order_resolve(out, flavor)
    return out


def order_resolve(out, flavor):
    """Ambiguous calls between two matched calls of the same C++ file: the candidates whose Fortran line lies between
    the lines those neighbours port (the ports keep the source order within a routine); resolved when the remaining
    candidates agree ('order'). Neighbours and bounds as in var_order_resolve."""
    byfile = {}
    for x in out:
        byfile.setdefault(x['file'], []).append(x)
    for xs in byfile.values():
        xs.sort(key=lambda y: y['start'])
        anchors = [(i, y['rec']['file'], y['rec']['line']) for i, y in enumerate(xs)
                   if y['verdict'] in ('ok', 'swap', 'mixed') and y['how'] in ('ids', 'line', 'pin') and y['rec']
                   and len({(r['file'], r['line']) for r in y['cands']}) == 1]
        for i, x in enumerate(xs):
            if x['verdict'] != 'ambiguous':
                continue
            prev = [a for a in anchors if a[0] < i]
            nxt = [a for a in anchors if a[0] > i]
            keep = []
            for r in x['cands']:
                if order_between(r, prev, nxt):
                    keep.append(r)
            if not keep or len({(r['cw'], r['mixed']) for r in keep}) != 1:
                continue
            r = keep[0]
            x['rec'], x['how'] = r, 'order'
            x['fortran'] = f"{r['file']}:{r['line']} {r['stmt'][:120]}"
            x['cw'], x['ws'] = r['cw'], r['ws']
            if r['cw'] is None:
                x['verdict'] = 'mixed'
            else:
                x['want'] = x['li'] if r['cw'] == 'C' else 1 - x['li']
                x['verdict'] = 'ok' if cxx_lit_tie(x['fn'], x['li'], flavor) == x['want'] else 'swap'
                if x['keep'] and x['verdict'] == 'swap':
                    x['verdict'] = 'keep'


def const_fix(root, results):
    """Rewrites the C++ calls so that the operand WRF's builds return on a tie comes out: results maps
    (file, ae) -> {'fp64': 0 / 1 / None, 'fp32': 0 / 1 / None, ...} (the operand index each precision needs)."""
    by = {}
    for x in results:
        by.setdefault(x['file'], []).append(x)
    n = 0
    for rel, xs in by.items():
        path = os.path.join(root, rel)
        s = open(path).read()
        done = []
        for x in sorted(xs, key=lambda y: y['ae'], reverse=True):
            fn, ae, end, args = x['fn'], x['ae'], x['end'], x['args']
            if any(ae <= a0 < end for a0 in done):
                continue  # holds a call rewritten in this pass: the next pass takes it
            w64, w32 = x['fp64'], x['fp32']
            if w64 is None:
                w64 = w32
            if w32 is None:
                w32 = w64
            if w64 is None:
                continue
            cur64 = cxx_lit_tie(fn, x['li'], 'r8')
            cur32 = cxx_lit_tie(fn, x['li'], 'r4')
            if (cur64, cur32) == (w64, w32):
                continue
            body = s[ae:end - 1]
            i0 = body.index(args[0]); i1 = body.rindex(args[1])
            fs = x['start']
            if w64 == w32:
                if fn in SPLIT:  # c_m*_r4first -> c_m*: the second operand in both
                    newfn, sw = fn.replace('_r4first', ''), (w64 == 0)
                elif fn in LIBM_LIKE:
                    print(f'{rel}:{x["line"]}: {fn} returns the constant on a tie; left for a hand fix'); continue
                else:
                    newfn, sw = fn, True
            else:  # c_m*_r4first(a, b): b in FP64, a in FP32
                if fn in LIBM_LIKE or fn not in maxlit.SECOND | maxlit.FIRST or 'x86' in fn or fn.startswith('fm'):
                    print(f'{rel}:{x["line"]}: {fn}: r8 and r4 differ; left for a hand fix'); continue
                newfn = 'c_' + maxlit.kind_of(fn) + '_r4first'
                sw = (w64 == 0)
            a0, a1 = (args[1], args[0]) if sw else (args[0], args[1])
            newbody = body[:i0] + a0 + body[i0 + len(args[0]):i1] + a1 + body[i1 + len(args[1]):]
            head = s[fs:ae]
            if newfn != fn:
                head = newfn + head[len(fn):]
            s = s[:fs] + head + newbody + s[end - 1:]
            done.append(fs)
            n += 1
        open(path, 'w').write(s)
    return n


def default_const_oracles():
    if not os.path.isdir(DATA):
        return []
    return sorted(os.path.join(DATA, f) for f in os.listdir(DATA) if f.startswith('varmaxc_') and f.endswith('.json.gz'))


def const_results(root, oracles=None, dirs=None):
    """Per C++ literal call: the verdict under each oracle that applies, and the operand each precision needs."""
    res = {}
    for of in (oracles or default_const_oracles()):
        fl = flavor_of(of)
        for x in const_compare(root, load_oracle(of), dirs, flavor=fl):
            key = (x['file'], x['ae'])
            r = res.setdefault(key, dict(x, fp64=None, fp32=None, verdicts={}))
            r['verdicts'][fl] = (x['verdict'], x['fortran'], x['ws'])
            if x['want'] is not None:
                r['fp32' if fl == 'r4' else 'fp64'] = x['want']
    return res


DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')


def default_oracles():
    """The committed oracles: tools/data/varmax_<flavor>.json.gz (WRF 4.8.0 r4, r8, r8d8 builds)."""
    if not os.path.isdir(DATA):
        return []
    return sorted(os.path.join(DATA, f) for f in os.listdir(DATA) if f.startswith('varmax_') and f.endswith('.json.gz'))


def load_oracle(path):
    if path.endswith('.gz'):
        import gzip
        return json.load(gzip.open(path, 'rt'))['sites']
    return json.load(open(path))['sites']


def const_main(a):
    root = os.path.normpath(a.root)
    res = const_results(root, a.oracle, a.dirs)
    if a.fix:
        total = 0
        while True:  # nested calls: one pass rewrites the innermost
            todo = [x for x in res.values() if any(v[0] == 'swap' for v in x['verdicts'].values())]
            n = const_fix(root, todo)
            total += n
            if n == 0:
                break
            res = const_results(root, a.oracle, a.dirs)
        print(f'rewrote {total} calls')
        return 0
    count, bad = {}, 0
    for (f, _), x in sorted(res.items(), key=lambda kv: (kv[0][0], kv[1]['line'])):
        for fl, (v, fort, ws) in sorted(x['verdicts'].items()):
            k = (os.path.dirname(f), fl, v, 'zero' if x['zero'] else 'nonzero')
            count[k] = count.get(k, 0) + 1
            if v == 'swap':
                bad += 1
            if a.summary or (a.bad and v != 'swap') or (a.verdict and v not in a.verdict):
                continue
            a0, a1 = (' '.join(y.split())[:50] for y in x['args'])
            print(f"{fl}: {f}:{x['line']}: {v}: {x['fn']}({a0}, {a1}) score {x['score']} <= {fort} wins {ws}")
    if a.summary:
        for (d, fl, v, z), n in sorted(count.items()):
            print(f'{fl:5s} {n:5d} {v:9s} {z:7s} {d}')
    return 1 if a.bad and bad else 0


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd')
    o = sub.add_parser('oracle')
    o.add_argument('--wrf-build', required=True)
    o.add_argument('--out', required=True)
    o.add_argument('--work', default=os.path.expanduser('~/cppwrf_scratch/varmax/oracle_work'))
    o.add_argument('--only')
    o.add_argument('--merge', action='store_true', help='keep the other files of an existing --out')
    o.add_argument('-j', '--jobs', type=int, default=2)
    o.add_argument('--reparse', action='store_true', help='parse the dumps an earlier run left in --work (no compiling)')
    g = sub.add_parser('augment', help='add the source calls without a GIMPLE node to an oracle (from its --work)')
    g.add_argument('--work', required=True)
    g.add_argument('--out', required=True)
    k = sub.add_parser('const-oracle', help='the constant-operand oracle from the dumps of an `oracle` run (--work)')
    k.add_argument('--work', required=True)
    k.add_argument('--out', required=True)
    k.add_argument('--wrf-build')
    q = sub.add_parser('const', help='the C++ calls with a literal operand against the constant-operand oracles')
    q.add_argument('--root', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
    q.add_argument('--oracle', action='append', help='default: tools/data/varmaxc_*.json.gz')
    q.add_argument('--bad', action='store_true', help='list the swaps only; exit 1 if any')
    q.add_argument('--summary', action='store_true')
    q.add_argument('--verdict', action='append')
    q.add_argument('--dirs', nargs='*')
    q.add_argument('--fix', action='store_true', help='rewrite the swaps (operand order, c_m*_r4first)')
    c = sub.add_parser('check')
    c.add_argument('--root', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
    c.add_argument('--oracle', action='append', help='default: tools/data/varmax_*.json.gz')
    c.add_argument('--bad', action='store_true')
    c.add_argument('--summary', action='store_true')
    c.add_argument('--verdict', action='append')
    c.add_argument('--dirs', nargs='*')
    c.add_argument('--fix', action='store_true')
    c.add_argument('--min-score', type=float, default=0.0, help='--fix: only the sites matched at least this well')
    a = ap.parse_args()
    if a.cmd == 'oracle':
        sys.exit(oracle(a))
    if a.cmd == 'const':
        sys.exit(const_main(a))
    if a.cmd == 'const-oracle':
        sys.exit(const_oracle(a))
    if a.cmd == 'augment':
        d = json.load(open(a.out))
        recs = [r for r in d['sites'] if not r.get('no_node')]
        files = sorted({r['file'] for r in recs} | {os.path.relpath(os.path.join(dp, f), a.work)[:-4] + ext
                        for dp, _, fs in os.walk(a.work) for f in fs if f.endswith('.f90') and not f.endswith('.tmp.f90')
                        for ext in ['.F'] if os.path.exists(os.path.join(dp, f[:-4] + '.F'))}
                       | {os.path.relpath(os.path.join(dp, f), a.work)[:-4] + '.F90'
                          for dp, _, fs in os.walk(a.work) for f in fs if f.endswith('.f90')
                          and os.path.exists(os.path.join(dp, f[:-4] + '.F90'))})
        add = []
        for rel in files:
            f90 = os.path.join(a.work, os.path.splitext(rel)[0] + '.f90')
            if os.path.exists(f90):
                add += source_calls(f90, rel, recs)
        d['sites'] = sorted(recs + add, key=lambda r: (r['file'], r['line'], r['kind']))
        json.dump(d, open(a.out, 'w'), indent=0)
        print(f'augment: {len(add)} source calls without a node')
        return
    if a.cmd != 'check':
        ap.print_help(); sys.exit(2)
    root = os.path.normpath(a.root)
    if a.fix:
        total, known, seen = 0, {}, set()
        while True:  # nested calls: one pass rewrites the innermost
            res = var_results(root, a.oracle, a.dirs)
            todo = []
            for x in res.values():
                # the operand each precision needs, kept across passes by its text: a call one oracle leaves
                # ambiguous in one operand order (the neighbours' Fortran lines) may be decided in the other
                key = (x['file'], x['line'], frozenset(' '.join(y.split()) for y in x['args']))
                k = known.setdefault(key, {})
                for p in ('fp64', 'fp32'):
                    if x[p] is not None:
                        k[p] = ' '.join(x['args'][x[p]].split())
                    elif p in k:
                        x[p] = [' '.join(y.split()) for y in x['args']].index(k[p])
                if any(v[0] == 'swap' for v in x['verdicts'].values()):
                    todo.append(x)
            state = frozenset((x['file'], x['ae'], x['fn']) for x in todo)
            if state in seen:
                print('rewrites repeat; left:', ', '.join(f"{x['file']}:{x['line']}" for x in todo))
                break
            seen.add(state)
            n = var_fix(root, todo)
            total += n
            if n == 0:
                break
        print(f'rewrote {total} calls')
        return
    allbad = 0
    for of in (a.oracle or default_oracles()):
        recs = load_oracle(of)
        tag = os.path.basename(of)
        res = compare(root, recs, a.dirs, flavor=flavor_of(of))
        count = {}
        for x in res:
            count[(os.path.dirname(x['file']), x['verdict'])] = count.get((os.path.dirname(x['file']), x['verdict']), 0) + 1
            if x['verdict'] == 'swap':
                allbad += 1
            if a.summary or (a.bad and x['verdict'] != 'swap') or (a.verdict and x['verdict'] not in a.verdict):
                continue
            a0, a1 = (' '.join(y.split())[:50] for y in x['args'])
            print(f"{tag}: {x['file']}:{x['line']}: {x['verdict']}: {x['fn']}({a0}, {a1}) score {x['score']} <= "
                  f"{x['fortran']} nodes {x['wrf_nodes']}")
        if a.summary:
            for (d, v), n in sorted(count.items()):
                print(f'{tag}: {n:5d} {v:8s} {d}')
    if a.bad and allbad:
        sys.exit(1)


if __name__ == '__main__':
    main()
