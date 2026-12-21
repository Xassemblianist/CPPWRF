#!/usr/bin/env python3
# mmcount.py FILE.sass: every float min/max SASS instruction (FMNMX[.NAN], DSETP.MIN/MAX[.x], DMNMX) by full opcode and operand kind
import re, sys, collections
c = collections.Counter(); ex = {}
for line in open(sys.argv[1], errors='replace'):
    m = re.search(r'\b(DSETP\.(?:MIN|MAX)(?:\.\w+)*|DMNMX(?:\.\w+)*|FMNMX(?:\.\w+)*)\s+(.*?);', line)
    if not m: continue
    op, args = m.group(1), [a.strip() for a in m.group(2).split(',')]
    ab = args[2:4] if op.startswith('DSETP') else args[1:3]
    def k(a):
        a = a.lstrip('-|').rstrip('|').replace('.reuse', '')
        if a in ('RZ', '0', '+0', '0x0') or re.fullmatch(r'0(\.0+)?', a): return 'zero'
        if re.fullmatch(r'[0-9.e+\-]+|0x[0-9a-f]+|(INF|QNAN|\+INF)', a) or a.startswith('c['): return 'const'
        return 'reg'
    cls = op + ' ' + '+'.join(sorted(k(a) for a in ab))
    c[cls] += 1; ex.setdefault(cls, line.strip()[:110])
tot = sum(c.values()); print(f"TOTAL {tot}")
for k_, v in sorted(c.items()): print(f"{v:6d} {k_}   e.g. {ex[k_]}")
