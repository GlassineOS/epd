#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright GlassineOS contributors
# A minimal preprocessor for the GLSL sources epd-gpu-variants-test writes: evaluates #if / #elif / #else /
# #endif (integers, ! && || &) and the integer #defines, drops what is inactive, blank lines and the
# lead-store row's NL (11 layers) -> 8, and prints the rest. The text of a program with a knob set's
# defines is what its compiler sees, up to comments and white space.
#   glsl-pp.py SOURCES KIDLE DIRECT [NAME=INT ...]
import sys,re
# mini GLSL preprocessor: #if/#elif/#else/#endif with ints, ||, &&, !, &; object-like #define of ints kept as defines, others passed through
def run(text, defs):
    out=[]; st=[]  # stack of (active, taken, parentactive)
    def ev(e):
        e=re.sub(r'\b([A-Za-z_]\w*)\b', lambda m: str(defs[m.group(1)]) if m.group(1) in defs else m.group(0), e)
        e=e.replace('&&',' and ').replace('||',' or ').replace('!',' not ')
        e=re.sub(r'(\d+) +& +(\d+)', r'(\1 & \2)', e)
        return bool(eval(e))
    for ln in text.split('\n'):
        t=ln.strip()
        m=re.match(r'#\s*(if|elif|else|endif|define)\b\s*(.*)',t)
        act=all(s[0] for s in st)
        if m:
            k,a=m.groups()
            if k=='if':
                par=act; v=ev(a) if par else False
                st.append([par and v, par and v, par]); continue
            if k=='elif':
                s=st[-1]
                if s[1]: s[0]=False
                else:
                    v=ev(a) if s[2] else False; s[0]=s[2] and v; s[1]=s[0]
                continue
            if k=='else':
                s=st[-1]; s[0]=s[2] and not s[1]; s[1]=True; continue
            if k=='endif': st.pop(); continue
            if k=='define' and act:
                mm=re.match(r'(\w+)\s+(-?\d+)$',a)
                if mm: defs[mm.group(1)]=int(mm.group(2))
                continue
        elif act and t: out.append(ln.rstrip())
    return '\n'.join(out)
txt=open(sys.argv[1]).read()
defs={'KIDLE':int(sys.argv[2]),'DIRECT':int(sys.argv[3])}
for kv in sys.argv[4:]:
    k,v=kv.split('='); defs[k]=int(v)
parts=txt.split('@@@ ')[1:]
for p in parts:
    name,body=p.split('\n',1)
    print('@@@',name); print(run(body,dict(defs)).replace('NL * LH','8 * LH'))
