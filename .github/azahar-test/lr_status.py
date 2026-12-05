#!/usr/bin/env python3
"""Test-only: make the dynarec libretro core write whether the dynarec is
really running to sdmc:/retroarch/e2e/dynarec.txt.

usage: lr_status.py SOURCE_DIR
"""
import sys

p = sys.argv[1] + '/src/platform/libretro/libretro.c'
s = open(p).read()
call = '\tctrJitAttach(core->cpu, enabled);\n'
assert s.count(call) == 1
s = s.replace(call, call + '''\t{
\t\tFILE* f = fopen("sdmc:/retroarch/e2e/dynarec.txt", "a");
\t\tif (f) {
\t\t\tstruct ARMCore* cpu = core->cpu;
\t\t\tfprintf(f, "option %s running %s status %s\\n", enabled ? "enabled" : "disabled",
\t\t\t        (cpu->jit && ARMJitIsEnabled(cpu)) ? "yes" : "no", ctrJitStatus());
\t\t\tfclose(f);
\t\t}
\t}
''')
if '#include <mgba/internal/arm/arm.h>' not in s:
    s = s.replace('#include <mgba/internal/arm/jit.h>', '#include <mgba/internal/arm/arm.h>\n#include <mgba/internal/arm/jit.h>\n#include <stdio.h>', 1)
open(p, 'w').write(s)
print('status hook added')
