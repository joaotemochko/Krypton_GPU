#!/usr/bin/env python3
"""
Resume arquivos SAIF do Verilator (tb/gpu com KR_SAIF) em uma atividade média por sinal.

  syn/saif.py saida.json janela1.saif [janela2.saif ...]

Os núcleos (g_sm[0..]) são somados numa única instância média. Cada bit guarda
[fração do tempo em 1, transições por ciclo]; o período do SAIF é de 10 unidades por ciclo.
"""
import json, re, sys
from concurrent.futures import ProcessPoolExecutor

LINE = re.compile(r'\s*\((\S+) \(T0 (\d+)\) \(T1 (\d+)\).*\(TC (\d+)\)\)')

def parse(path):
    scope, sig, dur, stack = '', {}, 1, []
    for l in open(path):
        s = l.lstrip()
        if s.startswith('(INSTANCE'):
            stack.append(s.split()[1].strip()); scope = re.sub(r'g_sm\[\d+\]', 'g_sm', '/'.join(stack[2:]))
        elif s.startswith('(NET'): stack.append(None)
        elif s.startswith('(DURATION'): dur = int(s.split()[1].rstrip(')\n'))
        elif s.startswith(')'):
            if stack: stack.pop()
        elif 'unnamedblk' not in scope:
            m = LINE.match(l)
            if m:
                e = sig.setdefault(scope + '/' + m.group(1).replace('\\', ''), [0.0, 0.0, 0])
                e[0] += int(m.group(3)) / dur; e[1] += int(m.group(4)) * 10 / dur; e[2] += 1
    return sig

if __name__ == '__main__':
    tot = {}
    with ProcessPoolExecutor(4) as ex:
        for s in ex.map(parse, sys.argv[2:]):
            for k, v in s.items():
                e = tot.setdefault(k, [0.0, 0.0, 0])
                for i in range(3): e[i] += v[i]
    json.dump({k: [round(a / n, 5), round(b / n, 5)] for k, (a, b, n) in tot.items()}, open(sys.argv[1], 'w'))
    print('%d sinais, %d janelas' % (len(tot), len(sys.argv) - 2))
