#!/usr/bin/env python3
"""
Síntese e estimativa de consumo da Krypton (Nangate45 aberto, 1,1 V, 25 C, canto típico).

  syn/flow.py synth  [NC=4 NW=8 NT=16] [--clk 1.6]    sv2v + Yosys, um processo por módulo
  syn/flow.py timing                                  OpenSTA: caminhos críticos por bloco
  syn/flow.py power atividade.json [CLK=3.3]          OpenSTA com a atividade medida (syn/saif.py)

Cada módulo único é mapeado separadamente (hierarquia mantida), com clock gating automático.
As memórias (krypton_ram.sv) entram como macros: área, tempo e energia vêm de sram_model().
Os números são pós-síntese: sem posicionamento, com modelo de carga de fios da biblioteca.
"""
import os, re, sys, json, math, hashlib, time, subprocess
from concurrent.futures import ThreadPoolExecutor, as_completed

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HOME = os.path.expanduser('~')
PDK  = os.environ.get('NANGATE45', HOME + '/eda/pdk/nangate45')
LIB  = PDK + '/lib/NangateOpenCellLibrary_typical.lib'
SV2V = os.environ.get('SV2V', HOME + '/eda/sv2v/sv2v-Linux/sv2v')
STA  = os.environ.get('STA', 'sta')
OUT  = os.environ.get('SYN_OUT', ROOT + '/build/syn')
JOBS = int(os.environ.get('SYN_JOBS', '10'))

def sh(cmd, log=None, **k):
    r = subprocess.run(cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, **k)
    if log: open(log, 'w').write(r.stdout)
    return r.returncode, r.stdout

# ---------------------------------------------------------------- memórias
def sram_model(depth, width, kind, nr=1):
    """45 nm. Energia: 10 pJ por leitura de 64 bits em 8 KB (Horowitz, ISSCC 2014), ~sqrt(capacidade)
    por bit. Área: célula 6T de 0,37 um2 (1R1W: x2; 3R1W: 3 cópias 1R1W) com 50 % de eficiência,
    a mesma ordem das macros fakeram45. Fuga: 15 uW por KB. Arrays pequenos ('rfw', de latches):
    3 um2/bit com uma leitura, mais 1 um2/bit por leitura extra."""
    bits  = depth * width
    kb    = bits / 8192
    ebit  = 10.0 / 64 * math.sqrt(max(kb, 0.25) / 8)            # pJ/bit
    if kind == 'rfw':
        return dict(area=bits * (2.0 + nr), e_rd=ebit * width, e_wr=ebit * width, leak_uw=30 * kb,
                    t_cq=0.12 + 0.05 * math.log2(max(depth, 2)), t_su=0.05)
    ports = {'ram': 1, 'rf': 3}[kind]
    return dict(area=bits * 0.37 * 2 / 0.5 * ports, e_rd=ebit * width, e_wr=ebit * width * ports,
                leak_uw=15 * kb * ports, t_cq=0.25 + 0.05 * math.log2(max(depth, 2)), t_su=0.08)

def ram_name(mod, p):
    if mod == 'krypton_rf_1w': return 'KRW_%dx%dx%dx%d' % (p['DEPTH'], p['W'], p['WE_W'], p['NR'])
    return ('KRF_%dx%d' % (p['DEPTH'], p['W'])) if 'rf' in mod else 'KRAM_%dx%dx%d' % (p['DEPTH'], p['W'], p['WE_W'])

def ram_ports(name):
    d, w, *we = [int(x) for x in name.split('_')[1].split('x')]
    aw = max(1, math.ceil(math.log2(d)))
    if name.startswith('KRW'):
        return d, w, 'rfw', [('we', w // we[0]), ('wa', aw), ('wd', w), ('ra', we[1] * aw)], [('rd', we[1] * w)]
    if name.startswith('KRF'):
        return d, w, 'rf', [('we', 1), ('wa', aw), ('wd', w), ('re', 3), ('ra0', aw), ('ra1', aw), ('ra2', aw)], [('rd0', w), ('rd1', w), ('rd2', w)]
    return d, w, 'ram', [('re', 1), ('ra', aw), ('we', w // we[0]), ('wa', aw), ('wd', w)], [('rd', w)]

def write_ram_lib(names, path):
    o = ['library (kram) { delay_model : table_lookup; time_unit : "1ns"; voltage_unit : "1V"; current_unit : "1mA";',
         ' pulling_resistance_unit : "1kohm"; leakage_power_unit : "1nW"; capacitive_load_unit (1,ff); nom_voltage : 1.1;',
         ' nom_temperature : 25; nom_process : 1; default_max_transition : 0.5;',
         ' slew_lower_threshold_pct_rise : 30; slew_lower_threshold_pct_fall : 30; slew_upper_threshold_pct_rise : 70; slew_upper_threshold_pct_fall : 70;',
         ' input_threshold_pct_rise : 50; input_threshold_pct_fall : 50; output_threshold_pct_rise : 50; output_threshold_pct_fall : 50;',
         ' operating_conditions (typical) { process : 1; voltage : 1.1; temperature : 25; } default_operating_conditions : typical;']
    for n in sorted(names):
        d, w, kind, ins, outs = ram_ports(n)
        m = sram_model(d, w, kind, int(n.split('x')[-1]) if kind == 'rfw' else 1)
        for k in sorted({b for _, b in ins + outs if b > 1}):
            t = ' type (b%d_%s) { base_type : array; data_type : bit; bit_width : %d; bit_from : %d; bit_to : 0; }' % (k, n, k, k - 1)
            o.append(t)
        o.append(' cell (%s) { area : %.1f; cell_leakage_power : %.1f; is_macro_cell : true;' % (n, m['area'], m['leak_uw'] * 1000))
        o.append('  pin (clk) { direction : input; clock : true; capacitance : 20; }')
        def bus(p, b, body):
            if b == 1: o.append('  pin (%s) { %s }' % (p, body))
            else: o.append('  bus (%s) { bus_type : b%d_%s; %s }' % (p, b, n, body))
        su = ' '.join('timing () { related_pin : "clk"; timing_type : %s; rise_constraint (scalar) { values ("%.3f"); } fall_constraint (scalar) { values ("%.3f"); } }' % (t, v, v)
                      for t, v in (('setup_rising', m['t_su']), ('hold_rising', 0.0)))
        for p, b in ins:
            bus(p, b, 'direction : input; capacitance : 2; ' + ('' if p[:2] in ('ra', 're') and kind != 'ram' else su))
        for p, b in outs:
            rel, ty = (('ra' + p[2:], 'combinational') if kind != 'ram' else ('clk', 'rising_edge'))
            arcs = 'timing () { related_pin : "%s"; timing_type : %s; %s cell_rise (scalar) { values ("%.3f"); } cell_fall (scalar) { values ("%.3f"); } rise_transition (scalar) { values ("0.03"); } fall_transition (scalar) { values ("0.03"); } }'
            t = m['t_cq']
            if kind != 'ram':
                n_ra = dict(ins)['ra' + p[2:]]
                rel = ' '.join('ra%s[%d]' % (p[2:], i) for i in range(n_ra)) if n_ra > 1 else 'ra' + p[2:]
                if kind == 'rf': rel += ' re[%s]' % p[2:]
            bus(p, b, 'direction : output; max_capacitance : 200; ' + arcs % (rel, ty, 'timing_sense : non_unate;' if kind != 'ram' else '', t, t))
        o.append(' }')
    o.append('}')
    open(path, 'w').write('\n'.join(o))
def ram_aw(d): return max(1, math.ceil(math.log2(d)))

# ---------------------------------------------------------------- síntese
# Módulos mapeados: parâmetros e filhos que ficam como caixa-preta (os outros são achatados).
def plan(NC, NW, NT, NB=4):
    core = dict(NW=NW, NT=NT)
    return {
        'krypton_fma_pipe': {}, 'krypton_fpu_lane': {}, 'krypton_int_lane': {}, 'krypton_fdivsqrt': dict(NT=NT),
        'krypton_icache': dict(META_W=max(1, (NW - 1).bit_length()) + NT + 32),
        'krypton_lsu': core, 'krypton_core': dict(NC=NC, **core), 'krypton_tmu': core,
        'krypton_raster': {}, 'krypton_tile_tags': {}, 'krypton_pixel': core, 'krypton_mem_arb': dict(N=4),
        'krypton_sm': dict(NC=NC, **core), 'krypton_l2_bank': dict(NB=NB),
        'krypton_l2': dict(NP=NC + 2, NB=NB), 'krypton_gfx': dict(NC=NC), 'krypton_cp': dict(NC=NC, **core),
        'krypton_axi_mem': {}, 'krypton_gmmu': {}, 'krypton_regs': dict(NC=NC, **core),
    }
ABC  = '+strash;ifraig;scorr;strash;&get,-n;&dch,-f;&nf,{D};&put;buffer,-c,-N,16;topo;upsize,{D};dnsize,{D}'
RAMS = ('krypton_rf_3r1w', 'krypton_ram_1r1w', 'krypton_rf_1w')
FLAT = ['krypton_i2f', 'krypton_delay']          # pequenos: achatados no pai

def frontend():
    os.makedirs(OUT + '/v', exist_ok=True)
    files = [f for f in open(ROOT + '/hw/files.f').read().split() if 'krypton_ram' not in f]
    rc, o = sh(f'cd {ROOT} && {SV2V} -DSYNTHESIS -w {OUT}/v {" ".join(files)}')
    if rc: sys.exit(o)

def children(mod):
    t = open(f'{OUT}/v/{mod}.v').read()
    return sorted({c for c in re.findall(r'^\s*(krypton_\w+)\s*(?:#\(|\w+\s*\()', t, re.M) if c != mod and '_pkg_' not in c})

def synth_mod(mod, params, clk):
    kids  = children(mod)
    boxes = [c for c in kids if c not in FLAT and c not in RAMS]
    flat  = [c for c in kids if c in FLAT]
    d = int(clk * 1000 * 0.75)                   # o resto do período é registrador + fio
    # parâmetros trocados no texto: -chparam renomeia o módulo e o rename de volta falha no Yosys
    src = open(f'{OUT}/v/{mod}.v').read()
    for k, v in params.items():
        src, n = re.subn(r'(parameter signed \[31:0\] %s = )-?\d+' % k, r'\g<1>%d' % v, src, count=1)
        assert n == 1, (mod, k)
    open(f'{OUT}/{mod}.src.v', 'w').write(src)
    t0 = time.time()
    s = 'read_verilog -sv %s/syn/ram_bb.sv\n' % ROOT
    for c in boxes: s += f'read_verilog -sv -lib {OUT}/v/{c}.v\n'
    for c in flat: s += f'read_verilog -sv {OUT}/v/{c}.v\n'
    s += f'read_verilog -sv {OUT}/{mod}.src.v\n'
    s += f"""hierarchy -check -top {mod}
synth -top {mod} -flatten -booth -noabc -run begin:check
clockgate -liberty {LIB} -min_net_size 6 -dont_use CLKGATETST_*
dfflibmap -liberty {LIB}
write_rtlil {OUT}/{mod}.gen.il
"""
    # o script padrão do ABC (dc2) desfaz os somadores rápidos em cadeias de carry
    s2 = f"""read_rtlil {OUT}/{mod}.gen.il
abc -liberty {LIB} -D {d} -constr {ROOT}/syn/abc.constr -script {ABC}
opt_clean -purge
hilomap -hicell LOGIC1_X1 Z -locell LOGIC0_X1 Z
rename -wire
tee -q -o {OUT}/{mod}.stat stat -liberty {LIB} -json
write_verilog -noattr -nohex -nodec {OUT}/{mod}.raw.v
"""
    open(f'{OUT}/{mod}.ys', 'w').write(s); open(f'{OUT}/{mod}.map.ys', 'w').write(s2)
    # só refaz o que mudou, em duas etapas (lógica genérica; mapeamento)
    key = ''.join([src] + [open(f'{OUT}/v/{c}.v').read() for c in flat])
    for ys, tag in ((s, ''), (s2, '.map')):
        key = hashlib.sha1((key + ys).encode()).hexdigest()
        kf  = f'{OUT}/{mod}{tag}.key'
        if not (os.path.exists(kf) and open(kf).read() == key):
            rc, o = sh(f'ulimit -v 7000000; yosys -q -s {OUT}/{mod}{tag}.ys', f'{OUT}/{mod}{tag}.log')
            if rc: return mod, None, o[-600:]
            open(kf, 'w').write(key)
    # instâncias de memória -> macros com nome próprio; filhos perdem os parâmetros
    t, rams = open(f'{OUT}/{mod}.raw.v').read(), {}
    def fix(m):
        name, par = m.group(1), {k: int(v, 2) for k, v in re.findall(r"\.(\w+)\(32'sb([01]+)\)", m.group(2))}
        if name in RAMS:
            par = {**(dict(DEPTH=8, W=32, WE_W=32, NR=1) if name == 'krypton_rf_1w' else dict(DEPTH=256 if 'rf' in name else 64, W=32 if 'rf' in name else 512, WE_W=8)), **par}
            name = ram_name(name, par); rams[name] = rams.get(name, 0) + 1
        return name + ' '
    t = re.sub(r"(krypton_\w+) #\((.*?)\n?\s*\) (?=\\?[\w$])", fix, t, flags=re.S)
    open(f'{OUT}/{mod}.v', 'w').write(t.replace('wire signed ', 'wire '))
    st = json.loads(re.search(r'\{.*\}', open(f'{OUT}/{mod}.stat').read(), re.S).group(0))['design']
    kids_n = {c: n for c, n in st['num_cells_by_type'].items() if c.startswith('krypton_') and c not in RAMS}
    ff = sum(n for c, n in st['num_cells_by_type'].items() if c.startswith('DFF'))
    lat = sum(n for c, n in st['num_cells_by_type'].items() if re.match(r'DL[HL]|TLAT|\$_DLATCH', c))
    icg = sum(n for c, n in st['num_cells_by_type'].items() if c.startswith('CLKGATE'))
    return mod, dict(area=st['area'], cells=st['num_cells'], ff=ff, icg=icg, latches=lat, secs=round(time.time() - t0), rams=rams, kids=kids_n), ''

def synth(mods, clk, only=None):
    frontend()
    res = {}
    if only and os.path.exists(OUT + '/synth.json'): res = json.load(open(OUT + '/synth.json'))
    todo = {m: p for m, p in mods.items() if not only or m in only}
    # os maiores primeiro: o último a terminar define o tempo total
    order = sorted(todo, key=lambda m: -os.path.getsize(f'{OUT}/v/{m}.v'))
    with ThreadPoolExecutor(JOBS) as ex:
        for mod, r, err in (f.result() for f in as_completed([ex.submit(synth_mod, m, todo[m], clk) for m in order])):
            if r is None: print('*** %s: %s' % (mod, err), flush=True); res.pop(mod, None); continue
            res[mod] = r
            print('%-18s %9.0f um2 %8d células %7d FFs %4d ICGs %4d s %s%s' % (mod, r['area'], r['cells'], r['ff'], r['icg'], r['secs'], r['rams'] or '', ' *** %d LATCHES' % r['latches'] if r['latches'] else ''), flush=True)
    json.dump(res, open(OUT + '/synth.json', 'w'), indent=1)
    write_ram_lib({n for r in res.values() for n in r['rams']}, OUT + '/kram.lib')
    return res

# ---------------------------------------------------------------- timing
def sta_head(top, clk):
    need, st = [], [top]                         # só os módulos alcançáveis
    syn = json.load(open(OUT + '/synth.json'))
    while st:
        m = st.pop()
        if m in need or m not in syn: continue
        need.append(m); st += list(syn[m]['kids'])
    return f"""read_liberty {LIB}
read_liberty {OUT}/kram.lib
""" + ''.join(f'read_verilog {OUT}/{m}.v\n' for m in need) + f"""link_design {top}
create_clock -name clk -period {clk} [get_ports clk]
set_clock_uncertainty 0.05 [get_clocks clk]
set_false_path -from [get_ports rst_n]
set in [remove_from_collection [all_inputs] [get_ports {{clk rst_n}}]]
"""

def ff_names(top):
    """instância do flip-flop -> rede da saída Q, com o caminho hierárquico"""
    syn, out = json.load(open(OUT + '/synth.json')), {}
    def walk(m, pre):
        t = open(f'{OUT}/{m}.v').read()
        for inst, q in re.findall(r'^  DFF\w+ (\S+) \(.*?\.Q\(\s*(.*?)\s*\)', t, re.M | re.S):
            out[pre + inst] = pre + q.lstrip('\\').replace(' ', '')
        for k in syn[m]['kids']:
            for inst in re.findall(r'^  %s (\S+)' % k, t, re.M): walk(k, pre + inst.lstrip('\\') + '/')
    walk(top, '')
    return out

def timing(clk, tops):
    def one(t):
        tcl = sta_head(t, clk).replace('set in [remove', '#') + f"""
puts "WNS [worst_slack -max]"
report_checks -path_delay max -from [all_registers -clock_pins] -to [all_registers -data_pins] -group_path_count 400 -unique_paths_to_endpoint -format end
report_checks -path_delay max -from [all_registers -clock_pins] -to [all_registers -data_pins] -group_path_count 3 -fields {{fanout}} -digits 3
exit
"""
        open(f'{OUT}/sta_{t}.tcl', 'w').write(tcl)
        rc, o = sh(f'{STA} -no_splash -exit {OUT}/sta_{t}.tcl', f'{OUT}/sta_{t}.rpt')
        # agrupa as terminações por registrador (rede ligada à saída Q; sem índices)
        ends, q = {}, ff_names(t)
        for inst, sl in re.findall(r'^(\S+)/\S+ \(\S+\)\s.*?(-?[\d.]+)(?: \(VIOLATED\))?$', o, re.M):
            n = re.sub(r'\[.*', '', q.get(inst, inst)); ends[n] = min(ends.get(n, 9), float(sl))
        froms = {}
        for sp in re.findall(r'^Startpoint: (\S+)', o, re.M): froms[re.sub(r'\[.*', '', q.get(sp, sp))] = 1
        err = re.findall(r'^Error.*', o, re.M)
        w = re.search(r'WNS (-?[\d.eE+-]+)', o)
        return t, (float(w.group(1)) if w else None), sorted(ends.items(), key=lambda x: x[1])[:12], err, list(froms)
    with ThreadPoolExecutor(4) as ex:
        for f in as_completed([ex.submit(one, t) for t in tops]):
            t, w, ends, err, fr = f.result()
            if w is None or err: print('***', t, err[:3]); continue
            print('%-18s folga %+.2f ns -> %.0f MHz   de %s; piores: %s' % (t, w, 1000 / (clk - w), ' '.join(fr), ', '.join('%s %.2f' % e for e in ends)), flush=True)

# ---------------------------------------------------------------- consumo
# bloco -> (escopo no RTL, número de cópias na GPU)
def blocks(NC):
    return {'krypton_core': ('g_sm/u_sm/u_core', NC), 'krypton_tmu': ('g_sm/u_sm/u_tmu', NC),
            'krypton_pixel': ('g_sm/u_sm/u_pix', NC), 'krypton_mem_arb': ('g_sm/u_sm/u_arb', NC),
            'krypton_l2': ('u_l2', 1), 'krypton_gfx': ('u_gfx', 1), 'krypton_cp': ('u_cp', 1),
            'krypton_axi_mem': ('u_mc', 1), 'krypton_gmmu': ('u_gmmu', 1), 'krypton_regs': ('u_regs', 1)}

class Activity:
    """atividade medida, consultada por rede do netlist (os arrays do RTL viram índices lineares)"""
    def __init__(self, path):
        self.g = {}
        for k, v in json.load(open(path)).items():
            m = re.match(r'(.*/)?([^/\[]+)((?:\[\d+\])*)$', k)
            if not m: continue
            ix = tuple(int(x) for x in re.findall(r'\d+', m.group(3)))
            self.g.setdefault((m.group(1) or '') + m.group(2), {})[ix] = v
        self.dim, self.lin = {}, {}
    def get(self, base, ix):
        t = self.g.get(base)
        if t is None: return None
        if base not in self.dim:
            n = max(len(i) for i in t); d = [1 + max((i[k] for i in t if len(i) == n), default=0) for k in range(n)]
            lin = {}
            for i, v in t.items():
                if len(i) != n: continue
                x = 0
                for k in range(n): x = x * d[k] + i[k]
                lin[x] = v
            self.dim[base], self.lin[base] = d, lin
        d, lin = self.dim[base], self.lin[base]
        if len(ix) < 2: return lin.get(ix[0] if ix else 0)
        w = 1                                    # rede [i][bit]: largura da palavra = dimensões finais que contêm o bit
        for k in reversed(d):
            w *= k
            if ix[1] < w and math.prod(d) // w > ix[0]: break
        return lin.get(ix[0] * w + ix[1])

def net_key(scope, path):
    """'g_x[0].u_y/_/sinal[3] [2]' -> (escopo/sinal, índices)"""
    path = path.replace(' ', '').replace('\\', '')
    m = re.match(r'(.*?)((?:\[\d+\])*)$', path)
    return scope + '/' + m.group(1).replace('.', '/'), tuple(int(x) for x in re.findall(r'\d+', m.group(2)))

def power(clk, NC, act_file):
    A, syn = Activity(act_file), json.load(open(OUT + '/synth.json'))
    # suposição: pino CK (0,95 fF) + 2 fF de fio a 1,1 V, e outro tanto nos buffers da árvore
    CK_FJ, rows = 2 * 2.95 * 1.21, {}
    def one(top, scope):
        pins, rams, ffck, n_ff, hit = {}, [], {}, 0, 0
        def put(pin, v):
            if v is not None: pins.setdefault((round(v[1], 3), round(v[0], 2)), []).append(pin)
        def walk(m, pre):
            nonlocal n_ff, hit
            t = open(f'{OUT}/{m}.v').read()
            for inst, body in re.findall(r'^  DFF\w+ (\S+) \((.*?)\);', t, re.M | re.S):
                n_ff += 1
                q  = re.search(r'\.Q\(\s*(.*?)\s*\)', body)
                ck = re.search(r'\.CK\(\s*(.*?)\s*\)', body).group(1)
                ffck[pre + ck] = ffck.get(pre + ck, 0) + 1
                if q:
                    v = A.get(*net_key(scope, pre + q.group(1)))
                    hit += v is not None; put(pre + inst + '/Q', v)
            for name, inst, body in re.findall(r'^  (K(?:RAM|RF|RW)_\w+) (\S+) *\((.*?)\n  \);', t, re.M | re.S):
                p = pre + inst.lstrip('\\')
                rams.append((name, p))
                for o, w in ram_ports(name)[4]:
                    for b in range(w): put(f'{p}/{o}[{b}]' if w > 1 else f'{p}/{o}', A.get(scope + '/' + p.replace('.', '/') + '/' + o, (b,)))
            for k in syn[m]['kids']:
                for inst in re.findall(r'^  %s (\S+)' % k, t, re.M): walk(k, pre + inst.lstrip('\\') + '/')
            return t
        t = walk(top, '')
        # entradas do bloco
        ports = {}
        for r, n in re.findall(r'^  input (?:\[(\d+):0\] )?(\S+?);', t, re.M):
            if n in ('clk', 'rst_n'): continue
            for b in range(int(r) + 1 if r else 1):
                v = A.get(scope + '/' + n, (b,))
                if v: ports.setdefault((round(v[1], 3), round(v[0], 2)), []).append(f'{n}[{b}]' if r else n)
        tcl = [sta_head(top, clk).replace('set in [remove', '#'), 'set_power_activity -input -activity 0 -duty 0']
        for opt, g in (('-input_ports', ports), ('-pins', pins)):
            for (a, d), l in g.items():
                for i in range(0, len(l), 500): tcl.append('set_power_activity %s {%s} -activity %g -duty %g' % (opt, ' '.join(l[i:i+500]), a, d))
        tcl += ['report_power -digits 8', 'set act [open %s/pwr_%s.icg w]' % (OUT, top),
                'foreach c [get_cells -hierarchical -filter "ref_name=~CLKGATE*"] { set n [get_full_name $c]; puts $act "$n [get_property [get_pins $n/GCK] activity]" }', 'close $act', 'exit']
        open(f'{OUT}/pwr_{top}.tcl', 'w').write('\n'.join(tcl))
        rc, o = sh(f'{STA} -no_splash -exit {OUT}/pwr_{top}.tcl', f'{OUT}/pwr_{top}.rpt')
        grp = {g: [float(v) for v in re.search(r'^%s +(\S+) +(\S+) +(\S+)' % g, o, re.M).groups()] for g in ('Sequential', 'Combinational', 'Clock', 'Total')}
        # rede de relógio (o netlist não tem árvore): só os flip-flops cujo clock gate abriu
        f, gck, act = 1e9 / clk, {}, {}
        for l in open(f'{OUT}/pwr_{top}.icg'):
            n, d = l.split()[:2]; act[n] = min(1.0, float(d) / (2 * f))
        def gates(mod, pre):
            t = open(f'{OUT}/{mod}.v').read()
            for inst, net in re.findall(r'^  CLKGATE\w* (\S+) \(.*?\.GCK\((.*?)\)', t, re.M | re.S): gck[pre + net] = act.get(pre + inst, 1.0)
            for k in syn[mod]['kids']:
                for inst in re.findall(r'^  %s (\S+)' % k, t, re.M): gates(k, pre + inst.lstrip('\\') + '/')
        gates(top, '')
        on = sum(n * gck.get(ck, 1.0) for ck, n in ffck.items()) + len(gck)
        p_ck  = sum(grp['Clock'][:2]) + on * CK_FJ * 1e-15 * f
        p_seq = sum(grp['Sequential'][:2]); p_logic = sum(grp['Combinational'][:2])
        # memórias: energia por acesso x acessos medidos
        p_ram, a_ram = 0.0, 0.0
        for name, p in rams:
            d, w, kind, ins, outs = ram_ports(name)
            M = sram_model(d, w, kind, int(name.split('x')[-1]) if kind == 'rfw' else 1)
            sc, ins = scope + '/' + p.replace('.', '/') + '/', dict(ins)
            avg = lambda s, n: sum((A.get(sc + s, (b,)) or [0, 0])[0] for b in range(n)) / n
            wr = avg('we', ins['we'])
            if kind == 'ram': rd = avg('re', 1)
            elif kind == 'rf': rd = 3 * avg('re', 3)
            else:                                # leitura assíncrona: gasta quando o endereço muda
                rd = 0.0
                for o, _ in outs:
                    n = ins['ra' + o[2:]]; k = ins['ra'] // len(range(int(name.split('x')[-1]))) if kind == 'rfw' else n
                    for port in range(n // k):
                        still = 1.0
                        for b in range(k): still *= 1 - min(1, (A.get(sc + 'ra' + o[2:], (port * k + b,)) or [0, 0])[1])
                        rd += 1 - still
            p_ram += (rd * M['e_rd'] + wr * M['e_wr']) * 1e-12 / (clk * 1e-9)
            a_ram += M['area']
        area = 0.0
        def ar(mod):
            t = open(f'{OUT}/{mod}.v').read()
            return syn[mod]['area'] + sum(ar(k) * len(re.findall(r'^  %s \S+' % k, t, re.M)) for k in syn[mod]['kids'])
        area = ar(top)
        return dict(logic=p_logic, regs=p_seq, clock=p_ck, ram=p_ram, leak=grp['Total'][2], ff_on=on / max(n_ff, 1),
                    area=area, area_ram=a_ram, hit=hit / max(n_ff, 1), ff=n_ff, err=re.findall(r'^Error.*', o, re.M)[:3])
    B = blocks(NC)
    with ThreadPoolExecutor(4) as ex:
        fs = {ex.submit(one, t, sc): t for t, (sc, n) in B.items()}
        for f in as_completed(fs): rows[fs[f]] = f.result()
    print('Potência média a %.0f MHz, em mW (cópias somadas); área em mm2' % (1000 / clk))
    print('%-17s %2s %8s %8s %8s %8s %8s %8s | %7s %7s | %s' % ('bloco', 'n', 'lógica', 'regs', 'relógio', 'memória', 'fuga', 'TOTAL', 'lógica', 'memória', 'FFs medidos / com relógio'))
    T = [0.0] * 8
    for t, (sc, n) in B.items():
        r = rows[t]
        v = [r[k] * n * 1e3 for k in ('logic', 'regs', 'clock', 'ram', 'leak')]; v.append(sum(v)); v += [r['area'] * n / 1e6, r['area_ram'] * n / 1e6]
        T = [a + b for a, b in zip(T, v)]
        print('%-17s %2d %8.1f %8.1f %8.1f %8.1f %8.1f %8.1f | %7.3f %7.3f | %.0f%% de %d / %.0f%%%s' % (t, n, *v, r['hit'] * 100, r['ff'], r['ff_on'] * 100, '  ' + str(r['err']) if r['err'] else ''))
    print('%-17s %2s %8.1f %8.1f %8.1f %8.1f %8.1f %8.1f | %7.3f %7.3f' % ('TOTAL', '', *T))
    json.dump(dict(rows=rows, total_mw=T[5], area_mm2=T[6] + T[7], clk_ns=clk), open(OUT + '/power.json', 'w'), indent=1)

if __name__ == '__main__':
    arg = dict(a.split('=') for a in sys.argv[2:] if '=' in a)
    P = {k: int(arg.get(k, d)) for k, d in (('NC', 4), ('NW', 8), ('NT', 16))}
    clk = float(arg.get('CLK', 2.0))
    if sys.argv[1] == 'synth':
        synth(plan(**P), clk, arg['only'].split(',') if 'only' in arg else None)
    elif sys.argv[1] == 'timing':
        timing(clk, arg['only'].split(',') if 'only' in arg else
               ['krypton_core', 'krypton_tmu', 'krypton_pixel', 'krypton_l2_bank', 'krypton_gfx', 'krypton_cp', 'krypton_l2',
                'krypton_axi_mem', 'krypton_gmmu', 'krypton_regs', 'krypton_mem_arb'])
    elif sys.argv[1] == 'power':
        power(clk, P['NC'], next(a for a in sys.argv[2:] if a.endswith('.json')))
