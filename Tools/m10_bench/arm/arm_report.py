#!/usr/bin/env python3
"""
Milestone 10: Cortex-M7 build probe report (code size, static stack) + analytical operation counts.

  python3 arm_report.py <out.json>

Compiles m10_arm_probe.cpp with arm-none-eabi-g++ for the STM32H743 (Cortex-M7, FPv5-D16, -O2) with
-fstack-usage, then parses the .su file and the per-function section sizes. Nothing here is executed
on hardware: sizes and stack are compiler facts, cycle figures are ANALYTICAL estimates only.
"""
import json
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
FLAGS = ['-std=c++17', '-O2', '-mcpu=cortex-m7', '-mthumb', '-mfpu=fpv5-d16', '-mfloat-abi=hard', '-fno-exceptions',
         '-fno-rtti', '-fstack-usage', '-ffunction-sections', '-fdata-sections', '-Wall', '-Wextra']


def demangle(names):
    out = subprocess.run(['arm-none-eabi-c++filt'], input='\n'.join(names), capture_output=True, text=True).stdout
    return out.splitlines()


def main():
    out_json = sys.argv[1]
    tmp = tempfile.mkdtemp()
    obj = os.path.join(tmp, 'probe.o')
    cmd = ['arm-none-eabi-g++', *FLAGS, '-I' + os.path.join(ROOT, 'Components'), '-c',
           os.path.join(HERE, 'm10_arm_probe.cpp'), '-o', obj]
    subprocess.run(cmd, check=True, cwd=tmp)
    ver = subprocess.run(['arm-none-eabi-g++', '--version'], capture_output=True, text=True).stdout.splitlines()[0]
    # ---- stack (.su): "file:line:col:signature<TAB>bytes<TAB>qualifier"
    stack = []
    with open(os.path.join(tmp, 'probe.su')) as fh:
        for line in fh:
            parts = line.rstrip('\n').split('\t')
            if len(parts) < 3:
                continue
            sig = parts[0].split(':', 3)[-1]
            stack.append(dict(function=sig, bytes=int(parts[1]), qualifier=parts[2]))
    stack.sort(key=lambda r: -r['bytes'])
    # ---- code size per function (.text.<mangled>)
    sz = subprocess.run(['arm-none-eabi-size', '-A', obj], capture_output=True, text=True).stdout.splitlines()
    text = []
    bss = {}
    for ln in sz:
        m = re.match(r'^\.text\.(\S+)\s+(\d+)', ln)
        if m:
            text.append((m.group(1), int(m.group(2))))
        m = re.match(r'^\.bss\.(\S+)\s+(\d+)', ln)
        if m:
            bss[m.group(1)] = int(m.group(2))
    names = demangle([t[0] for t in text])
    per_func = [dict(function=n, bytes=b) for n, (_, b) in zip(names, text)]

    def group(pred):
        return sum(r['bytes'] for r in per_func if pred(r['function']))

    groups = {
        'C_lkf4_float': group(lambda f: 'BiasAwareVerticalLkf<float>' in f),
        'C_lkf4_double': group(lambda f: 'BiasAwareVerticalLkf<double>' in f),
        'D_eskf15_float': group(lambda f: 'ErrorStateKf<float, false>' in f),
        'E_eskf16_float': group(lambda f: 'ErrorStateKf<float, true>' in f and 'FusionFrontEnd' not in f),
        'E_eskf16_double': group(lambda f: 'ErrorStateKf<double, true>' in f),
        'frontend_replay_eskf16_float': group(lambda f: 'FusionFrontEnd' in f),
        'math_helpers_all_instantiations': group(lambda f: 'joseph' in f or 'pg::m10::q' in f or 'eulerNed' in f),
    }

    def worst(pat):
        c = [r for r in stack if pat in r['function']]
        return max(c, key=lambda r: r['bytes']) if c else None

    worst_stack = {k: worst(p) for k, p in {
        'C_lkf4_float': 'BiasAwareVerticalLkf<T>::propagate(T, bool) [with T = float]',
        'C_lkf4_double': 'BiasAwareVerticalLkf<T>::propagate(T, bool) [with T = double]',
        'D_eskf15_float_propagate': 'propagate(T, bool) [with T = float; bool kBaroBias = false]',
        'E_eskf16_float_propagate': 'propagate(T, bool) [with T = float; bool kBaroBias = true]',
        'E_eskf16_double_propagate': 'propagate(T, bool) [with T = double; bool kBaroBias = true]',
        'frontend_replay': 'replay(',
    }.items()}
    res = dict(
        compiler=ver, flags=' '.join(FLAGS), target='STM32H743 (Cortex-M7, FPv5-D16 double-precision FPU)',
        note='Compiler-reported sizes / static stack only. Not executed on hardware; no timing measured on target.',
        code_bytes_by_estimator=groups, static_ram_bytes=bss, worst_static_stack_frames=worst_stack,
        top_stack_frames=stack[:15], analytical=analytical())
    with open(out_json, 'w') as fh:
        json.dump(res, fh, indent=2)
    print(json.dumps(dict(code=groups, ram=bss, stack={k: (v or {}).get('bytes') for k, v in worst_stack.items()}),
                     indent=2))


def analytical():
    """Multiply-accumulate counts of one prediction step and one scalar update (dense implementation as coded).

    Cycle estimate (ANALYTICAL ONLY): Cortex-M7 FPU single-precision VFMA is pipelined (1/cycle ideal);
    with caches OFF and code/data in flash/AXI SRAM at 64 MHz HSI each MAC realistically costs 3-6 cycles
    (operand loads dominate). Double precision ~2x. These are planning numbers, NOT measured WCET.
    """
    out = {}
    for name, n, dense_prop in (('C_lkf4', 4, True), ('D_eskf15', 15, True), ('E_eskf16', 16, True)):
        if name == 'C_lkf4':
            prop = 2 * n ** 3 + 20          # F P F^T (dense 4x4) + mean propagation
            upd = 3 * n * n + 4 * n          # Joseph scalar (sparse H) as implemented
        else:
            prop = (n ** 3            # (F dt)^2 for the second-order transition
                    + 2 * n ** 3      # Phi P Phi^T
                    + 2 * n ** 3      # Phi Qc Phi^T for the trapezoidal Qd
                    + 200)            # nominal strapdown, quaternion, rotation matrix
            upd = 3 * n * n + 4 * n + 3 * 2 * n  # Joseph scalar + reset-Jacobian rows/cols (3 x N each)
        out[name] = dict(state_dim=n, predict_macs=prop, scalar_update_macs=upd)
    for k, v in out.items():
        for kind in ('predict', 'scalar_update'):
            m = v[f'{kind}_macs']
            v[f'{kind}_us_64MHz_float_est_range'] = [round(m * 3 / 64.0, 1), round(m * 6 / 64.0, 1)]
    # per-second budgets at the rates used in the study (IMU/prediction 100 Hz, baro 50 Hz, GNSS 5 Hz x 6
    # scalar rows for D/E (3 pos + 3 vel) / 2 for C, mag 50 Hz for D/E)
    rates = dict(C_lkf4=(100, 50 + 5 * 2), D_eskf15=(100, 50 + 5 * 6 + 50), E_eskf16=(100, 50 + 5 * 6 + 50))
    for k, (pr, ur) in rates.items():
        v = out[k]
        lo = pr * v['predict_us_64MHz_float_est_range'][0] + ur * v['scalar_update_us_64MHz_float_est_range'][0]
        hi = pr * v['predict_us_64MHz_float_est_range'][1] + ur * v['scalar_update_us_64MHz_float_est_range'][1]
        v['cpu_load_percent_64MHz_float_est_range'] = [round(lo / 1e4, 1), round(hi / 1e4, 1)]
    return out


if __name__ == '__main__':
    main()
