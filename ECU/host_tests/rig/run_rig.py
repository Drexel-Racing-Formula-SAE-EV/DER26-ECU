#!/usr/bin/env python3
"""Run every ECU fault scenario and compare with the expected outcome.
usage: run_rig.py <rig binary> [random runs]
D  keeps driving, ready-to-drive and AIRs untouched, full torque at the end
L  torque off until the pedal is lifted, ready-to-drive and AIRs untouched
R  ready-to-drive lost, AIRs opened, re-arm to drive
A  as R, and the driver re-armed and drove
S  ready-to-drive lost with the AIRs still closed, and the driver re-armed and drove
X  ECU reset needed"""
import concurrent.futures as cf, subprocess, sys
rig = sys.argv[1]; runs = int(sys.argv[2]) if len(sys.argv) > 2 else 200
#         0    1-6     7-11   12-14 15-19  20-24  25-27 28-33   34-36 37-40
expect = 'D' + 'DDDDDD' + 'DDLLD' + 'DLR' + 'DLDLX' + 'DDDLD' + 'DDD' + 'DDDDDD' + 'DDD' + 'LRLD' + \
         'DDDDDDD' + 'L' + 'DDDD' + 'AL' + 'SD'
n = int(subprocess.run([rig], capture_output=True, text=True).stdout)
assert n == len(expect), (n, len(expect))
def one(i): return subprocess.run([rig, str(i)], capture_output=True, text=True, timeout=120)
bad = 0
with cf.ThreadPoolExecutor() as ex:
    for i, r in enumerate(ex.map(one, range(n))):
        o = r.stdout.strip()
        got = 'X' if 'NEEDS ECU RESET' in o else 'R' if 'needs RTD' in o else 'L' if 'lift pedal' in o else 'D' if 'recovers' in o and 'RTD lost 0 | AIRs open 0' in o else 'A' if 'recovers' in o and 'RTD lost 1 | AIRs open 1' in o else 'S' if 'recovers' in o and 'RTD lost 1 | AIRs open 0' in o else '?'
        ok = got == expect[i] and r.returncode == 0; bad += not ok
        print(('  ' if ok else '!!') + f' {i:2} {got} ' + o)
    fails = [r.stdout for r in ex.map(one, range(1000, 1000 + runs)) if r.returncode]
print(f'random overlapping faults: {runs} runs, {len(fails)} broke a rule'); print(''.join(fails[:8]), end='')
with cf.ThreadPoolExecutor() as ex: ex_out = [r.stdout for r in ex.map(lambda k: subprocess.run([rig, f'x{k}'], capture_output=True, text=True, timeout=120), range(runs))]
wrong = [o for o in ex_out if 'RULE' in o or o.startswith('STUCK') or not o]
print(f'random faults with a random driver: {runs} runs, {len(wrong)} broke a rule'); print(''.join(wrong[:6]), end='')
sys.exit('FAIL ECU fault rig' if bad or fails or wrong else print('PASS ECU fault rig') or 0)
