#!/usr/bin/env python3
"""Run every ECU fault scenario and compare with the expected outcome.
usage: run_rig.py <rig binary> [random runs] [drive]
D  keeps driving, ready-to-drive and AIRs untouched, full torque at the end
L  torque off until the pedal is lifted, ready-to-drive and AIRs untouched
R  ready-to-drive lost, AIRs opened, re-arm to drive
A  as R, and the driver re-armed and drove
S  ready-to-drive lost with the AIRs still closed, and the driver re-armed and drove
X  ECU reset needed
drive: the binary is the 60S driving build, see DRIVE.

Everything runs twice with the same expectations: with an inverter that restarts
at once, and with one that needs time (CM_RESTART_MS in ecu_rig.c). KNOWN lists
the rules that the slow restart breaks today. They are printed, any other broken
rule fails, and so does an entry that no longer breaks."""
import concurrent.futures as cf, os, subprocess, sys
rig = sys.argv[1]; runs = int(sys.argv[2]) if len(sys.argv) > 2 else 200
#         0    1-6     7-11   12-14 15-19  20-24  25-27 28-33   34-36 37-40 ... 58-60: 0 A limit, 61-62: real AMS faults
expect = 'D' + 'DDDDDD' + 'DDLLD' + 'DLR' + 'DLDLX' + 'DDDLD' + 'DDD' + 'DDDDDD' + 'DDD' + 'LRLD' + \
         'DDDDDDD' + 'L' + 'DDDD' + 'AL' + 'SD' + 'D' + 'LDD' + 'RR'
# The driving build keeps the rules of the vehicle profile: faults of 3 s are over its
# 2 s hold, an inverter reboot latches, and +60 A stays below its 70 A.
DRIVE = {10: 'X', 13: 'R', 18: 'X', 23: 'R', 37: 'D', 54: 'X'}
drive = sys.argv[3:] == ['drive']
if drive: expect = ''.join(DRIVE.get(i, c) for i, c in enumerate(expect))
n = int(subprocess.run([rig], capture_output=True, text=True).stdout)
assert n == len(expect), (n, len(expect))
# Scenario 11: each 60 ms CAN dropout makes the ECU disable the inverter, which
# cannot restart before the next one. No torque for 4 s, then it comes back with
# the pedal still held, because the ECU saw only short cuts.
KNOWN = {11: 'motor restarted by itself with the pedal held'}
def known(o): return all(KNOWN[11] in l and ('11@' in l or '0@0 0@0 0@0' in l) for l in o.splitlines() if 'RULE BROKEN' in l)
def run_all(restart):
    env = {**os.environ, **({} if restart is None else {'RIG_CM_RESTART_MS': str(restart)})}
    def one(a): return subprocess.run([rig, str(a)], capture_output=True, text=True, timeout=120, env=env)
    bad = 0; slow = restart is None
    print('--- inverter ' + ('needs time to restart' if slow else 'restarts at once') + ' ---')
    with cf.ThreadPoolExecutor() as ex:
        for i, r in enumerate(ex.map(one, range(n))):
            o = r.stdout.strip()
            got = 'X' if 'NEEDS ECU RESET' in o else 'R' if 'needs RTD' in o else 'L' if 'lift pedal' in o else 'D' if 'recovers' in o and 'RTD lost 0 | AIRs open 0' in o else 'A' if 'recovers' in o and 'RTD lost 1 | AIRs open 1' in o else 'S' if 'recovers' in o and 'RTD lost 1 | AIRs open 0' in o else '?'
            broke = slow and i in KNOWN and r.returncode == 1 and known(o)
            ok = got == expect[i] and (broke if slow and i in KNOWN else r.returncode == 0); bad += not ok
            print(('!!' if not ok else 'KN' if broke else '  ') + f' {i:2} {got} ' + o)
        fails = [r.stdout for r in ex.map(one, range(1000, 1000 + runs)) if r.returncode]
    old = [o for o in fails if slow and o and known(o)]; fails = [o for o in fails if o not in old]
    print(f'random overlapping faults: {runs} runs, {len(fails)} broke a rule' + (f', {len(old)} more the known one' if slow else '')); print(''.join(fails[:8]), end='')
    with cf.ThreadPoolExecutor() as ex: ex_out = [r.stdout for r in ex.map(lambda k: one(f'x{k}'), range(runs))]
    wrong = [o for o in ex_out if 'RULE' in o or o.startswith('STUCK') or not o]
    print(f'random faults with a random driver: {runs} runs, {len(wrong)} broke a rule'); print(''.join(wrong[:6]), end='')
    return bool(bad or fails or wrong)
if drive:
    failed = [run_all(0)]
    # An inverter that echoes 0 Nm for 100 ms after an enable fails the strict echo
    # check of this build, on the first press. Open question, not a pass.
    slow = subprocess.run([rig, '0'], capture_output=True, text=True).stdout
    failed.append('NEEDS ECU RESET' not in slow)
    print('KNOWN with a slow inverter restart: the echo check stops this build'); sys.exit('FAIL ECU fault rig, driving build' if any(failed) else print('PASS ECU fault rig, driving build') or 0)
failed = [run_all(0), run_all(None)]
print(f'KNOWN with a slow inverter restart: {len(KNOWN)} scenario still breaks a rule (KN above)')
sys.exit('FAIL ECU fault rig' if any(failed) else print('PASS ECU fault rig') or 0)
