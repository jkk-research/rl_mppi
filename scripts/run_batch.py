#!/usr/bin/env python3
"""Batch runner for the evaluation runs (one Gazebo + one ros2 launch per run).

For every run it starts a fresh headless Gazebo, starts the method's launch file,
waits until metrics_log appends a row to metrics_runs/eredmenyek_v3.csv (or a wall-clock
timeout), then stops everything. The plan is interleaved (method, map) round-robin, so an
interrupted batch still gives balanced cells. Re-running the script resumes: runs already
in the CSV count toward the target.

Run from the workspace root after `source install/setup.bash`:

    python3 scripts/run_batch.py --scenario dynamic --methods dstar hybrid --runs 10
    python3 scripts/run_batch.py --dry-run ...      # print the plan only
"""
import argparse
import csv
import datetime
import os
import signal
import subprocess
import sys
import time

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLDS = os.path.join(WS, 'src', 'simulation_resources_pkg', 'worlds')
CSV_PATH = os.path.join(WS, 'metrics_runs', 'eredmenyek_v3.csv')
LOG_DIR = os.path.join(WS, 'metrics_runs', 'batch_logs')

# method -> (launch package, launch file template, 'modszer' label template)
METHODS = {
    'astar': ('a_star_pkg', '{scen}_launch.py', 'a_star_nav2_{scen}'),
    'dstar': ('d_star_lite_pkg', '{scen}_launch.py', 'd_star_lite_nav2_{scen}'),
    'rrtstar': ('rrt_star_pkg', '{scen}_launch.py', 'rrt_star_nav2_{scen}'),
    'hybrid': ('hibrid_ai_pkg', '{scen}_grid_{map}_launch.py',
               'hibrid_d_star_lite_ppo_nav2_{scen}_grid_{map}'),
}


def label(method, scen, m):
    return METHODS[method][2].format(scen=scen, map=m)


def count_rows():
    counts = {}
    if not os.path.exists(CSV_PATH):
        return counts
    with open(CSV_PATH) as f:
        for r in csv.DictReader(f):
            key = (r['modszer'], r['palya'])
            counts[key] = counts.get(key, 0) + 1
    return counts


def kill_group(p, sig=signal.SIGINT, wait=20):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, sig)
        p.wait(wait)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        try:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait(10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass


def cleanup_strays():
    # Nodes started by ros2 run inside the obstacle spawner, or bridges that ignored SIGINT.
    for pat in ['[i]gn gazebo', '[r]uby.*gz', '[p]arameter_bridge', '[c]ontroller_server',
                '[l]ifecycle_manager', '[r]os_gz_sim/create', '[m]etrics_pkg/metrics_log']:
        subprocess.run(['pkill', '-9', '-f', pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def run_one(method, scen, m, args, idx, total):
    pkg, launch_tpl, _ = METHODS[method]
    launch_file = launch_tpl.format(scen=scen, map=m)
    palya = f'occupancy_grid_{m}.csv'
    key = (label(method, scen, m), palya)
    before = count_rows().get(key, 0)
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    os.makedirs(LOG_DIR, exist_ok=True)
    log_path = os.path.join(LOG_DIR, f'{stamp}_{method}_{scen}_map{m}.log')
    print(f'[{idx}/{total}] {datetime.datetime.now():%H:%M:%S} {method} {scen} map {m} '
          f'(run {before + 1}) -> {os.path.relpath(log_path, WS)}', flush=True)

    # Saját Gazebo-transport partíció futásonként: egy esetleg még élő Gazebo-példány
    # (pl. kézi teszt) órája és pózai ne keveredjenek bele a mérésbe.
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain_id), IGN_PARTITION=f'rl_mppi_batch_{os.getpid()}_{idx}')
    gz_cmd = ['ign', 'gazebo', '-r', '-s', '--headless-rendering', f'custom_world_{m}.sdf']
    launch_cmd = ['ros2', 'launch', pkg, launch_file, f'map_file:={palya}']
    launch_cmd.append('use_rviz:=false')

    with open(log_path, 'w') as log:
        gz = subprocess.Popen(gz_cmd, cwd=WORLDS, env=env, stdout=log, stderr=subprocess.STDOUT,
                              start_new_session=True)
        time.sleep(args.gz_warmup)
        la = subprocess.Popen(launch_cmd, cwd=WS, env=env, stdout=log, stderr=subprocess.STDOUT,
                              start_new_session=True)
        t0 = time.time()
        result = 'timeout'
        try:
            while time.time() - t0 < args.wall_timeout:
                time.sleep(2)
                if count_rows().get(key, 0) > before:
                    result = 'row'
                    break
                if la.poll() is not None:
                    result = f'launch exited ({la.returncode})'
                    break
                if gz.poll() is not None:
                    result = f'gazebo exited ({gz.returncode})'
                    break
        finally:
            # A launch leállítása: ha a metrics_log még fut, "megszakitva" sort ír.
            # Ctrl-C esetén is lefut, így nem maradnak árva Gazebo/Nav2 folyamatok.
            kill_group(la)
            kill_group(gz)
            cleanup_strays()
        time.sleep(args.cooldown)

    row = None
    if count_rows().get(key, 0) > before:
        with open(CSV_PATH) as f:
            row = [r for r in csv.DictReader(f) if (r['modszer'], r['palya']) == key][-1]
    if row:
        print(f'    {result}: kimenet={row["kimenet"]} siker={row["sikeres"]} t={row["vegrehajtasi_ido"]}s '
              f'utkozes={row["utkozesek"]} wall={time.time() - t0:.0f}s', flush=True)
    else:
        print(f'    {result}: NO ROW written (see log)', flush=True)
    return row is not None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenario', choices=['static', 'dynamic'], default='dynamic')
    ap.add_argument('--methods', nargs='+', choices=sorted(METHODS), default=['dstar', 'hybrid'])
    ap.add_argument('--maps', nargs='+', type=int, default=[1, 2, 3])
    ap.add_argument('--runs', type=int, default=10, help='target number of rows per cell')
    ap.add_argument('--wall-timeout', type=float, default=900.0, help='seconds per run')
    ap.add_argument('--gz-warmup', type=float, default=8.0)
    ap.add_argument('--cooldown', type=float, default=3.0)
    ap.add_argument('--domain-id', type=int, default=42)
    ap.add_argument('--max-failures', type=int, default=3, help='stop after this many runs in a row without a row')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    counts = count_rows()
    need = {(me, m): max(0, args.runs - counts.get((label(me, args.scenario, m), f'occupancy_grid_{m}.csv'), 0))
            for me in args.methods for m in args.maps}
    plan = []
    while any(need.values()):
        for m in args.maps:
            for me in args.methods:
                if need[(me, m)] > 0:
                    plan.append((me, m))
                    need[(me, m)] -= 1
    print(f'{len(plan)} runs planned, CSV: {os.path.relpath(CSV_PATH, WS)}')
    if args.dry_run:
        for i, (me, m) in enumerate(plan, 1):
            print(f'  {i:3d} {me} map {m}')
        return

    fails = 0
    for i, (me, m) in enumerate(plan, 1):
        ok = run_one(me, args.scenario, m, args, i, len(plan))
        fails = 0 if ok else fails + 1
        if fails >= args.max_failures:
            print(f'Stopping: {fails} runs in a row wrote no row.', flush=True)
            sys.exit(1)
    print('Batch finished.')


if __name__ == '__main__':
    main()
