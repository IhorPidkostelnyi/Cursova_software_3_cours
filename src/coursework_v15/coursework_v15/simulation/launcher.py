import argparse
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import uuid

from .preflight import main as check_route


def parser(extra_scenarios=()):
    command = argparse.ArgumentParser(description='Run the variant 15 mission in Gazebo.')
    command.add_argument('--project-root', type=Path, required=True, help=argparse.SUPPRESS)
    command.add_argument('--scenario', choices=('T1', 'T2', 'T3', 'T4', 'T5', *extra_scenarios), default='T2')
    command.add_argument('--speed', type=float, help='Override the speed in the mission YAML.')
    command.add_argument('--gui', action='store_true')
    command.add_argument('--rviz', action='store_true', help='Show the map, route and LiDAR in RViz.')
    command.add_argument('--x', type=float, default=8.7)
    command.add_argument('--y', type=float, default=3.0)
    command.add_argument('--output', type=Path)
    command.add_argument('--static', nargs=2, type=float, metavar=('X', 'Y'))
    command.add_argument('--dynamic', nargs=2, type=float, metavar=('X', 'Y'))
    command.add_argument('--obstacle-size', type=float, default=0.6)
    command.add_argument('--trigger-distance', type=float, default=2.0)
    command.add_argument('--timeout', type=float, default=1000.0)
    command.add_argument('--config', type=Path)
    command.add_argument('--world', type=Path)
    command.add_argument('--stop', action='store_true', help='Request landing and shut down the running simulation.')
    return command


def process_start(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(') ', 1)[1].split()
        return fields[19]
    except (FileNotFoundError, ProcessLookupError, IndexError):
        return None


def request_stop(active):
    try:
        record = json.loads(active.read_text())
    except FileNotFoundError:
        print('No mission is running.')
        return
    if process_start(record['pid']) != record['start']:
        print('No mission is running.')
        return
    try:
        os.kill(record['pid'], signal.SIGINT)
    except ProcessLookupError:
        print('No mission is running.')
    else:
        print('Requested landing and simulator shutdown.')


def group_alive(pid):
    for stat in Path('/proc').glob('[0-9]*/stat'):
        try:
            fields = stat.read_text().rsplit(') ', 1)[1].split()
            if int(fields[2]) == pid and fields[0] != 'Z':
                return True
        except (FileNotFoundError, ProcessLookupError, PermissionError, IndexError):
            continue
    return False


def stop_group(process, landing=False):
    if process is None:
        return
    for signum, timeout in ((signal.SIGINT, 75 if landing else 8),
                            (signal.SIGTERM, 5), (signal.SIGKILL, 0)):
        if not group_alive(process.pid):
            break
        try:
            os.killpg(process.pid, signum)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and group_alive(process.pid):
            process.poll()
            time.sleep(0.2)
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        pass


def run(args, command, trial=None):
    project = args.project_root.resolve()
    runtime = project / '.runtime'
    active = runtime / 'active.json'
    if args.stop:
        request_stop(active)
        return 0

    if args.scenario == 'T3' and args.static is None:
        command.error('Set --static X Y for this scenario.')
    if args.scenario == 'T4' and args.dynamic is None:
        command.error('Set --dynamic X Y for this scenario.')
    if args.speed is not None and not 0.3 <= args.speed <= 1.0:
        command.error('Speed must be between 0.3 and 1.0 m/s.')
    if any(not math.isfinite(v) or v <= 0 for v in
           (args.obstacle_size, args.trigger_distance, args.timeout)):
        command.error('Obstacle size, trigger distance and timeout must be positive and finite.')
    if not all(math.isfinite(v) for v in (args.x, args.y)):
        command.error('Start coordinates must be finite.')

    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('coursework_v15'))
    args.config = (args.config or share / 'config/variant15.yaml').resolve()
    args.world = (args.world or share / 'assets/maze.sdf').resolve()
    args.output = (args.output or project / 'results').resolve()
    runtime.mkdir(parents=True, exist_ok=True)
    with (runtime / 'session.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            command.error('A mission is already running. Use scripts/run.sh --stop.')
        with socket.socket() as connection:
            connection.settimeout(0.2)
            if connection.connect_ex(('127.0.0.1', 5760)) == 0:
                command.error('SITL port 5760 is already in use.')
        folder = args.output / f"session_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}_{uuid.uuid4().hex[:8]}"
        folder.mkdir(parents=True)
        (folder / 'session_config.json').write_text(json.dumps(vars(args), default=str, indent=2))
        result = dict(exit_code=1, interrupted=False, mission_exit_code=None,
                      obstacle_exit_code=None, phase='preflight')
        try:
            result['exit_code'] = check_route([
                '--x', str(args.x), '--y', str(args.y), '--config', str(args.config),
                '--world', str(args.world), '--output', str(folder / 'preflight.json')])
            if result['exit_code'] == 0:
                result['exit_code'] = 1
                if trial is not None:
                    result['phase'] = 'trial_setup'
                    trial.prepare(folder, args, project)
                try:
                    result['exit_code'] = run_session(args, folder, active, project, trial, result)
                finally:
                    if trial is not None:
                        trial.audit_after()
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
            result.update(exit_code=1, failure_reason=str(error))
            print(f"{result['phase']}: {error}", file=sys.stderr)
        finally:
            status = folder / 'session_result.json'
            draft = status.with_suffix('.tmp')
            draft.write_text(json.dumps(result, indent=2), encoding='utf-8')
            draft.replace(status)
        return result['exit_code']


def run_session(args, folder, active, project, trial, result):
    interrupted = False
    groups = []
    files = []
    ownership = []
    mission = infrastructure = None
    temporary = active.with_suffix('.tmp')

    def interrupt(_signum, _frame):
        nonlocal interrupted
        interrupted = True

    def spawn(command, name):
        log = (folder / f'{name}.log').open('w')
        files.append(log)
        process = subprocess.Popen(command, cwd=folder, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        groups.append(process)
        ownership.append(dict(name=name, pid=process.pid, start=process_start(process.pid), command=command))
        (folder / 'owned_process_groups.json').write_text(json.dumps(ownership, indent=2))
        return process

    def wait(process, deadline=math.inf):
        while process.poll() is None and infrastructure.poll() is None and not interrupted:
            if time.monotonic() >= deadline:
                break
            time.sleep(0.2)
        return process.poll()

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    temporary.write_text(json.dumps(dict(pid=os.getpid(), start=process_start(os.getpid()), directory=str(folder))))
    temporary.replace(active)

    try:
        result['phase'] = 'readiness'
        infrastructure = spawn(
            ['ros2', 'launch', 'coursework_v15', 'infrastructure.launch.py',
             f'gui:={str(args.gui).lower()}', f'rviz:={str(args.rviz).lower()}', f'world:={args.world}',
             f'x:={args.x}', f'y:={args.y}', f'run_dir:={folder / "runtime"}'], 'infrastructure')
        readiness = spawn([sys.executable, '-m', 'coursework_v15.simulation.readiness',
                           '--output', str(folder / 'readiness.json')], 'readiness')
        if wait(readiness) != 0 or infrastructure.poll() is not None:
            print(f'Readiness did not finish successfully. See {folder}.')
            return 130 if interrupted else 1
        if args.scenario == 'T1':
            print(f'T1 readiness verified: {folder / "readiness.json"}')
            return 0

        obstacle = None
        obstacle_command = [
            sys.executable, '-m', 'coursework_v15.simulation.obstacle', '--size', str(args.obstacle_size),
            '--config', str(args.config), '--world', str(args.world),
            '--start-x', str(args.x), '--start-y', str(args.y)]
        if args.static:
            result['phase'] = 'static_obstacle'
            static = spawn(obstacle_command + ['--x', str(args.static[0]), '--y', str(args.static[1]),
                           '--output', str(folder / 'static_obstacle.json')], 'static_obstacle')
            if wait(static) != 0 or infrastructure.poll() is not None:
                return 130 if interrupted else 1
        if args.dynamic:
            dynamic = obstacle_command + ['--x', str(args.dynamic[0]), '--y', str(args.dynamic[1]),
                '--output', str(folder / 'dynamic_obstacle.json'), '--dynamic',
                '--trigger-distance', str(args.trigger_distance), '--timeout', str(args.timeout)]
            if args.static:
                dynamic.extend(['--existing', str(args.static[0]), str(args.static[1])])
            obstacle = spawn(dynamic, 'dynamic_obstacle')

        result['phase'] = 'mission'
        config = trial.start(spawn, args.config) if trial is not None else args.config
        if interrupted:
            return 130
        command = ['ros2', 'run', 'coursework_v15', 'mission', '--ros-args',
                   '-p', 'use_sim_time:=true', '-p', f'config_file:={config}', '-p', f'scenario:={args.scenario}',
                   '-p', f'output_dir:={folder}', '-p', f'code_root:={project}']
        if args.speed is not None:
            command.extend(['-p', f'speed:={args.speed}'])
        mission = spawn(command, 'mission')
        print(f'Run session: {folder}', flush=True)
        if wait(mission, time.monotonic() + args.timeout) is None:
            stop_group(mission, landing=True)
        obstacle_status = obstacle.poll() if obstacle is not None else None
        code = mission.returncode if mission.returncode is not None else 1
        if obstacle is not None and obstacle_status != 0:
            print(f'Dynamic obstacle scenario failed. See {folder / "dynamic_obstacle.log"}.')
            code = 1
        result.update(exit_code=code, mission_exit_code=mission.returncode,
                      obstacle_exit_code=obstacle_status)
        if trial is not None:
            trial.finish(result)
        return result['exit_code']
    finally:
        result['interrupted'] = interrupted
        stop_group(mission, landing=True)
        try:
            if trial is not None:
                trial.stop()
        finally:
            for process in reversed(groups):
                if process is not mission:
                    stop_group(process)
            for handle in files:
                handle.close()
            active.unlink(missing_ok=True)


def main():
    command = parser()
    return run(command.parse_args(), command)


if __name__ == '__main__':
    raise SystemExit(main())
