"""Request a batch-boundary stop from the exact Python runner in a container.

The runtime's python.sh wrapper does not forward container TERM reliably.
This tool targets the learner, then returns; verify its eventual stop receipt
and container exit separately. It never alters learner sources or ledgers.
"""
import argparse
import json
import subprocess


SELECTOR = r"""
import os, pathlib, signal, sys, json
args = [v.encode() for v in [sys.argv[1], *json.loads(sys.argv[2])]]
def match(p):
    try:
        return (os.path.samefile(p/'exe', sys.argv[1])
                and (p/'cmdline').read_bytes().split(b'\x00')[:-1] == args)
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return False
ids = [p for p in pathlib.Path('/proc').glob('[0-9]*') if match(p)]
if len(ids) != 1:
    sys.exit(f'Expected one exact learner; matches={len(ids)}. No signal sent.')
p = ids[0]
if not match(p):
    sys.exit('Process identity changed. No signal sent.')
os.kill(int(p.name), signal.SIGTERM)
print('TERM requested for learner PID', p.name, '; verify the batch-boundary receipt.')
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('container')
    parser.add_argument('config', help='Exact config argument used by the running learner')
    parser.add_argument('--resume', action='store_true', help='Only if run was launched with --resume')
    args = parser.parse_args()
    runner = ['-m', 'rm27_asm2.value_clip_experiment', 'run']
    if args.resume:
        runner.append('--resume')
    runner.extend(['--config', args.config])
    subprocess.run(['docker', 'exec', '-i', args.container,
                    '/isaac-sim/python.sh', '-', '/isaac-sim/kit/python/bin/python3',
                    json.dumps(runner)], input=SELECTOR, text=True, check=True)


if __name__ == '__main__':
    main()
