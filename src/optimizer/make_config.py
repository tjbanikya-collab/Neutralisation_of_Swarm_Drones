"""
Build one trial's swarm_config YAML: base file + key=value overrides,
validated by swarm_config.load() itself before any simulator starts.

Added 2026-09-21 for scripted engagements and the campaign runner. Every
per-trial difference -- swarm size, enemy spawn (the scenario), and the
parameter vector theta the optimizer is trying -- travels as one YAML
file that every process in the trial reads via SWARM_CONFIG. Validation
goes through the real loader, so a typo'd key or an attempt to touch a
SPEC §2-frozen value (v_max, rho_kill, DT, enemy_*) fails HERE, loudly,
rather than as a trial that silently ignored the parameter.

    python3 optimizer/make_config.py --out cfg.yaml [--base base.yaml] \
        num_drones=5 enemy_spawn=[42.4,42.4] rho_engage=70

Values are parsed as YAML scalars, so lists and numbers work as written.
Library use: `write_config(out, overrides, base=None)`.
"""

import argparse
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import swarm_config  # noqa: E402


def write_config(out, overrides, base=None):
    """Merge base YAML + overrides, write to `out`, validate. Returns the Config."""
    data = {}
    if base:
        with open(base) as fh:
            data = yaml.safe_load(fh) or {}
    data.update(overrides or {})
    with open(out, 'w') as fh:
        yaml.safe_dump(data, fh, sort_keys=True)
    # Raises on unknown keys and on any attempt to override a FROZEN value.
    return swarm_config.load(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--base')
    ap.add_argument('overrides', nargs='*', help='key=value (value parsed as YAML)')
    a = ap.parse_args()
    ov = {}
    for item in a.overrides:
        if '=' not in item:
            ap.error(f'override {item!r} is not key=value')
        k, v = item.split('=', 1)
        ov[k.strip()] = yaml.safe_load(v)
    try:
        cfg = write_config(a.out, ov, a.base)
    except Exception as exc:  # surfaced verbatim: this is the whole point
        print(f'FATAL: invalid trial config: {exc}', file=sys.stderr)
        return 1
    print(f'config ok: {a.out} (N={cfg.num_drones}, enemy_spawn={cfg.enemy_spawn})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
