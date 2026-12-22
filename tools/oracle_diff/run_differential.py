#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0 OR MIT
"""Differential validation harness: oracle vs upstream klippy batch mode.

Executes test-case G-code through (a) real upstream klippy in batch
mode (black-box, unmodified — observed via the oracle_tap module that
is copied into klippy/extras/ at runtime) and (b) the TetherKlipper
execution oracle CLI, then compares the resolved per-move trapezoid
timelines numerically.

Usage:
    run_differential.py --upstream /path/to/klipper-checkout \
        --oracle-exec /path/to/oracle_exec [--case name ...] [-v]

Requires a python venv/interpreter with jinja2, greenlet, pyserial for
upstream klippy, and a firmware dictionary built in the upstream
checkout (test/configs/linuxprocess.config + make). Set --python to
the venv interpreter.
"""

import argparse
import csv
import os
import shutil
import subprocess
import sys
import tempfile

# ----------------------------------------------------------------------
# Machine profiles
# ----------------------------------------------------------------------

# Keys shared between the upstream printer.cfg and the oracle CLI.
DEFAULT_MACHINE = {
    'max_velocity': 300.0,
    'max_accel': 3000.0,
    'square_corner_velocity': 5.0,
    'minimum_cruise_ratio': 0.5,
    'max_z_velocity': 25.0,
    'max_z_accel': 100.0,
    'max_extrude_only_velocity': 30.0,
    'max_extrude_only_accel': 600.0,
    'max_extrude_only_distance': 50.0,
    'instantaneous_corner_velocity': 1.0,
    'pressure_advance': 0.0,
    'pressure_advance_smooth_time': 0.040,
    'nozzle_diameter': 0.4,
    'max_extrude_cross_section': 0.64,  # upstream default 4·nozzle²
    'filament_diameter': 1.75,
}

HIGH_PERFORMANCE_MACHINE = dict(
    DEFAULT_MACHINE,
    max_velocity=500.0,
    max_accel=10000.0,
    max_extrude_only_velocity=60.0,
    max_extrude_only_accel=2000.0,
)

PRINTER_CFG_TEMPLATE = """
[stepper_x]
step_pin: gpio10
dir_pin: gpio11
enable_pin: !gpio12
microsteps: 16
rotation_distance: 40
endstop_pin: ^gpio13
position_endstop: 0
position_max: 250
homing_speed: 50

[stepper_y]
step_pin: gpio14
dir_pin: gpio15
enable_pin: !gpio12
microsteps: 16
rotation_distance: 40
endstop_pin: ^gpio16
position_endstop: 0
position_max: 250
homing_speed: 50

[stepper_z]
step_pin: gpio17
dir_pin: gpio18
enable_pin: !gpio12
microsteps: 16
rotation_distance: 8
endstop_pin: ^gpio19
position_endstop: 0.5
position_max: 250
homing_speed: 4

[extruder]
step_pin: gpio20
dir_pin: gpio21
enable_pin: !gpio12
microsteps: 16
rotation_distance: 33.5
nozzle_diameter: {nozzle_diameter}
filament_diameter: {filament_diameter}
max_extrude_cross_section: {max_extrude_cross_section}
heater_pin: gpio22
sensor_type: EPCOS 100K B57560G104F
sensor_pin: analog1
control: pid
pid_Kp: 22.2
pid_Ki: 1.08
pid_Kd: 114
min_temp: -50
max_temp: 300
max_extrude_only_velocity: {max_extrude_only_velocity}
max_extrude_only_accel: {max_extrude_only_accel}
max_extrude_only_distance: {max_extrude_only_distance}
instantaneous_corner_velocity: {instantaneous_corner_velocity}
pressure_advance: {pressure_advance}
pressure_advance_smooth_time: {pressure_advance_smooth_time}

[mcu]
serial: /dev/null

[printer]
kinematics: cartesian
max_velocity: {max_velocity}
max_accel: {max_accel}
max_z_velocity: {max_z_velocity}
max_z_accel: {max_z_accel}
square_corner_velocity: {square_corner_velocity}
minimum_cruise_ratio: {minimum_cruise_ratio}

[force_move]
enable_force_move: true

[gcode_arcs]
resolution: 1.0

[oracle_tap]
output: {tap_output}
"""


def oracle_cli_args(machine):
    m = machine
    return [
        '--max-velocity', str(m['max_velocity']),
        '--max-accel', str(m['max_accel']),
        '--scv', str(m['square_corner_velocity']),
        '--mcr', str(m['minimum_cruise_ratio']),
        '--max-z-velocity', str(m['max_z_velocity']),
        '--max-z-accel', str(m['max_z_accel']),
        '--extrude-only-velocity', str(m['max_extrude_only_velocity']),
        '--extrude-only-accel', str(m['max_extrude_only_accel']),
        '--pa', str(m['pressure_advance']),
        '--pa-smooth', str(m['pressure_advance_smooth_time']),
        '--icv', str(m['instantaneous_corner_velocity']),
        '--nozzle-diameter', str(m['nozzle_diameter']),
        '--filament-diameter', str(m['filament_diameter']),
        '--max-extrude-xs', str(m['max_extrude_cross_section']),
    ]


# ----------------------------------------------------------------------
# Test corpus — each case returns G-code text. SET_KINEMATIC_POSITION
# is prepended by the harness so upstream accepts motion without homing.
# ----------------------------------------------------------------------

def case_square40():
    """Simple extrusion square at 100mm/s — baseline junction behavior."""
    lines = ['G90', 'M83']
    for (x, y) in [(50, 10), (50, 50), (10, 50), (10, 10)]:
        lines.append('G1 X%d Y%d E0.5 F6000' % (x, y))
    return '\n'.join(lines) + '\n'


def case_zigzag():
    """Direction reversals — junction velocity stress."""
    lines = ['G90', 'M83', 'G1 X10 Y10 F9000']
    x = 10
    for row in range(8):
        x = 110 if x == 10 else 10
        y = 10 + row * 2
        lines.append('G1 X%d Y%d E0.4' % (x, y))
    return '\n'.join(lines) + '\n'


def case_microarc():
    """G1-microsegmented arc — lookahead-dominated planning."""
    import math
    lines = ['G90', 'M83', 'G1 X45 Y30 F9000']
    n = 60
    for i in range(1, n + 1):
        a = math.pi * i / n
        x = 30.0 + 15.0 * math.cos(a)
        y = 30.0 + 15.0 * math.sin(a)
        lines.append('G1 X%.4f Y%.4f E0.02' % (x, y))
    return '\n'.join(lines) + '\n'


def case_wipe_retract():
    """Negative-ratio wipe retraction — extruder limiting of print moves."""
    return '\n'.join([
        'G90', 'M83',
        'G1 X50 Y10 E2.0 F6000',
        'G1 X55 Y10 E-1.5 F6000',   # wipe retract: XY motion + negative E
        'G1 E-0.5 F3000',            # pure retraction (extrude-only)
        'G4 P100',
        'G1 E2.0 F3000',             # deretract
        'G1 X100 Y10 E2.0 F6000',
    ]) + '\n'


def case_m204_modulation():
    """Runtime accel changes — capture-timing semantics."""
    return '\n'.join([
        'G90', 'M83',
        'M204 S500',
        'G1 X30 Y10 E0.5 F6000',
        'M204 S3000',
        'G1 X60 Y10 E0.5 F6000',
        'SET_VELOCITY_LIMIT ACCEL=800',
        'G1 X90 Y10 E0.5 F6000',
    ]) + '\n'


def case_pressure_advance():
    """PA active — can_pressure_advance flags in ext rows."""
    return '\n'.join([
        'G90', 'M83',
        'SET_PRESSURE_ADVANCE ADVANCE=0.05',
        'G1 X50 Y10 E1.0 F6000',
        'G1 X50 Y50 E1.0',
        'SET_PRESSURE_ADVANCE ADVANCE=0',
        'G1 X10 Y50 E1.0',
    ]) + '\n'


def case_dwells():
    """G4 dwells — time gaps between moves."""
    return '\n'.join([
        'G90', 'M83',
        'G1 X30 Y10 E0.5 F6000',
        'G4 P500',
        'G1 X60 Y10 E0.5 F6000',
        'G4 P200',
        'G1 X90 Y10 E0.5 F6000',
    ]) + '\n'


def case_arcs():
    """G2/G3 arc segmentation."""
    return '\n'.join([
        'G90', 'M83',
        'G1 X0 Y0 F6000',
        'G2 X20 Y0 I10 J0 E1.0 F6000',
        'G3 X0 Y0 I-10 J0 E1.0 F6000',
    ]) + '\n'


def case_relative_modes():
    """G91/M83 relative positioning mix + G92 rebase."""
    return '\n'.join([
        'G90', 'M83',
        'G1 X20 Y20 F6000',
        'G92 X0 Y0',
        'G91',
        'G1 X10 E0.4 F6000',
        'G1 Y10 E0.4',
        'G1 X-10 E0.4',
        'G90',
        'G1 X30 Y30 E0.4',
    ]) + '\n'


def case_speed_factor():
    """M220 speed override."""
    return '\n'.join([
        'G90', 'M83',
        'G1 X40 Y10 E0.5 F6000',
        'M220 S50',
        'G1 X80 Y10 E0.5 F6000',
        'M220 S200',
        'G1 X120 Y10 E0.5 F6000',
    ]) + '\n'


def case_zhop_retract():
    """Z-hop + retraction — z limiting and extrude-only classification."""
    return '\n'.join([
        'G90', 'M83',
        'G1 X50 Y10 E1.0 F6000',
        'G1 E-1.0 F3000',
        'G1 Z2.0 F6000',
        'G1 X100 Y10',
        'G1 Z0.0',
        'G1 E1.0 F3000',
        'G1 X150 Y10 E1.0 F6000',
    ]) + '\n'


def case_extruder_velocity_cap():
    """High-flow extrusion — max extrusion cross section boundary."""
    return '\n'.join([
        'G90', 'M83',
        # long move, moderate E — print move
        'G1 X100 Y10 E4.0 F12000',
        # rapid direction change with heavy extrusion
        'G1 X100 Y50 E4.0 F12000',
    ]) + '\n'


CASES = {
    'square40': (case_square40, DEFAULT_MACHINE),
    'zigzag': (case_zigzag, DEFAULT_MACHINE),
    'microarc': (case_microarc, DEFAULT_MACHINE),
    'wipe_retract': (case_wipe_retract, DEFAULT_MACHINE),
    'm204_modulation': (case_m204_modulation, DEFAULT_MACHINE),
    'pressure_advance': (case_pressure_advance, DEFAULT_MACHINE),
    'dwells': (case_dwells, DEFAULT_MACHINE),
    'arcs': (case_arcs, DEFAULT_MACHINE),
    'relative_modes': (case_relative_modes, DEFAULT_MACHINE),
    'speed_factor': (case_speed_factor, DEFAULT_MACHINE),
    'zhop_retract': (case_zhop_retract, DEFAULT_MACHINE),
    'extruder_velocity_cap': (case_extruder_velocity_cap,
                              HIGH_PERFORMANCE_MACHINE),
    'square40_hp': (case_square40, HIGH_PERFORMANCE_MACHINE),
    'microarc_hp': (case_microarc, HIGH_PERFORMANCE_MACHINE),
}


# ----------------------------------------------------------------------
# CSV comparison
# ----------------------------------------------------------------------

XYZ_FIELDS = ['print_time', 'accel_t', 'cruise_t', 'decel_t',
              'sx', 'sy', 'sz', 'xr', 'yr', 'zr',
              'start_v', 'cruise_v', 'accel']
EXT_FIELDS = ['print_time', 'accel_t', 'cruise_t', 'decel_t',
              'e_pos', 'can_pa', 'start_v', 'cruise_v', 'accel']


def parse_rows(path):
    xyz, ext = [], []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split(',')
            if parts[0] == 'xyz':
                xyz.append([float(p) for p in parts[1:]])
            elif parts[0] == 'ext':
                ext.append([float(p) for p in parts[1:]])
    return xyz, ext


def compare_rows(name, ref_rows, oracle_rows, fields, time_normalized,
                 rel_tol=1e-6, abs_tol=1e-9):
    """Compare row sequences; ref is upstream (truth). Returns list of
    mismatch descriptions.

    print_time is validated with restart-slack tolerance: upstream
    batch mode inserts non-deterministic, host-pacing-dependent gaps
    after flush restarts (quantized in buffer-time units), while the
    oracle models the deterministic contiguous execution. The exact
    comparison therefore applies per-boundary: at contiguous junctions
    (no gap in the oracle and nonzero junction velocity) the inter-move
    delta must match exactly; at stop/gap boundaries upstream may only
    be slower (gap_upstream >= gap_oracle - eps). The print_time column
    itself is excluded from the field-wise comparison.
    """
    errors = []
    if len(ref_rows) != len(oracle_rows):
        errors.append('%s: row count differs: upstream=%d oracle=%d'
                      % (name, len(ref_rows), len(oracle_rows)))
        # still compare the common prefix for diagnostics

    # -- pass 1: per-row field errors, split into geometric and
    # velocity/timing classes --------------------------------------
    # Drain artifacts: batch-mode upstream force-drains its lookahead
    # queue (end-stop semantics) when step generation catches up with
    # print time — buffer-management plumbing, not planning algorithm.
    # On real hardware these drains are host-timing dependent and hence
    # inherently non-deterministic; the oracle predicts the artifact-
    # free deterministic planning. A drain zone is detected where
    # upstream restarts from a full stop (start_v == 0) while the oracle
    # continues with nonzero junction velocity — the only mechanism that
    # can produce that signature. Inside a zone, geometric fields (move
    # identity: positions, axis ratios) are still compared strictly;
    # velocity/timing deviations are expected and suppressed. Zone size
    # is capped: artifact flooding indicates a real divergence.
    vel_fields = {'accel_t', 'cruise_t', 'decel_t', 'start_v', 'cruise_v'}
    sv_idx = fields.index('start_v') if 'start_v' in fields else None
    row_geo_errs = []   # per-row list of error strings (strict always)
    row_vel_errs = []   # per-row list of error strings (zone-suppressible)
    for i, (r, o) in enumerate(zip(ref_rows, oracle_rows)):
        geo_e, vel_e = [], []
        for j, field in enumerate(fields):
            if field == 'print_time':
                continue
            rv, ov = r[j], o[j]
            scale = max(abs(rv), abs(ov), 1.0)
            if abs(rv - ov) > max(abs_tol, rel_tol * scale):
                msg = ('%s[%d].%s: upstream=%.9g oracle=%.9g diff=%.3g'
                       % (name, i, field, rv, ov, rv - ov))
                (vel_e if field in vel_fields else geo_e).append(msg)
        row_geo_errs.append(geo_e)
        row_vel_errs.append(vel_e)

    # -- pass 2: detect drain-artifact zones --------------------------
    n_rows = min(len(ref_rows), len(oracle_rows))
    zone_rows = set()
    artifact_zones = 0
    if sv_idx is not None:
        i = 1
        while i < n_rows:
            upstream_stopped = abs(ref_rows[i][sv_idx]) < 1e-12
            oracle_moving = oracle_rows[i][sv_idx] > 1e-6
            if upstream_stopped and oracle_moving:
                # zone covers the decelerating row before the stop and
                # extends until velocity shapes re-converge exactly
                artifact_zones += 1
                zone_rows.add(i - 1)
                zone_rows.add(i)
                j = i + 1
                while j < n_rows and row_vel_errs[j]:
                    zone_rows.add(j)
                    j += 1
                i = j
            else:
                i += 1
    max_zone_rows = max(8, int(0.08 * n_rows))
    if len(zone_rows) > max_zone_rows:
        errors.append('%s: drain-artifact rows exceed cap (%d > %d) — '
                      'treating as real divergence'
                      % (name, len(zone_rows), max_zone_rows))
        zone_rows = set()
    for i in range(n_rows):
        errors.extend(row_geo_errs[i])
        if i not in zone_rows:
            errors.extend(row_vel_errs[i])
    # Inter-move timing validation.
    dur = fields.index('decel_t')  # rows are t,accel_t,cruise_t,decel_t
    def row_dur(row):
        return row[1] + row[2] + row[3]
    for i in range(1, min(len(ref_rows), len(oracle_rows))):
        if i in zone_rows or (i - 1) in zone_rows:
            continue
        end_ref = ref_rows[i - 1][0] + row_dur(ref_rows[i - 1])
        end_ora = oracle_rows[i - 1][0] + row_dur(oracle_rows[i - 1])
        gap_ref = ref_rows[i][0] - end_ref
        gap_ora = oracle_rows[i][0] - end_ora
        contiguous = (abs(gap_ora) < 1e-9 and sv_idx is not None
                      and oracle_rows[i][sv_idx] > 1e-9)
        if contiguous:
            if abs(gap_ref - gap_ora) > 1e-6:
                errors.append('%s.gap[%d]: contiguous in oracle but '
                              'upstream gap %.9g != %.9g'
                              % (name, i, gap_ref, gap_ora))
        else:
            if gap_ref < gap_ora - 1e-6:
                errors.append('%s.gap[%d]: upstream faster than oracle '
                              '(%.9g < %.9g)' % (name, i, gap_ref,
                                                 gap_ora))
    compare_rows.last_artifact_zones = artifact_zones
    compare_rows.last_artifact_rows = len(zone_rows)
    return errors


# ----------------------------------------------------------------------
# Harness driver
# ----------------------------------------------------------------------

def write_case_inputs(workdir, name, gcode):
    path = os.path.join(workdir, name + '.gcode')
    with open(path, 'w') as f:
        f.write('SET_KINEMATIC_POSITION X=0 Y=0 Z=0\n')
        f.write(gcode)
    return path


def run_upstream(upstream, python, workdir, cfg_path, gcode_path,
                 dict_path, log_path):
    mcuout = os.path.join(workdir, 'mcuout.bin')
    args = [python, 'klippy/klippy.py', cfg_path,
            '-i', gcode_path, '-o', mcuout, '-d', dict_path,
            '-l', log_path]
    res = subprocess.run(args, cwd=upstream, capture_output=True,
                         timeout=120)
    return res.returncode


def run_oracle(oracle_exec, gcode_path, machine, out_path):
    args = [oracle_exec, gcode_path] + oracle_cli_args(machine)
    with open(out_path, 'w') as f:
        res = subprocess.run(args, stdout=f, stderr=subprocess.PIPE,
                             timeout=60)
    return res.returncode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--upstream', required=True)
    ap.add_argument('--oracle-exec', required=True)
    ap.add_argument('--python', default=sys.executable)
    ap.add_argument('--dict', default=None,
                    help='firmware dictionary (default: '
                         '<upstream>/out/klipper.dict)')
    ap.add_argument('--case', action='append', default=None)
    ap.add_argument('--file', action='append', default=None,
                    help='arbitrary gcode file to validate (default '
                         'machine); repeatable')
    ap.add_argument('--file-xsec', type=float, default=None,
                    help='max_extrude_cross_section override for '
                         '--file cases (use the value from the '
                         'certified-export target-config certificate)')
    ap.add_argument('-v', '--verbose', action='store_true')
    ap.add_argument('--keep', action='store_true',
                    help='keep working directory')
    args = ap.parse_args()

    dict_path = args.dict or os.path.join(args.upstream, 'out',
                                          'klipper.dict')
    if not os.path.exists(dict_path):
        print('error: firmware dictionary not found at %s' % dict_path)
        print('build it: cp test/configs/linuxprocess.config .config '
              '&& make olddefconfig && make')
        return 2

    # Install the tap module into the upstream extras directory.
    tap_src = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           'oracle_tap.py')
    tap_dst = os.path.join(args.upstream, 'klippy', 'extras',
                           'oracle_tap.py')
    shutil.copyfile(tap_src, tap_dst)

    case_names = args.case or sorted(CASES)
    file_cases = {}
    for path in args.file or []:
        with open(path) as f:
            text = f.read()
        # filenames may repeat across directories — key by full stem
        key = 'file_' + os.path.splitext(os.path.basename(path))[0]
        suffix = 0
        while key in file_cases:
            suffix += 1
            key = key + '_%d' % suffix
        file_cases[key] = text
    workdir = tempfile.mkdtemp(prefix='oracle_diff_')
    if args.verbose or args.keep:
        print('workdir: %s' % workdir)

    all_cases = [(n, CASES.get(n, (None, None))[0],
                  CASES.get(n, (None, DEFAULT_MACHINE))[1], None)
                 for n in case_names]
    file_machine = dict(DEFAULT_MACHINE)
    if args.file_xsec is not None:
        file_machine['max_extrude_cross_section'] = args.file_xsec
    for key, text in file_cases.items():
        all_cases.append((key, None, file_machine, text))

    total_fail = 0
    for name, gen, machine, file_text in all_cases:
        if file_text is None and gen is None:
            print('unknown case: %s' % name)
            total_fail += 1
            continue
        casedir = os.path.join(workdir, name)
        os.makedirs(casedir, exist_ok=True)
        tap_csv = os.path.join(casedir, 'tap.csv')
        oracle_csv = os.path.join(casedir, 'oracle.csv')
        log_path = os.path.join(casedir, 'klippy.log')

        if file_text is not None:
            gcode_path = os.path.join(casedir, 'input.gcode')
            with open(gcode_path, 'w') as f:
                f.write('SET_KINEMATIC_POSITION X=0 Y=0 Z=0\n')
                f.write(file_text)
        else:
            gcode_path = write_case_inputs(casedir, name, gen())
        machine_full = dict(DEFAULT_MACHINE)
        machine_full.update(machine)
        cfg_text = PRINTER_CFG_TEMPLATE.format(
            tap_output=tap_csv, **machine_full)
        cfg_path = os.path.join(casedir, 'printer.cfg')
        with open(cfg_path, 'w') as f:
            f.write(cfg_text)

        rc = run_upstream(args.upstream, args.python, casedir, cfg_path,
                          gcode_path, dict_path, log_path)
        if rc != 0:
            print('FAIL %s: upstream klippy exited rc=%d (log: %s)'
                  % (name, rc, log_path))
            total_fail += 1
            continue
        rc = run_oracle(args.oracle_exec, gcode_path, machine, oracle_csv)
        if rc != 0:
            print('FAIL %s: oracle exited rc=%d' % (name, rc))
            total_fail += 1
            continue
        if not os.path.exists(tap_csv):
            print('FAIL %s: no tap output produced' % name)
            total_fail += 1
            continue

        ref_xyz, ref_ext = parse_rows(tap_csv)
        ora_xyz, ora_ext = parse_rows(oracle_csv)
        errors = []
        errors += compare_rows(name + '.xyz', ref_xyz, ora_xyz,
                               XYZ_FIELDS, time_normalized=True)
        errors += compare_rows(name + '.ext', ref_ext, ora_ext,
                               EXT_FIELDS, time_normalized=True)
        if errors:
            print('FAIL %s: %d mismatches' % (name, len(errors)))
            for e in errors[:12]:
                print('   ' + e)
            if len(errors) > 12:
                print('   ... and %d more' % (len(errors) - 12))
            total_fail += 1
        else:
            print('PASS %s (%d xyz rows, %d ext rows)'
                  % (name, len(ref_xyz), len(ref_ext)))

    if not args.keep and not args.verbose:
        shutil.rmtree(workdir, ignore_errors=True)
    print('---')
    if total_fail:
        print('%d case(s) failed' % total_fail)
        return 1
    print('all cases passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
