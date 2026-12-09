"""Check a Recording against an interface contract (no ROS imports)."""

from collections import Counter, defaultdict
from dataclasses import dataclass

from mbot_sim_tools.geometry import quaternion_angle
from mbot_sim_tools.stats import count_non_increasing, rate_stats
import numpy as np

PASS, FAIL, WARN, SKIP = 'PASS', 'FAIL', 'WARN', 'SKIP'


@dataclass(frozen=True)
class Check:
    """One row of the result table."""

    name: str
    expected: str
    measured: str
    status: str


def _g(x):
    return f'{x:.4g}'


def _band(b):
    lo, hi = b['min'], b['max']
    return f'[{_g(lo)}, {_g(hi)}]'


def _in_band(x, b):
    return b['min'] <= x <= b['max']


def _status(ok):
    return PASS if ok else FAIL


def _frames(key):
    frame_id, child = key
    return f'{frame_id} -> {child}' if child is not None else frame_id


def check_recording(contract, rec):
    """Return the list of Check results of rec against contract."""
    checks = []
    for topic, spec in contract['topics'].items():
        checks += _topic_checks(topic, spec, rec)
    checks += _tf_checks(contract.get('tf', {}), rec)
    return checks


def passed(checks):
    return all(c.status != FAIL for c in checks)


def format_table(checks):
    rows = [('CHECK', 'EXPECTED', 'MEASURED', 'RESULT')]
    rows += [(c.name, c.expected, c.measured, c.status) for c in checks]
    widths = [max(len(r[i]) for r in rows) for i in range(4)]
    lines = ['  '.join(cell.ljust(w) for cell, w in zip(r, widths)).rstrip() for r in rows]
    lines.insert(1, '  '.join('-' * w for w in widths))
    counts = Counter(c.status for c in checks)
    summary = ', '.join(f'{counts[s]} {s}' for s in (PASS, FAIL, WARN, SKIP) if counts[s])
    lines += ['', f'CONTRACT {PASS if passed(checks) else FAIL} ({summary})']
    return '\n'.join(lines)


def _topic_checks(topic, spec, rec):
    out = []
    pubs = rec.publishers.get(topic, [])
    types = sorted({p.msg_type for p in pubs})
    out.append(Check(f'{topic} type', spec['type'], ', '.join(types) or 'no publisher',
                     _status(types == [spec['type']])))

    want_qos = ', '.join((spec['reliability'], spec['durability']))
    got_qos = sorted({f'{p.reliability}, {p.durability}' for p in pubs})
    out.append(Check(f'{topic} QoS', want_qos, ' | '.join(got_qos) or 'no publisher',
                     _status(got_qos == [want_qos])))

    if 'publishers' in spec:
        nodes = ', '.join(p.node for p in pubs if p.node)
        measured = f'{len(pubs)} ({nodes})' if nodes else str(len(pubs))
        out.append(Check(f'{topic} publishers', str(spec['publishers']), measured,
                         _status(len(pubs) == spec['publishers'])))

    n = len(rec.recv.get(topic, []))
    out.append(Check(f'{topic} messages', '> 0', str(n), _status(n > 0)))
    if n == 0:
        return out

    if 'rate_hz' in spec:
        # Header stamps give the publisher's rate. Receive times also carry the
        # checker's own scheduling, which bunches messages on a busy host.
        rate = rate_stats(rec.stamps.get(topic) or rec.recv[topic])
        hz = rate.mean_hz if rate else 0.0
        out.append(Check(f'{topic} rate [Hz]', _band(spec['rate_hz']), _g(hz),
                         _status(_in_band(hz, spec['rate_hz']))))

    if 'frame_id' in spec:
        want = (spec['frame_id'], spec.get('child_frame_id'))
        got = rec.frames.get(topic, {})
        out.append(Check(f'{topic} frame_id', _frames(want),
                         ', '.join(_frames(k) for k in got) or 'none',
                         _status(set(got) == {want})))

    if spec.get('zero_covariance'):
        bad = rec.nonzero_covariance[topic]
        out.append(Check(f'{topic} covariance', 'all zero',
                         f'{bad} of {n} non-zero' if bad else 'all zero', _status(bad == 0)))

    if 'scan' in spec:
        out += _scan_checks(topic, spec['scan'], rec.scans)
    if 'accel_z' in spec:
        out += _accel_checks(topic, spec['accel_z'], rec.accel_z)
    return out


def _worst(values, target):
    return max(values, key=lambda v: abs(v - target))


def _scan_checks(topic, spec, scans):
    out = []
    if not scans:
        return [Check(f'{topic} fields', 'LaserScan samples', 'none', FAIL)]
    n = spec['num_beams']
    for field, want in (('num_ranges', n), ('num_intensities', spec['num_intensities'])):
        got = sorted({getattr(s, field) for s in scans})
        out.append(Check(f'{topic} {field}', str(want), ', '.join(map(str, got)),
                         _status(got == [want])))

    for field, tol_key in (('angle_min', 'angle_tolerance'), ('angle_max', 'angle_tolerance'),
                           ('angle_increment', 'angle_tolerance'),
                           ('range_min', 'range_tolerance'), ('range_max', 'range_tolerance')):
        want, tol = spec[field], spec[tol_key]
        worst = _worst([getattr(s, field) for s in scans], want)
        out.append(Check(f'{topic} {field}', f'{want:.7g} +- {tol:g}', f'{worst:.7g}',
                         _status(abs(worst - want) <= tol)))

    if 'no_return_value' in spec:
        total = sum(s.num_ranges for s in scans)
        invalid = sum(s.num_invalid for s in scans)
        no_return = sum(s.num_no_return for s in scans) / max(total, 1)
        out.append(Check(f'{topic} no-return beams', '+inf, finite in [range_min, range_max]',
                         f'{no_return:.1%} +inf, {invalid} invalid', _status(invalid == 0)))

    for field, key in (('scan_time', 'scan_time'), ('time_increment', 'time_increment'),
                       ('receive_lag', 'receive_lag_s')):
        if key in spec:
            median = float(np.median([getattr(s, field) for s in scans]))
            out.append(Check(f'{topic} {key} median', _band(spec[key]), _g(median),
                             _status(_in_band(median, spec[key]))))

    if spec.get('time_increment_is_scan_time_over_n_minus_1'):
        err = max(abs(s.time_increment * (s.num_ranges - 1) - s.scan_time)
                  / max(abs(s.scan_time), 1e-12) for s in scans)
        out.append(Check(f'{topic} time_increment relation', 'scan_time / (N - 1)',
                         f'max rel. error {err:.2g}', _status(err <= 1e-3)))
    return out


def _accel_checks(topic, spec, accel_z):
    median = float(np.median(accel_z))
    sign = spec['sign']
    ok = np.sign(median) == sign and _in_band(median, spec)
    return [Check(f'{topic} accel z median [m/s^2]', f'sign {sign:+d}, {_band(spec)}',
                  _g(median), _status(ok))]


def _tf_checks(spec, rec):
    out = []
    expected = set()
    for e in spec.get('dynamic', []):
        key = (e['parent'], e['child'])
        expected.add(key)
        name = 'tf {} -> {}'.format(*key)
        band = e['rate_hz']
        samples = rec.edges.get(key)
        rate = rate_stats(samples.stamps) if samples else None
        hz = rate.mean_hz if rate else 0.0
        out.append(Check(f'{name} rate [Hz]', _band(band), _g(hz), _status(_in_band(hz, band))))
        if e.get('single_publisher'):
            # A second publisher of the edge shows up as stamps going back or
            # repeating, or as a rate above the band.
            steps = count_non_increasing(samples.stamps) if samples else 0
            hz_max = band['max']
            ok = rate is not None and steps == 0 and hz <= hz_max
            out.append(Check(f'{name} single publisher', f'stamps increase, rate <= {_g(hz_max)}',
                             f'{steps} non-increasing stamps', _status(ok)))

    tol = spec.get('static_tolerance', 1e-3)
    for e in spec.get('static', []):
        key = (e['parent'], e['child'])
        name = 'tf_static {} -> {}'.format(*key)
        got = rec.static_edges.get(key)
        if got is None:
            out.append(Check(name, 'present', 'missing', FAIL))
            continue
        dxyz = max(abs(a - b) for a, b in zip(got.translation, e['translation']))
        drot = quaternion_angle(got.rotation, e['rotation'])
        out.append(Check(name, f'xyz, rotation within {tol:g}',
                         f'dxyz {dxyz:.2g} m, drot {drot:.2g} rad',
                         _status(dxyz <= tol and drot <= tol)))

    excluded = {tuple(e) for e in spec.get('excluded_edges', [])}
    extra = sorted(k for k in rec.edges if k not in expected and k not in excluded)
    if extra:
        out.append(Check('tf extra dynamic edges', 'none',
                         ', '.join(f'{p} -> {c}' for p, c in extra), WARN))

    parents = defaultdict(set)
    for parent, child in list(rec.edges) + list(rec.static_edges):
        parents[child].add(parent)
    conflicts = [child + ' <- ' + '/'.join(sorted(p))
                 for child, p in sorted(parents.items()) if len(p) > 1]
    out.append(Check('tf tree', 'one parent per frame', ', '.join(conflicts) or 'ok',
                     _status(not conflicts)))
    return out
