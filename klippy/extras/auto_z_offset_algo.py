# Strain gauge signal processing for the automatic Z offset
#
# Port of AutoOffset.cpp from Creality's Ender 3 V3 SE Marlin firmware
# (USE_AUTOZ_TOOL_2, author Wang Yulong). Pure functions only, so the
# host code and the unit tests share one implementation.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

PI_COUNT = 32           # samples in the analysed half of the window
WINDOW = 2 * PI_COUNT   # samples kept while the nozzle descends
SAMPLE_HZ = 80.         # HX711 output rate with RATE pulled high
RC_CUT_HZ = 1.          # high-pass cut-off (RC_CUTE_FRQ)
LOWPASS_K = 0.9         # weight of the new sample (LFILTER_K1_NEW)
MIN_HOLD = 2000         # counts the contact must exceed
MAX_HOLD = 10000        # counts that stop the descent unconditionally
SENSOR_MIN_NOISE = 100  # a live HX711 shows at least this much spread
MIN_CONTACT_INDEX = PI_COUNT // 4  # earliest knee in the analysed half
# Y shift of the press point for each Multiple_Hight() attempt. Marlin
# subtracts from the same position every time, so the shifts add up.
ATTEMPT_Y_SHIFTS = (0., -5., -5., -10., -20.)


def spike_filter(vals):
    # Filters::tFilter: replace each value by the smallest magnitude of
    # itself and the next two. The last three values pass through.
    out = list(vals)
    for i in range(len(vals) - 3):
        m = vals[i] if abs(vals[i]) < abs(vals[i + 1]) else vals[i + 1]
        out[i] = m if abs(m) < abs(vals[i + 2]) else vals[i + 2]
    return out

def high_pass(vals, cut_hz=RC_CUT_HZ, sample_hz=SAMPLE_HZ):
    # Filters::hFilter: first order RC high-pass, output as magnitude.
    # Removes slow drift from temperature and cable pull.
    rc = 1. / (2. * math.pi * cut_hz)
    coff = rc / (rc + 1. / sample_hz)
    out = []
    vi_prev = vals[0] if vals else 0.
    vo = 0.
    for vi in vals:
        vo = (vi - vi_prev + vo) * coff
        vi_prev = vi
        out.append(abs(vo))
    return out

def low_pass(vals, k_new=LOWPASS_K):
    # Filters::lFilter: first order low-pass.
    out = list(vals)
    for i in range(1, len(out)):
        out[i] = out[i - 1] * (1. - k_new) + out[i] * k_new
    return out

def _probe_filter(vals):
    return low_pass(high_pass(spike_filter(vals)))

def base_stats(vals):
    # ProbeAcq::readBase: (min, avg, max) of the filtered rest readings.
    v = low_pass(spike_filter(vals))
    return min(v), sum(v) / len(v), max(v)

def sensor_ok(stats, min_hold=MIN_HOLD):
    # ProbeAcq::checHx711: a stuck sensor shows no noise, a loaded or
    # broken one shows more spread than a contact would.
    spread = abs(stats[2] - stats[0])
    return SENSOR_MIN_NOISE <= spread <= min_hold

def check_trigger(window, min_hold=MIN_HOLD, max_hold=MAX_HOLD):
    # ProbeAcq::checkTrigger. window holds baseline-corrected readings,
    # oldest first, one per probe step. Returns True when the nozzle
    # touches or the force exceeds max_hold.
    window = list(window[-WINDOW:])
    padded = [0.] * (WINDOW - len(window)) + window
    v = _probe_filter(padded)[PI_COUNT:]
    if abs(v[-1]) > max_hold and abs(v[-2]) > max_hold \
       and abs(v[-3]) > max_hold:
        return True
    # The same limit on the readings themselves. Marlin names an unfiltered
    # value for this check (unfitDifVal) but tests the high-passed one,
    # which levels off on a slow force rise and then never reaches
    # max_hold, so the nozzle kept pressing.
    if len(window) >= 3 and min([abs(x) for x in window[-3:]]) > max_hold:
        return True
    if len(window) < WINDOW:
        return False
    # The last three readings rise and top every earlier one
    if not (v[-1] > v[-2] > v[-3]) or v[-3] < max(v[:-3]):
        return False
    # Every earlier point lies well below the line to the newest one,
    # which rejects slow ramps and noise.
    lo, hi = min(v), max(v)
    f = [(x - lo) / (hi - lo) for x in v]
    for i in range(PI_COUNT - 1):
        if (f[-1] - f[i]) / ((PI_COUNT - i) / float(PI_COUNT)) < 0.8:
            return False
    return (v[-1] > min_hold and v[-2] > min_hold / 2.
            and v[-3] > min_hold / 3.)

def find_contact(window):
    # ProbeAcq::calMinZ: index (into window) of the knee where the force
    # starts to rise. Normalise the analysed half, rotate it so its first
    # and last points level out, and take the lowest point. Marlin keeps
    # the last index on ties.
    window = list(window[-WINDOW:])
    pad = WINDOW - len(window)
    v = _probe_filter([0.] * pad + window)[PI_COUNT:]
    lo, hi = min(v), max(v)
    if hi == lo:
        return len(window) - 1
    n = [(x - lo) / (hi - lo) for x in v]
    angle = math.atan((n[-1] - n[0]) / PI_COUNT)
    s, c = math.sin(-angle), math.cos(-angle)
    rotated = [i * s + x * c for i, x in enumerate(n)]
    best = 0
    for i, x in enumerate(rotated):
        if x <= rotated[best]:
            best = i
    return max(0, PI_COUNT + best - pad)

def contact_ok(window, index, min_hold=MIN_HOLD):
    # Marlin documents ProbeAcq::outIndex as valid only inside
    # (PI_COUNT*2/3, PI_COUNT-1) of the analysed half, but never checks
    # it. A slow force rise (a touch far from the gauge) triggers 10 or
    # more readings after contact, which puts a correct knee as low as 13.
    # So accept the knee from PI_COUNT/4 on, but require every analysed
    # reading up to and including it to be at rest (below min_hold / 2).
    # That rejects a window that was not full, a force that already rose
    # before the analysed half, and a knee that landed on pressing
    # readings.
    start = len(window) - PI_COUNT
    half = index - start
    return (len(window) >= WINDOW
            and MIN_CONTACT_INDEX <= half < PI_COUNT - 1
            and max([abs(x) for x in window[start:index + 1]])
                < min_hold / 2.)

def heights_at(times, start_time, end_time, start_z, end_z):
    # Nozzle Z for each sample time of a constant speed descent.
    span = end_time - start_time
    out = []
    for t in times:
        frac = 0. if span <= 0. else (t - start_time) / span
        frac = min(1., max(0., frac))
        out.append(start_z + (end_z - start_z) * frac)
    return out

def probe_until_agree(measure, max_times, max_err):
    # ProbeAcq::probeTimes: probe in pairs until two results agree within
    # max_err, at most max_times pairs. max_times <= 0 probes once.
    if max_times <= 0:
        return measure()
    a = b = 0.
    for i in range(max_times):
        a = measure()
        b = measure()
        if abs(a - b) <= max_err:
            break
    return (a + b) / 2.

def median(vals):
    # probeByPress() sorts three results and keeps the middle one
    return sorted(vals)[len(vals) // 2]

def pick_agreeing(measure, tolerance, attempts=len(ATTEMPT_Y_SHIFTS)):
    # Multiple_Hight: measure(attempt) twice, then keep measuring until a
    # new result agrees with one of the two kept results. Returns their
    # mean, or None when no pair agrees. Marlin returned 0 on failure and
    # accepted it as a valid offset.
    vals = [measure(0), measure(1)]
    if abs(abs(vals[0]) - abs(vals[1])) <= tolerance:
        return sum(vals) / 2.
    for attempt in range(2, attempts):
        v = measure(attempt)
        d0 = abs(abs(v) - abs(vals[0]))
        d1 = abs(abs(v) - abs(vals[1]))
        if d0 > tolerance and d1 > tolerance:
            continue
        if d0 <= tolerance:
            vals[1] = v
        else:
            vals[0] = v
        return sum(vals) / 2.
    return None
