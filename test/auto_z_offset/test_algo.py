# Unit tests for klippy/extras/auto_z_offset_algo.py
#
# Run from the repository root:
#   python3 -m unittest discover -s test/auto_z_offset
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, random, sys, unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import auto_z_offset_algo as algo


def descent(contact, count, slope, noise=30., seed=1):
    # One baseline-corrected reading per probe step: noise until contact,
    # then a force ramp of `slope` counts per step.
    rnd = random.Random(seed)
    return [rnd.gauss(0., noise) + max(0, i - contact) * slope
            for i in range(count)]

def first_trigger(readings, **kw):
    for i in range(len(readings)):
        if algo.check_trigger(readings[:i + 1], **kw):
            return i
    return None


class FilterTest(unittest.TestCase):
    def test_spike_filter_drops_single_spike(self):
        out = algo.spike_filter([1., 50000., 2., 3., 4., 5.])
        self.assertEqual(out, [1., 2., 2., 3., 4., 5.])

    def test_spike_filter_keeps_last_three(self):
        vals = [9., 8., 7.]
        self.assertEqual(algo.spike_filter(vals), vals)

    def test_high_pass_removes_offset(self):
        out = algo.high_pass([1000.] * 50)
        self.assertEqual(max(out), 0.)

    def test_high_pass_decays_after_step(self):
        out = algo.high_pass([0.] * 5 + [1000.] * 200)
        self.assertGreater(out[5], 900.)
        self.assertLess(out[-1], 1.)

    def test_low_pass_moves_towards_input(self):
        out = algo.low_pass([0., 100., 100.], 0.9)
        self.assertAlmostEqual(out[1], 90.)
        self.assertAlmostEqual(out[2], 99.)


class SensorTest(unittest.TestCase):
    def test_base_stats_orders_min_avg_max(self):
        lo, avg, hi = algo.base_stats(descent(1000, 16, 0., noise=200.))
        self.assertLessEqual(lo, avg)
        self.assertLessEqual(avg, hi)

    def test_sensor_ok_limits(self):
        self.assertFalse(algo.sensor_ok((10., 10., 10.)))
        self.assertTrue(algo.sensor_ok((0., 50., 500.)))
        self.assertFalse(algo.sensor_ok((0., 0., 5000.)))


class TriggerTest(unittest.TestCase):
    def test_no_trigger_on_noise(self):
        self.assertIsNone(first_trigger(descent(1000, 300, 0.)))

    def test_triggers_shortly_after_contact(self):
        readings = descent(150, 300, 800.)
        hit = first_trigger(readings)
        self.assertIsNotNone(hit)
        self.assertGreaterEqual(hit, 150)
        self.assertLess(hit, 160)

    def test_needs_full_window(self):
        # A ramp that starts at once cannot trigger before the window fills
        hit = first_trigger(descent(10, 200, 100.))
        self.assertTrue(hit is None or hit >= algo.WINDOW - 1)

    def test_max_hold_stops_early(self):
        readings = [0.] * 5 + [50000.] * 5
        self.assertEqual(first_trigger(readings, max_hold=10000), 7)

    def test_contact_index_near_true_contact(self):
        for contact in (120, 150, 181):
            readings = descent(contact, 400, 800., seed=contact)
            hit = first_trigger(readings)
            window = readings[max(0, hit + 1 - algo.WINDOW):hit + 1]
            idx = algo.find_contact(window)
            found = hit + 1 - len(window) + idx
            self.assertLessEqual(abs(found - contact), 3,
                                 "contact %d found %d" % (contact, found))
            self.assertTrue(algo.contact_ok(window, idx))

    def test_contact_rejected_when_ramp_fills_half(self):
        # Contact 25 readings into the descent: the force already rises
        # through the whole analysed half when the window fills
        readings = descent(25, 200, 800.)
        hit = first_trigger(readings)
        window = readings[hit + 1 - algo.WINDOW:hit + 1]
        self.assertFalse(algo.contact_ok(window, algo.find_contact(window)))

    def test_contact_rejected_on_short_window(self):
        self.assertFalse(algo.contact_ok([0.] * 40, 30))

    def test_slow_rise_stops_on_raw_limit(self):
        # 200 counts per reading never trips the filtered checks; the raw
        # readings stop the descent one reading past max_hold
        readings = descent(150, 400, 200.)
        hit = first_trigger(readings, max_hold=10000)
        self.assertIsNotNone(hit)
        self.assertGreater(min(readings[hit - 2:hit + 1]), 10000)
        self.assertLessEqual(readings[hit - 3], 10000 + 200)

    def test_slow_rise_contact_rejected(self):
        # The knee of a window full of pressing readings is not a contact
        readings = descent(150, 400, 200.)
        hit = first_trigger(readings, max_hold=10000)
        window = readings[hit + 1 - algo.WINDOW:hit + 1]
        self.assertFalse(algo.contact_ok(window, algo.find_contact(window)))

    def test_far_touch_contact_accepted(self):
        # 300 counts per reading triggers 10-12 readings after contact,
        # which puts the knee below Marlin's PI_COUNT*2/3
        for seed in range(20):
            readings = descent(150, 400, 300., seed=seed)
            hit = first_trigger(readings)
            window = readings[hit + 1 - algo.WINDOW:hit + 1]
            idx = algo.find_contact(window)
            half = idx - (len(window) - algo.PI_COUNT)
            self.assertLess(half, algo.PI_COUNT * 2. / 3.)
            self.assertTrue(algo.contact_ok(window, idx), "seed %d" % seed)
            self.assertLessEqual(abs(hit + 1 - len(window) + idx - 150), 2)

    def test_accepted_contacts_stay_close(self):
        # Whatever the rise, an accepted contact is at most 3 readings
        # (0.06 mm) from the true one, with noise of 100 counts
        for slope in (150., 200., 240., 260., 300., 400., 800., 2000.):
            for seed in range(30):
                contact = 120 + seed
                readings = descent(contact, 520, slope, noise=100.,
                                   seed=seed)
                hit = first_trigger(readings)
                if hit is None:
                    continue
                window = readings[max(0, hit + 1 - algo.WINDOW):hit + 1]
                idx = algo.find_contact(window)
                if algo.contact_ok(window, idx):
                    found = hit + 1 - len(window) + idx
                    self.assertLessEqual(abs(found - contact), 3,
                                         "slope %d seed %d" % (slope, seed))


class HeightTest(unittest.TestCase):
    def test_heights_interpolate_and_clamp(self):
        z = algo.heights_at([0., 1., 2., 3.], 1., 3., 2., 1.)
        self.assertEqual(z, [2., 2., 1.5, 1.])


class RepeatTest(unittest.TestCase):
    def test_probe_until_agree_single(self):
        self.assertEqual(algo.probe_until_agree(lambda: 1.5, 0, 0.1), 1.5)

    def test_probe_until_agree_retries(self):
        vals = iter([1.0, 1.5, 1.2, 1.25])
        got = algo.probe_until_agree(lambda: next(vals), 3, 0.1)
        self.assertAlmostEqual(got, 1.225)

    def test_median_of_three(self):
        self.assertEqual(algo.median([3., 1., 2.]), 2.)

    def test_pick_agreeing_first_pair(self):
        vals = [1.60, 1.62]
        got = algo.pick_agreeing(lambda a: vals[a], 0.05)
        self.assertAlmostEqual(got, 1.61)

    def test_pick_agreeing_replaces_outlier(self):
        vals = [1.60, 2.00, 1.62]
        got = algo.pick_agreeing(lambda a: vals[a], 0.05)
        self.assertAlmostEqual(got, 1.61)

    def test_pick_agreeing_fails(self):
        vals = [1.0, 2.0, 3.0, 4.0, 5.0]
        self.assertIsNone(algo.pick_agreeing(lambda a: vals[a], 0.05))


if __name__ == '__main__':
    unittest.main()
