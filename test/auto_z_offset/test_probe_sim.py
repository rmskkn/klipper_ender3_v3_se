# Simulated printer tests for klippy/extras/auto_z_offset.py
#
# A fake MCU streams HX711 readings at 80 Hz and moves Z like dirzctl.
# The bed sits at a known height, so the tests can check the measured
# contact against it.
#
# Run from the repository root:
#   python3 -m unittest discover -s test/auto_z_offset
#
# Every nozzle touch writes its DEBUG=1 trace (summary plus all 64
# readings) to $AUTO_Z_OFFSET_TRACE, by default auto_z_offset_trace.log
# in the temp directory.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections, logging, os, random, sys, tempfile, unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..',
                                'klippy'))
from extras import auto_z_offset

FREQ = 72000000.
TRACE_LOG = os.environ.get(
    'AUTO_Z_OFFSET_TRACE',
    os.path.join(tempfile.gettempdir(), 'auto_z_offset_trace.log'))
trace_handler = None


def setUpModule():
    global trace_handler
    trace_handler = logging.FileHandler(TRACE_LOG, mode='w')
    trace_handler.setFormatter(logging.Formatter('%(message)s'))
    root = logging.getLogger()
    root.addHandler(trace_handler)
    root.setLevel(logging.INFO)
    sys.stderr.write("auto_z_offset touch traces: %s\n" % (TRACE_LOG,))

def tearDownModule():
    logging.getLogger().removeHandler(trace_handler)
    trace_handler.close()


class CommandError(Exception):
    pass


class Sim:
    """Shared clock plus the fake gauge and Z driver state."""
    def __init__(self, bed_z=1.0, stiffness=40000., noise=30., seed=1):
        self.t = 0.
        self.bed_z = bed_z
        self.stiffness = stiffness      # counts per mm of nozzle travel
        self.noise = noise
        self.rnd = random.Random(seed)
        self.tool_z = 5.                # where the toolhead puts Z
        self.dz = 0.                    # offset from direct Z moves
        self.lowest_z = float('inf')    # lowest nozzle Z reached
        self.events = []                # dwells and probe touches, in order
        self.count_mm = 0.005
        self.hx = None
        self.dirz = None

    def nozzle_z(self):
        return self.tool_z + self.dz

    def advance(self, t_end):
        while self.t < t_end:
            self.t = min(t_end, self.t + 0.0005)
            self.dirz.update(self.t)
            self.hx.update(self.t)
            self.lowest_z = min(self.lowest_z, self.nozzle_z())


class FakeMCU:
    def get_constant_float(self, name):
        return FREQ

    def clock32_to_clock64(self, clock):
        return clock


class FakeHX711s:
    def __init__(self, sim):
        self.sim = sim
        self.mcu = FakeMCU()
        self.keep = 0
        self.params = []
        self.streaming = False
        self.next_t = 0.

    def query_start(self, keep, cycle_count, del_dirty=False, **kw):
        if cycle_count:
            self.keep = keep
            self.params = []
            self.streaming = True
            self.next_t = self.sim.t + 1. / 80.
        else:
            self.streaming = False

    def get_params(self):
        return list(self.params), 0

    def update(self, t):
        while self.streaming and self.next_t <= t:
            s = self.sim
            press = max(0., s.bed_z - s.nozzle_z()) * s.stiffness
            value = 1000000 + press + s.rnd.gauss(0., s.noise)
            self.params.append({'nt': int(self.next_t * FREQ),
                                'v0': int(value)})
            del self.params[:-self.keep]
            self.next_t += 1. / 80.


class FakeStepper:
    def __init__(self, sim):
        self.sim = sim

    def get_step_dist(self):
        return self.sim.count_mm / 2.

    def get_pulse_duration(self):
        return 0.000002, True


class FakeDirZCtl:
    def __init__(self, sim):
        self.sim = sim
        self.mcu = FakeMCU()
        self.steppers = [FakeStepper(sim)]
        self.reports = []
        self.active = False

    def check_and_run(self, direct, step_us, step_cnt, wait_finish=True,
                      is_ck_con=False):
        if step_cnt == 0:
            self.stop_req = True
            return
        self.reports = []
        self.active = True
        self.stop_req = False
        self.up = direct == 1
        self.period = step_us / 1000000.
        self.total = step_cnt
        self.done = 0
        self.next_t = self.sim.t + self.period

    def get_params(self):
        return list(self.reports), 0

    def update(self, t):
        while self.active and self.next_t <= t:
            self.done += 1
            sign = 1. if self.up else -1.
            self.sim.dz += sign * self.sim.count_mm
            tick = int(self.next_t * FREQ)
            if self.done == 1:
                self.reports.append({'step': self.total - 1, 'tick': tick})
            if self.done == self.total or self.stop_req:
                self.reports.append({'step': self.total - self.done,
                                     'tick': tick})
                self.active = False
            self.next_t += self.period


class FakeReactor:
    def __init__(self, sim):
        self.sim = sim

    def monotonic(self):
        return self.sim.t

    def pause(self, waketime):
        self.sim.advance(waketime)
        return waketime


class FakeToolhead:
    def __init__(self, sim):
        self.sim = sim
        self.pos = [0., 0., sim.tool_z, 0.]
        self.cleared = None

    def manual_move(self, coord, speed):
        for i, c in enumerate(coord):
            if c is not None:
                self.pos[i] = c
        self.sim.tool_z = self.pos[2]

    def wait_moves(self):
        pass

    def dwell(self, delay):
        self.sim.events.append(('dwell', delay, self.pos[3]))

    def get_position(self):
        return list(self.pos)

    def get_status(self, eventtime):
        return {'homed_axes': "xyz"}

    def get_kinematics(self):
        return self

    def clear_homing_state(self, axes):
        self.cleared = axes


class FakeHeater:
    def __init__(self, target):
        self.target = target
        self.lowest = target
        self.waits = []                 # targets waited for, in order

    def get_temp(self, eventtime):
        return 0., self.target


class FakeHeaters:
    def __init__(self):
        self.heaters = {'extruder': FakeHeater(200.),
                        'heater_bed': FakeHeater(60.)}

    def get_all_heaters(self):
        return list(self.heaters)

    def lookup_heater(self, name):
        return self.heaters[name]

    def set_temperature(self, heater, temp, wait=False):
        heater.target = temp
        heater.lowest = min(heater.lowest, temp)
        if wait:
            heater.waits.append(temp)


class FakeGCode:
    def __init__(self):
        self.commands = {}
        self.messages = []
        self.scripts = []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def respond_info(self, msg, log=True):
        self.messages.append(msg)
        logging.info(msg)

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def create_gcode_command(self, command, commandline, params):
        return FakeGCmd(params)


class FakeGCmd:
    def __init__(self, params):
        self.params = params
        self.messages = []

    def get_int(self, name, default, **kw):
        return int(self.params.get(name, default))

    def get_float(self, name, default, **kw):
        return float(self.params.get(name, default))

    def respond_info(self, msg, log=True):
        self.messages.append(msg)


ProbeResult = collections.namedtuple('probe_result', [
    'bed_x', 'bed_y', 'bed_z', 'test_x', 'test_y', 'test_z'])


class FakeProbe:
    """Bed probe that triggers with the nozzle trigger_heights[i] above
    the bed on its i-th touch (the last height repeats)."""
    def __init__(self, sim, trigger_heights):
        self.sim = sim
        self.trigger_heights = list(trigger_heights)
        self.touches = 0
        self.heaters = None             # FakeHeaters.heaters, set by printer
        self.toolhead = None            # set by printer
        self.bed_at_touch = []          # bed target at each probe touch
        self.nozzle_at_touch = []       # hotend target at each probe touch
        self.e_at_touch = []            # extruder position at each touch

    def get_offsets(self, gcmd=None):
        return -23., -14.5, 1.655

    def start_probe_session(self, gcmd):
        return self

    def run_probe(self, gcmd):
        self.bed_at_touch.append(self.heaters['heater_bed'].target)
        self.nozzle_at_touch.append(self.heaters['extruder'].target)
        self.e_at_touch.append(self.toolhead.pos[3])
        self.sim.events.append(('touch',))
        i = min(self.touches, len(self.trigger_heights) - 1)
        self.touches += 1
        self.sim.tool_z = self.sim.bed_z + self.trigger_heights[i]

    def pull_probed_results(self):
        z = self.sim.tool_z
        return [ProbeResult(0., 0., z - 1.655, 0., 0., z)]

    def end_probe_session(self):
        pass


class FakeConfigfile:
    def __init__(self):
        self.saved = {}

    def set(self, section, option, value):
        self.saved[(section, option)] = value


class FakePrinter:
    command_error = CommandError

    def __init__(self, sim, trigger_heights=(1.6,)):
        self.reactor = FakeReactor(sim)
        self.objects = {
            'hx711s': FakeHX711s(sim), 'dirzctl': FakeDirZCtl(sim),
            'toolhead': FakeToolhead(sim), 'heaters': FakeHeaters(),
            'gcode': FakeGCode(), 'probe': FakeProbe(sim, trigger_heights),
            'configfile': FakeConfigfile()}
        sim.hx = self.objects['hx711s']
        sim.dirz = self.objects['dirzctl']
        self.objects['probe'].heaters = self.objects['heaters'].heaters
        self.objects['probe'].toolhead = self.objects['toolhead']

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def register_event_handler(self, event, callback):
        pass


class FakeConfig:
    def __init__(self, printer, **values):
        self.printer = printer
        self.values = values

    def get_printer(self):
        return self.printer

    def get_name(self):
        return 'auto_z_offset'

    def _get(self, name, default, **kw):
        return self.values.get(name, default)
    get = getint = getfloat = getboolean = _get

    def getfloatlist(self, name, default, **kw):
        return self.values.get(name, default)


def make(trigger_heights=(1.6,), **sim_args):
    sim = Sim(**sim_args)
    printer = FakePrinter(sim, trigger_heights)
    azo = auto_z_offset.AutoZOffset(FakeConfig(printer))
    azo._handle_connect()
    azo.debug = True
    logging.info("-- bed_z=%.3f trigger_heights=%s stiffness=%d", sim.bed_z,
                 list(trigger_heights), sim.stiffness)
    return sim, printer, azo


class SimTest(unittest.TestCase):
    def setUp(self):
        logging.info("==== %s", self.id())


class ProbePointTest(SimTest):
    def test_finds_bed_and_returns(self):
        for bed_z in (0.6, 1.0, 1.37):
            sim, printer, azo = make(bed_z=bed_z, seed=int(bed_z * 100))
            z = azo.probe_point([25., 28., 3.], 0.02, 2000, 10000)
            self.assertLess(abs(z - bed_z), 0.03,
                            "bed %.3f measured %.4f" % (bed_z, z))
            self.assertAlmostEqual(sim.dz, 0., places=9)
            self.assertAlmostEqual(sim.tool_z, 3.)

    def test_heaters_off_then_restored(self):
        sim, printer, azo = make()
        azo.probe_point([25., 28., 3.], 0.02, 2000, 10000)
        heaters = printer.objects['heaters'].heaters
        self.assertEqual(heaters['extruder'].lowest, 0.)
        self.assertEqual(heaters['extruder'].target, 200.)
        self.assertEqual(heaters['heater_bed'].target, 60.)

    def test_no_contact_raises_and_returns(self):
        sim, printer, azo = make(bed_z=-20.)
        with self.assertRaises(CommandError):
            azo.probe_point([25., 28., 3.], 0.02, 2000, 10000)
        self.assertAlmostEqual(sim.dz, 0., places=9)

    def test_start_too_close_raises(self):
        # Contact 0.5 mm below the start is before the window fills
        sim, printer, azo = make(bed_z=2.5)
        with self.assertRaises(CommandError):
            azo.probe_point([25., 28., 3.], 0.02, 2000, 10000)
        self.assertAlmostEqual(sim.dz, 0., places=9)

    def test_slow_rise_stops_at_max_hold(self):
        # Before the raw limit, 240 counts per reading or less never
        # stopped the nozzle (up to 8 mm into the bed in this simulation),
        # and 240 per reading then returned a contact 0.86 mm too low
        for stiffness in (12000., 8000., 3000.):
            sim, printer, azo = make(bed_z=1.0, stiffness=stiffness)
            with self.assertRaises(CommandError):
                azo.probe_point([25., 28., 3.], 0.02, 2000, 10000)
            pressed = sim.bed_z - sim.lowest_z
            self.assertLess(pressed, 10000. / stiffness + 0.1,
                            "stiffness %d pressed %.3f mm"
                            % (stiffness, pressed))
            self.assertAlmostEqual(sim.dz, 0., places=9)

    def test_far_touch_accepted(self):
        # 300 and 260 counts per reading: the trigger comes 10 to 13
        # readings after contact, outside Marlin's outIndex range
        for stiffness in (15000., 13000.):
            sim, printer, azo = make(bed_z=1.0, stiffness=stiffness)
            z = azo.probe_point([25., 28., 3.], 0.02, 2000, 10000)
            self.assertLess(abs(z - 1.0), 0.02,
                            "stiffness %d measured %.4f" % (stiffness, z))

    def test_probe_times_agree(self):
        sim, printer, azo = make(bed_z=1.0)
        z = azo.probe_times([0., 15., 3.], 3, 0.2, 0.03, 2000, 5000)
        self.assertLess(abs(z - 1.0), 0.04)


class DebugTest(SimTest):
    def probe(self, debug, **sim_args):
        sim, printer, azo = make(**sim_args)
        gcmd = FakeGCmd({'DEBUG': debug})
        with self.assertLogs(level='INFO') as logs:
            logging.info("test start")
            try:
                azo.cmd_AUTO_Z_OFFSET_PROBE(gcmd)
            except CommandError:
                pass
        # assertLogs held back the records; pass them on to the trace log
        for record in logs.records:
            trace_handler.handle(record)
        return printer.objects['gcode'].messages, logs.output, azo

    def test_summary_and_trace(self):
        messages, logs, azo = self.probe(1, bed_z=1.0)
        summary = [m for m in messages if 'rise' in m]
        self.assertEqual(len(summary), 1)
        # 40000 counts/mm at 0.02 mm per reading
        rise = float(summary[0].split('rise ')[1].split()[0])
        self.assertLess(abs(rise - 800.), 80., summary[0])
        trace = [l for l in logs if 'touch trace' in l]
        self.assertEqual(len(trace), 1)
        self.assertEqual(len(trace[0].split('\n')), 1 + 64)
        self.assertFalse(azo.debug)

    def test_off_by_default(self):
        messages, logs, azo = self.probe(0, bed_z=1.0)
        self.assertFalse([m for m in messages if 'rise' in m])
        self.assertFalse([l for l in logs if 'touch trace' in l])

    def test_weak_gauge_reports_rise(self):
        # Far from the gauge: 160 counts per reading stops on the raw
        # limit, and the summary shows the slow rise
        messages, logs, azo = self.probe(1, bed_z=1.0, stiffness=8000.)
        summary = [m for m in messages if 'rise' in m]
        self.assertEqual(len(summary), 1, messages)
        rise = float(summary[0].split('rise ')[1].split()[0])
        self.assertLess(abs(rise - 160.), 30., summary[0])


class CalibrateTest(SimTest):
    # offset = trigger height - thermal offset (0.05) + extra squish (0.02)
    def test_offset_without_cleaning(self):
        sim, printer, azo = make(trigger_heights=(1.6,), bed_z=0.8)
        offset = azo.calibrate(clean=False)
        self.assertLess(abs(offset - 1.57), 0.02, "offset %.4f" % offset)
        self.assertEqual(azo.get_status(0.)['state'], 'done')
        self.assertAlmostEqual(sim.dz, 0., places=9)

    def test_outlier_replaced(self):
        sim, printer, azo = make(trigger_heights=(1.6, 2.0, 1.61), bed_z=0.8)
        offset = azo.calibrate(clean=False)
        self.assertLess(abs(offset - 1.575), 0.02, "offset %.4f" % offset)

    def test_no_agreement_fails(self):
        sim, printer, azo = make(trigger_heights=(1.0, 1.5, 2.0, 2.5, 3.0))
        with self.assertRaises(CommandError):
            azo.calibrate(clean=False)
        self.assertEqual(azo.get_status(0.)['state'], 'failed')

    def test_out_of_range_fails(self):
        sim, printer, azo = make(trigger_heights=(6.0,))
        with self.assertRaises(CommandError):
            azo.calibrate(clean=False)

    def test_cleaning_restores_filament_and_cools(self):
        sim, printer, azo = make(bed_z=0.8)
        azo.calibrate(clean=True)
        toolhead = printer.objects['toolhead']
        self.assertAlmostEqual(toolhead.pos[3], 0.)
        self.assertIn("G28 Z", printer.objects['gcode'].scripts)
        heaters = printer.objects['heaters'].heaters
        self.assertEqual(heaters['extruder'].target, 140.)

    def test_bed_heated_before_touches(self):
        # Marlin always measures on a 65 C bed, also without the wipe
        sim, printer, azo = make(bed_z=0.8)
        azo.calibrate(clean=False)
        bed = printer.objects['heaters'].heaters['heater_bed']
        self.assertEqual(bed.waits, [65.])
        self.assertEqual(set(printer.objects['probe'].bed_at_touch), {65.})
        self.assertEqual(bed.target, 65.)

    def test_bed_temp_zero_leaves_bed(self):
        sim, printer, azo = make(bed_z=0.8)
        azo.cmd_AUTO_Z_OFFSET(FakeGCmd({'CLEAN_NOZZLE': 0, 'BED_TEMP': 0,
                                        'DEBUG': 1}))
        bed = printer.objects['heaters'].heaters['heater_bed']
        self.assertEqual(bed.waits, [])
        self.assertEqual(set(printer.objects['probe'].bed_at_touch), {60.})

    def test_bed_temp_parameter_used_by_wipe(self):
        sim, printer, azo = make(bed_z=0.8)
        azo.cmd_AUTO_Z_OFFSET(FakeGCmd({'BED_TEMP': 80, 'DEBUG': 1}))
        bed = printer.objects['heaters'].heaters['heater_bed']
        self.assertEqual(bed.waits, [80.])
        self.assertEqual(set(printer.objects['probe'].bed_at_touch), {80.})

    def test_nozzle_hot_and_retracted_without_wipe(self):
        # Marlin measures with a 200 C nozzle and 50 mm of filament
        # pulled back, also when the wipe is skipped
        sim, printer, azo = make(bed_z=0.8)
        azo.calibrate(clean=False)
        probe = printer.objects['probe']
        nozzle = printer.objects['heaters'].heaters['extruder']
        self.assertEqual(nozzle.waits, [200., 140.])
        self.assertEqual(set(probe.nozzle_at_touch), {200.})
        self.assertEqual(set(probe.e_at_touch), {-50.})
        self.assertAlmostEqual(printer.objects['toolhead'].pos[3], 0.)
        self.assertNotIn("G28 Z", printer.objects['gcode'].scripts)

    def test_nozzle_temp_zero_skips_heat_and_retract(self):
        sim, printer, azo = make(bed_z=0.8)
        azo.nozzle_temp = 0.
        azo.calibrate(clean=False)
        probe = printer.objects['probe']
        nozzle = printer.objects['heaters'].heaters['extruder']
        self.assertEqual(nozzle.waits, [])
        self.assertEqual(set(probe.e_at_touch), {0.})

    def test_no_soak_by_default(self):
        sim, printer, azo = make(bed_z=0.8)
        azo.calibrate(clean=False)
        self.assertFalse([e for e in sim.events if e[0] == 'dwell'])

    def test_soak_after_heat_and_retract(self):
        sim, printer, azo = make(bed_z=0.8)
        azo.soak_time = 120.
        azo.calibrate(clean=True)
        self.assertEqual(sim.events[0], ('dwell', 120., -50.))
        self.assertEqual(len([e for e in sim.events if e[0] == 'dwell']), 1)

    def test_soak_parameter(self):
        sim, printer, azo = make(bed_z=0.8)
        azo.cmd_AUTO_Z_OFFSET(FakeGCmd({'CLEAN_NOZZLE': 0, 'SOAK': 30,
                                        'DEBUG': 1}))
        self.assertEqual(sim.events[0][:2], ('dwell', 30.))

    def test_command_saves_and_applies(self):
        sim, printer, azo = make(bed_z=0.8)
        gcmd = FakeGCmd({'CLEAN_NOZZLE': 0, 'DEBUG': 1})
        azo.cmd_AUTO_Z_OFFSET(gcmd)
        saved = printer.objects['configfile'].saved[('bltouch', 'z_offset')]
        self.assertLess(abs(float(saved) - 1.57), 0.02)
        applied = [s for s in printer.objects['gcode'].scripts
                   if s.startswith("SET_GCODE_OFFSET")]
        self.assertEqual(len(applied), 1)
        z = float(applied[0].split()[1][2:])
        self.assertAlmostEqual(z, 1.655 - float(saved), places=3)


if __name__ == '__main__':
    unittest.main()
