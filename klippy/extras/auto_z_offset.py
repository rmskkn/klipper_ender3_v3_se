# Automatic Z offset from the bed strain gauge
#
# Port of the auto Z offset ("one key height") from Creality's Ender 3
# V3 SE Marlin firmware, AutoOffset.cpp with USE_AUTOZ_TOOL_2. The signal
# processing lives in auto_z_offset_algo.py. This file holds the printer
# side: the strain gauge, the direct Z stepping and the procedure.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import auto_z_offset_algo as algo

BASE_SKIP = 16      # readings dropped before the rest level (readBase)
BASE_COUNT = 16     # readings averaged for the rest level
SHAKE_MM = 0.04     # shakeZAxis() travel each way
SHAKE_SPEED = 1.8   # mm/s, the shakeZAxis() step rate on 400 steps/mm


class PressSensor:
    """Strain gauge readings from channel 0 of [hx711s].

    Readings are (time, counts) pairs, time in seconds of the MCU clock.
    """
    def __init__(self, printer):
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.hx711s = self.mcu = None
        self.freq = 1.

    def setup(self):
        self.hx711s = self.printer.lookup_object('hx711s')
        self.mcu = self.hx711s.mcu
        self.freq = self.mcu.get_constant_float('CLOCK_FREQ')

    def start(self, keep):
        # Stream readings until stop(), keeping the newest `keep` of them
        self.hx711s.query_start(keep, 65535, del_dirty=True)

    def stop(self):
        self.hx711s.query_start(0, 0)

    def readings(self):
        params, _ = self.hx711s.get_params()
        return [(self.mcu.clock32_to_clock64(p['nt']) / self.freq, p['v0'])
                for p in params]

    def read(self, count):
        self.start(count)
        timeout = self.reactor.monotonic() + 1. + 3. * count / algo.SAMPLE_HZ
        try:
            while len(self.readings()) < count:
                now = self.reactor.monotonic()
                if now > timeout:
                    raise self.printer.command_error(
                        "auto_z_offset: no data from the strain gauge")
                self.reactor.pause(now + 0.010)
        finally:
            self.stop()
        return self.readings()[-count:]

    def read_base(self):
        # ProbeAcq::readBase: (min, avg, max) of the gauge at rest
        vals = [v for t, v in self.read(BASE_SKIP + BASE_COUNT)]
        return algo.base_stats(vals[-BASE_COUNT:])


class ZMotion:
    def __init__(self, start_time, end_time, counts):
        self.start_time = start_time
        self.end_time = end_time
        self.counts = counts


class DirectZ:
    """Z moves timed by the MCU [dirzctl] driver, outside the toolhead.

    The toolhead does not see these moves, so every move down must be
    undone with the same number of counts before the toolhead moves Z.
    One count is one step pulse pair on the Z step pin.
    """
    def __init__(self, printer):
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.dirzctl = self.mcu = None
        self.freq = 1.
        self.counts = 0

    def setup(self):
        self.dirzctl = self.printer.lookup_object('dirzctl')
        self.mcu = self.dirzctl.mcu
        self.freq = self.mcu.get_constant_float('CLOCK_FREQ')

    def count_mm(self):
        # A pin toggle is a full step when Klipper steps on both edges
        stepper = self.dirzctl.steppers[0]
        both_edges = stepper.get_pulse_duration()[1]
        return stepper.get_step_dist() * (2. if both_edges else 1.)

    def start(self, up, counts, speed):
        self.counts = counts
        step_us = max(4, int(self.count_mm() / speed * 1000000.))
        self.dirzctl.check_and_run(1 if up else 0, step_us, counts,
                                   wait_finish=False)
        return counts * step_us / 1000000.

    def stop(self):
        self.dirzctl.check_and_run(0, 0, 0, wait_finish=False)

    def finished(self):
        return len(self.dirzctl.get_params()[0]) >= 2

    def wait(self, timeout):
        # dirzctl reports once after the first count and once at the end.
        # Each report holds the counts still to go. Both reports of a short
        # move can merge into one.
        end = self.reactor.monotonic() + timeout
        while not self.finished() and self.reactor.monotonic() < end:
            self.reactor.pause(self.reactor.monotonic() + 0.005)
        params = self.dirzctl.get_params()[0]
        if not params or (len(params) == 1 and self.counts > 1
                          and params[0]['step'] == self.counts - 1):
            self.printer.lookup_object('toolhead').get_kinematics() \
                .clear_homing_state("z")
            raise self.printer.command_error(
                "auto_z_offset: no end report from dirzctl,"
                " Z must be homed again")
        first, last = params[0], params[-1]
        start_time = self.mcu.clock32_to_clock64(first['tick']) / self.freq
        end_time = self.mcu.clock32_to_clock64(last['tick']) / self.freq
        return ZMotion(start_time, end_time, self.counts - last['step'])

    def move(self, up, counts, speed):
        if counts <= 0:
            return ZMotion(0., 0., 0)
        duration = self.start(up, counts, speed)
        return self.wait(duration + 1.)


class AutoZOffset:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.min_hold = config.getint('min_hold', algo.MIN_HOLD, minval=1)
        self.max_hold = config.getint('max_hold', algo.MAX_HOLD,
                                      minval=self.min_hold)
        # Nozzle position over the gauge (AUTOZ_TOOL_X/Y)
        self.sensor_x = config.getfloat('sensor_x', 25.)
        self.sensor_y = config.getfloat('sensor_y', 28.)
        self.speed = config.getfloat('speed', 100., above=0.)
        self.lift_speed = config.getfloat('lift_speed', 5., above=0.)
        self.probe_step = config.getfloat('probe_step', 0.02, above=0.)
        self.max_travel = config.getfloat('max_travel', 10., above=0.)
        self.shake_count = config.getint('shake_count', 20, minval=0)
        self.last_contact_z = None
        self.sensor = PressSensor(self.printer)
        self.z = DirectZ(self.printer)
        self.printer.register_event_handler('klippy:connect',
                                            self._handle_connect)
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('AUTO_Z_OFFSET_READ',
                                    self.cmd_AUTO_Z_OFFSET_READ,
                                    desc=self.cmd_AUTO_Z_OFFSET_READ_help)
        self.gcode.register_command('AUTO_Z_OFFSET_PROBE',
                                    self.cmd_AUTO_Z_OFFSET_PROBE,
                                    desc=self.cmd_AUTO_Z_OFFSET_PROBE_help)

    def _handle_connect(self):
        self.sensor.setup()
        self.z.setup()

    def _pause(self, delay):
        self.reactor.pause(self.reactor.monotonic() + delay)

    def _move(self, coord, speed):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.manual_move(coord, speed)
        toolhead.wait_moves()

    def _check_homed(self):
        toolhead = self.printer.lookup_object('toolhead')
        status = toolhead.get_status(self.reactor.monotonic())
        if status['homed_axes'] != "xyz":
            raise self.printer.command_error(
                "auto_z_offset: home all axes first")

    def _heaters_off(self):
        # probePointByStep() turns both heaters off while it measures,
        # because the heater current shows up in the gauge signal
        pheaters = self.printer.lookup_object('heaters')
        now = self.reactor.monotonic()
        saved = []
        for heater in pheaters.get_all_heaters():
            heater = pheaters.lookup_heater(heater)
            saved.append((heater, heater.get_temp(now)[1]))
            pheaters.set_temperature(heater, 0.)
        return saved

    def _heaters_restore(self, saved):
        pheaters = self.printer.lookup_object('heaters')
        for heater, target in saved:
            pheaters.set_temperature(heater, target)

    def shake_z(self, times):
        # ProbeAcq::shakeZAxis: wiggle Z 0.04 mm to settle the leadscrew
        counts = max(1, int(round(SHAKE_MM / self.z.count_mm())))
        for i in range(times):
            self.z.move(True, counts, SHAKE_SPEED)
            self.z.move(False, counts, SHAKE_SPEED)

    def probe_point(self, pos, step_mm, min_hold, max_hold):
        # ProbeAcq::probePointByStep: move to pos, then lower the nozzle
        # one step per gauge reading until it touches. Returns the Z of
        # the contact and leaves the nozzle back at pos.
        self._move(pos, self.speed)
        saved = self._heaters_off()
        try:
            base = self.sensor.read_base()[1]
            self.shake_z(self.shake_count)
            z = self._descend(pos[2], step_mm, min_hold, max_hold, base)
        finally:
            self._heaters_restore(saved)
        self.last_contact_z = z
        return z

    def _descend(self, start_z, step_mm, min_hold, max_hold, base):
        count_mm = self.z.count_mm()
        self.sensor.start(algo.WINDOW)
        duration = self.z.start(False, int(self.max_travel / count_mm),
                                step_mm * algo.SAMPLE_HZ)
        window = None
        try:
            while not self.z.finished():
                self._pause(0.005)
                readings = self.sensor.readings()
                vals = [v - base for t, v in readings]
                if algo.check_trigger(vals, min_hold, max_hold):
                    window = readings
                    break
        finally:
            self.z.stop()
            self.sensor.stop()
            motion = self.z.wait(duration + 1.)
            self.z.move(True, motion.counts, self.lift_speed)
        if window is None:
            raise self.printer.command_error(
                "auto_z_offset: no contact within %.1f mm" % self.max_travel)
        vals = [v - base for t, v in window]
        index = algo.find_contact(vals)
        if not algo.contact_ok(len(vals), index):
            raise self.printer.command_error(
                "auto_z_offset: no clean contact in the last %d readings,"
                " start at least %.2f mm above the bed"
                % (algo.PI_COUNT, algo.WINDOW * step_mm))
        end_z = start_z - motion.counts * count_mm
        heights = algo.heights_at([t for t, v in window], motion.start_time,
                                  motion.end_time, start_z, end_z)
        return heights[index]

    def probe_times(self, pos, max_times, max_err, step_mm, min_hold,
                    max_hold):
        # ProbeAcq::probeTimes
        return algo.probe_until_agree(
            lambda: self.probe_point(pos, step_mm, min_hold, max_hold),
            max_times, max_err)

    cmd_AUTO_Z_OFFSET_READ_help = "Read the bed strain gauge"
    def cmd_AUTO_Z_OFFSET_READ(self, gcmd):
        # G212 H: print raw readings, then the rest level and its health
        count = gcmd.get_int('COUNT', 16, minval=1, maxval=1000)
        readings = self.sensor.read(count)
        lines = []
        last_time = readings[0][0]
        for t, v in readings:
            lines.append("dt=%.1fms counts=%d" % ((t - last_time) * 1000., v))
            last_time = t
        gcmd.respond_info("\n".join(lines))
        stats = self.sensor.read_base()
        state = "ok" if algo.sensor_ok(stats, self.min_hold) else "FAULT"
        gcmd.respond_info("rest min=%d avg=%d max=%d spread=%d: %s"
                          % (stats[0], stats[1], stats[2],
                             stats[2] - stats[0], state))
        logging.info("auto_z_offset: rest %s %s", stats, state)

    cmd_AUTO_Z_OFFSET_PROBE_help = "Touch the bed once with the nozzle"
    def cmd_AUTO_Z_OFFSET_PROBE(self, gcmd):
        # G212 K: one nozzle touch, by default over the gauge from Z=3
        self._check_homed()
        pos = [gcmd.get_float('X', self.sensor_x),
               gcmd.get_float('Y', self.sensor_y),
               gcmd.get_float('Z', 3., above=0.)]
        step = gcmd.get_float('STEP', self.probe_step, above=0.)
        min_hold = gcmd.get_int('MIN_HOLD', self.min_hold, minval=1)
        max_hold = gcmd.get_int('MAX_HOLD', self.max_hold, minval=min_hold)
        z = self.probe_point(pos, step, min_hold, max_hold)
        gcmd.respond_info("auto_z_offset: nozzle touches at x=%.3f y=%.3f"
                          " z=%.4f" % (pos[0], pos[1], z))


def load_config(config):
    return AutoZOffset(config)
