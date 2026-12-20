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
        self.sensor = PressSensor(self.printer)
        self.z = DirectZ(self.printer)
        self.printer.register_event_handler('klippy:connect',
                                            self._handle_connect)
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('AUTO_Z_OFFSET_READ',
                                    self.cmd_AUTO_Z_OFFSET_READ,
                                    desc=self.cmd_AUTO_Z_OFFSET_READ_help)

    def _handle_connect(self):
        self.sensor.setup()
        self.z.setup()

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


def load_config(config):
    return AutoZOffset(config)
