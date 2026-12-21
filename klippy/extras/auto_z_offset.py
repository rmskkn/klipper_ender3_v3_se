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
        # Offset calculation (Hight_One, Multiple_Hight, M8015)
        self.probe_section = config.get('probe_section', 'bltouch')
        self.horizontal_move_z = config.getfloat('horizontal_move_z', 5.,
                                                 above=0.)
        self.tolerance = config.getfloat('tolerance', 0.05, above=0.)
        self.thermal_offset = config.getfloat('nozzle_thermal_offset', 0.05)
        self.extra_squish = config.getfloat('extra_squish', 0.02)
        self.min_z_offset = config.getfloat('min_z_offset', 0.)
        self.max_z_offset = config.getfloat('max_z_offset', 5.,
                                            above=self.min_z_offset)
        # Nozzle cleaning on the bed (clearByBed)
        self.clean_start = config.getfloatlist('clean_start', (0., 15.),
                                               count=2)
        self.clean_end = config.getfloatlist('clean_end', (0., 60.), count=2)
        # Marlin always measures with the nozzle at 200 C, the filament
        # pulled back, and the bed at 65 C
        self.nozzle_temp = config.getfloat('nozzle_temp', 200., minval=0.)
        self.bed_temp = config.getfloat('bed_temp', 65., minval=0.)
        self.soak_time = config.getfloat('soak_time', 0., minval=0.)
        self.done_temp = config.getfloat('done_temp', 140., minval=0.)
        self.retract = config.getfloat('retract', 50., minval=0.)
        self.retract_speed = config.getfloat('retract_speed', 4., above=0.)
        self.state = 'idle'
        self.last_z_offset = None
        self.last_contact_z = None
        self.debug = False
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
        self.gcode.register_command('AUTO_Z_OFFSET',
                                    self.cmd_AUTO_Z_OFFSET,
                                    desc=self.cmd_AUTO_Z_OFFSET_help)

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
        end_z = start_z - motion.counts * count_mm
        readings = window if window is not None else self.sensor.readings()
        heights = algo.heights_at([t for t, v in readings], motion.start_time,
                                  motion.end_time, start_z, end_z)
        vals = [v - base for t, v in readings]
        if window is None:
            self._debug_trace(heights, vals, None)
            raise self.printer.command_error(
                "auto_z_offset: no contact within %.1f mm" % self.max_travel)
        index = algo.find_contact(vals)
        self._debug_trace(heights, vals, index)
        if not algo.contact_ok(vals, index, min_hold):
            raise self.printer.command_error(
                "auto_z_offset: no clean contact in the last %d readings."
                " Start at least %.2f mm above the bed, or the force rises"
                " too slowly here (check with DEBUG=1)"
                % (algo.PI_COUNT, algo.WINDOW * step_mm))
        return heights[index]

    def _debug_trace(self, heights, vals, index):
        # Marlin SHOW_MSG: the force curve of one touch. klippy.log gets
        # every reading, the console a summary for setting min_hold.
        if not self.debug or not vals:
            return
        logging.info("auto_z_offset: touch trace (z, counts above rest):\n%s",
                     "\n".join(["%.4f %d" % (z, v)
                                for z, v in zip(heights, vals)]))
        if index is None:
            self.gcode.respond_info(
                "auto_z_offset: no trigger, %d readings, highest %d counts"
                " above rest" % (len(vals), max(vals)))
            return
        after = len(vals) - 1 - index
        rise = (vals[-1] - vals[index]) / float(after) if after else 0.
        self.gcode.respond_info(
            "auto_z_offset: contact at reading %d of %d (z=%.4f), trigger"
            " %d readings later at z=%.4f, %d counts above rest, rise %.0f"
            " counts per reading, rest noise %d"
            % (index - (len(vals) - algo.PI_COUNT), algo.PI_COUNT,
               heights[index], after, heights[-1], vals[-1], rise,
               max(vals[:index + 1]) - min(vals[:index + 1])))

    def probe_times(self, pos, max_times, max_err, step_mm, min_hold,
                    max_hold):
        # ProbeAcq::probeTimes
        return algo.probe_until_agree(
            lambda: self.probe_point(pos, step_mm, min_hold, max_hold),
            max_times, max_err)

    def _set_state(self, state):
        self.state = state
        logging.info("auto_z_offset: %s", state)

    def _set_temps(self, hotend, bed, wait):
        pheaters = self.printer.lookup_object('heaters')
        heaters = [(pheaters.lookup_heater(name), temp)
                   for name, temp in (('extruder', hotend),
                                      ('heater_bed', bed))
                   if temp is not None]
        for heater, temp in heaters:
            pheaters.set_temperature(heater, temp)
        if wait:
            for heater, temp in heaters:
                pheaters.set_temperature(heater, temp, True)

    def _set_fan(self, on):
        if self.printer.lookup_object('fan', None) is not None:
            self.gcode.run_script_from_command("M106 S255" if on else "M107")

    def _extrude(self, distance):
        # In_out_feedtock_level: move the filament without printing
        toolhead = self.printer.lookup_object('toolhead')
        pos = toolhead.get_position()
        pos[3] += distance
        self._move(pos, self.retract_speed)

    def prepare_nozzle(self, bed_temp, soak_time):
        # The start of clearByBed, run for every measurement: heat the
        # nozzle and the bed off the wipe line and pull the filament back
        # so nothing oozes onto the bed during the touches. Then let the
        # bed soak, which Marlin does not do: the plate and its supports
        # keep rising for minutes after the heater reaches its target.
        # Returns True when it retracted.
        sx, sy = self.clean_start
        self._move([None, None, self.horizontal_move_z], self.lift_speed)
        self._move([sx, sy - 10., None], self.speed)
        self._set_state('heating')
        self._set_temps(self.nozzle_temp or None, bed_temp, True)
        retracted = bool(self.nozzle_temp and self.retract)
        if retracted:
            self._extrude(-self.retract)
        if soak_time:
            self._set_state('soaking')
            toolhead = self.printer.lookup_object('toolhead')
            toolhead.dwell(soak_time)
            toolhead.wait_moves()
        return retracted

    def clean_nozzle(self):
        # The rest of clearByBed: drag the nozzle along the bed 0.1 mm
        # below the touch height to wipe off what hangs on it
        sx, sy = self.clean_start
        ex, ey = self.clean_end
        self._set_state('cleaning')
        start = [sx, sy, self.horizontal_move_z]
        end = [ex, ey, self.horizontal_move_z]
        z0 = self.probe_times(start, 3, 0.2, 0.03, self.min_hold,
                              self.max_hold // 2)
        z1 = self.probe_times(end, 3, 0.2, 0.03, self.min_hold,
                              self.max_hold // 2)
        self._move([sx, sy + 3., z0], self.speed)
        self._move([ex, ey - 3., z1 - 0.1], 5.)
        self._move([ex - 10., ey - 10., z1 - 0.1], 5.)
        self.gcode.run_script_from_command("G28 Z")

    def probe_touch(self, x, y):
        # probeByTouch: toolhead Z where the bed probe triggers over (x, y)
        probe = self.printer.lookup_object('probe')
        px, py = probe.get_offsets()[:2]
        self.shake_z(self.shake_count)
        self._move([None, None, self.horizontal_move_z], self.lift_speed)
        self._move([x - px, y - py, None], self.speed)
        gcmd = self.gcode.create_gcode_command("PROBE", "PROBE",
                                               {'SAMPLES': '1'})
        session = probe.start_probe_session(gcmd)
        try:
            session.run_probe(gcmd)
            result = session.pull_probed_results()[0]
        finally:
            session.end_probe_session()
        return result.test_z

    def height_one(self, attempt):
        # Hight_One: the probe z_offset from one bed probe touch and the
        # median of three nozzle touches at the same point.
        x = self.sensor_x
        y = self.sensor_y + algo.ATTEMPT_Y_SHIFTS[attempt]
        self._set_state('measuring')
        z_touch = self.probe_touch(x, y)
        # probe_point() needs a full window of readings before the contact.
        # Marlin started at z_touch, which fails when the probe triggers
        # less than 1.28 mm above the bed, so start one window higher.
        start_z = z_touch + algo.WINDOW * self.probe_step
        presses = [self.probe_point([x, y, start_z], self.probe_step,
                                    self.min_hold, self.max_hold)
                   for i in range(3)]
        z_press = algo.median(presses) + self.thermal_offset
        offset = z_touch - z_press
        self.gcode.respond_info(
            "auto_z_offset: attempt %d at y=%.1f: probe z=%.4f nozzle z=%s"
            " offset=%.4f" % (attempt + 1, y, z_touch,
                              ",".join(["%.4f" % z for z in presses]),
                              offset))
        self._move([None, None, self.horizontal_move_z], self.lift_speed)
        if attempt < 2:
            self.gcode.run_script_from_command("G28")
        return offset

    def calibrate(self, clean, bed_temp=None, soak_time=None):
        # getZOffset() and M8015: heat the nozzle and the bed, pull the
        # filament back, soak, optionally wipe the nozzle, then probe
        # pairs until two offsets agree. Returns the probe z_offset.
        # bed_temp 0 leaves the bed as it is.
        if bed_temp is None:
            bed_temp = self.bed_temp
        if soak_time is None:
            soak_time = self.soak_time
        bed_temp = bed_temp or None
        try:
            self._set_state('homing')
            self._set_temps(None, bed_temp, False)
            self.gcode.run_script_from_command("G28")
            retracted = False
            try:
                retracted = self.prepare_nozzle(bed_temp, soak_time)
                if clean:
                    self.clean_nozzle()
                offset = algo.pick_agreeing(self.height_one, self.tolerance)
            finally:
                if retracted:
                    self._extrude(self.retract)
                if self.nozzle_temp:
                    self._set_fan(True)
                    self._set_temps(self.done_temp, None, True)
                    self._set_fan(False)
            if offset is None:
                raise self.printer.command_error(
                    "auto_z_offset: no two results agree within %.3f mm"
                    % self.tolerance)
            offset += self.extra_squish
            if not self.min_z_offset <= offset <= self.max_z_offset:
                raise self.printer.command_error(
                    "auto_z_offset: z_offset %.3f outside %.3f..%.3f"
                    % (offset, self.min_z_offset, self.max_z_offset))
        except:
            self._set_state('failed')
            raise
        self.last_z_offset = offset
        self._set_state('done')
        return offset

    def get_status(self, eventtime):
        return {'state': self.state, 'z_offset': self.last_z_offset,
                'contact_z': self.last_contact_z}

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
        self.debug = gcmd.get_int('DEBUG', 0, minval=0, maxval=1) == 1
        try:
            z = self.probe_point(pos, step, min_hold, max_hold)
        finally:
            self.debug = False
        gcmd.respond_info("auto_z_offset: nozzle touches at x=%.3f y=%.3f"
                          " z=%.4f" % (pos[0], pos[1], z))

    cmd_AUTO_Z_OFFSET_help = "Measure the probe z_offset with the gauge"
    def cmd_AUTO_Z_OFFSET(self, gcmd):
        # M8015. APPLY=1 sets a gcode offset so the new value takes effect
        # before SAVE_CONFIG and the restart.
        clean = gcmd.get_int('CLEAN_NOZZLE', 1, minval=0, maxval=1)
        apply = gcmd.get_int('APPLY', 1, minval=0, maxval=1)
        bed_temp = gcmd.get_float('BED_TEMP', self.bed_temp, minval=0.)
        soak_time = gcmd.get_float('SOAK', self.soak_time, minval=0.)
        self.debug = gcmd.get_int('DEBUG', 0, minval=0, maxval=1) == 1
        try:
            offset = self.calibrate(clean, bed_temp, soak_time)
        finally:
            self.debug = False
        self.gcode.run_script_from_command("G28")
        configfile = self.printer.lookup_object('configfile')
        configfile.set(self.probe_section, 'z_offset', "%.3f" % (offset,))
        gcmd.respond_info(
            "%s: z_offset: %.3f\n"
            "The SAVE_CONFIG command will update the printer config file\n"
            "with the above and restart the printer."
            % (self.probe_section, offset))
        if apply:
            current = self.printer.lookup_object('probe').get_offsets()[2]
            self.gcode.run_script_from_command(
                "SET_GCODE_OFFSET Z=%.3f MOVE=0" % (current - offset,))


def load_config(config):
    return AutoZOffset(config)
