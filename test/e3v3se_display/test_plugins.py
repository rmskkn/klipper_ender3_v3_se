# Tests for the remote plugin endpoint of klippy/extras/e3v3se_display.py
# and the Python client in scripts/e3v3se_display_plugin.py
#
# A fake API socket server feeds requests through webhooks.WebRequest into
# the display's handler; the demo client runs as a real subprocess.
#
# Run from the repository root, in the klippy Python environment
# (scripts/klippy-requirements.txt):
#   python3 -m unittest discover -s test/e3v3se_display
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, subprocess, sys, threading, time, unittest

import gcode
from fakes import (ROOT, ApiServer, RawClient, Status, key, make_display,
                   wait_for)
import e3v3se_display_plugin as sdk

CLIENT = os.path.join(ROOT, 'scripts', 'e3v3se_display_plugin.py')
BUTTON = {'type': 'button', 'label': 'b', 'gcode': 'G28'}


class PluginTest(unittest.TestCase):
    def setUp(self):
        self.objects = {'extruder': Status(temperature=25.0),
                        'heater_bed': Status(temperature=24.0),
                        'print_stats': Status(state='standby')}
        self.d = d = make_display(macros=1, objects=self.objects)
        self.server = ApiServer({
            'e3v3se_display/plugin': d._wh_plugin,
            'gcode/script': lambda wr: d.gcode.run_script(wr.get_str('script')),
        })
        self.lock = self.server.lock
        self.client = None
        self.raw = []
        d.Goto_Misc_Menu()

    def tearDown(self):
        self.stop_client()
        for raw in self.raw:
            raw.close()
        self.server.close()
        self.assertEqual(self.server.shutdowns, [])

    # Helpers

    def start_client(self):
        self.client_output = []
        self.client = subprocess.Popen([sys.executable, '-u', CLIENT, self.server.path],
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       text=True)
        self.reader = threading.Thread(target=lambda out=self.client_output, pipe=self.client.stdout:
                                       out.extend(pipe), daemon=True)
        self.reader.start()
        self.wait(lambda: 'demo' in self.d.plugins, 'demo plugin')

    def stop_client(self):
        if self.client is not None:
            self.client.terminate()
            self.client.wait()
            self.reader.join(2.)
            self.client.stdout.close()
            self.client = None

    def log(self):
        return ''.join(self.client_output)

    def raw_client(self):
        raw = RawClient(self.server.path)
        self.raw.append(raw)
        return raw

    def wait(self, cond, what):
        wait_for(self.lock, cond, what)

    def key(self, state, times=1):
        key(self.d, state, times, self.lock)

    def tick(self):
        # The plugin part of EachMomentUpdate
        with self.lock:
            d = self.d
            d.Check_Plugins()
            if d.checkkey == d.PluginScreen:
                d.Refresh_Plugin_Screen()
            d.Refresh_Attached()
            d.Report_Screen()

    def wait_gone(self):
        # Let the server notice the closed connections, then drop the plugins
        time.sleep(0.2)
        self.tick()

    def title(self):
        return self.d.plugin_stack[-1]['title'] if self.d.plugin_stack else None

    def rows(self):
        return [item['label'] for _, item in self.d.plugin_rows]

    def labels(self):
        with self.lock:
            return self.d.lcd.labels(self.d.LBLX)

    def values(self):
        with self.lock:
            return [s.strip() for s in self.d.lcd.labels(self.d.PLUGIN_VALUE_X)]

    def set_state(self, state):
        self.objects['print_stats'].fields['state'] = state

    def open_demo(self):
        self.start_client()
        self.wait(lambda: self.labels()[-4:] == ['Bed mesh', 'Calibrate mesh',
                                                 'Plugin demo', 'Macro 0'], 'Misc entry')
        self.key(self.d.ENCODER_DIFF_CW, 3)
        self.key(self.d.ENCODER_DIFF_ENTER)

    # Tests

    def test_client_builds_a_valid_description(self):
        desc = sdk.demo_plugin().description()
        self.d._check_plugin(gcode.CommandError, desc)
        filament = [i for i in desc['items'] if i['label'] == 'Filament'][0]
        self.assertEqual(filament['type'], 'menu')
        self.assertEqual(len(filament['items']), 4)
        self.assertEqual(sorted(desc['attach']), ['control', 'prepare', 'tune'])
        self.assertEqual(desc['attach']['tune'][0]['show_if'],
                         {'object': 'print_stats', 'field': 'state', 'in': ['printing']})
        for bad in ({}, {'gcode': 'G28', 'on_click': print}):
            with self.assertRaises(ValueError):
                sdk.Plugin('t', 'T').button('b', **bad)

    def test_misc_menu_rows_values_and_show_if(self):
        d = self.d
        self.open_demo()
        self.wait(lambda: "'screen': 'misc'" in self.log(), 'first screen event')
        self.assertEqual(self.title(), 'Plugin demo')
        self.assertEqual(self.rows(), ['Remote plugin', 'Nozzle', 'Bed', 'State', 'Preheat PLA',
                                       'Cool down', 'Speed %', 'Filament', 'Host'])
        d.lcd.save('plugin_root')
        # A state change hides a row and lays the menu out again
        self.set_state('printing')
        self.tick()
        self.assertNotIn('Preheat PLA', self.rows())
        self.set_state('standby')
        self.tick()
        self.assertIn('Preheat PLA', self.rows())
        # Values redraw only when their text changes
        self.objects['extruder'].fields['temperature'] = 210.04
        d.lcd.texts.clear()
        self.tick()
        self.assertEqual(self.values(), ['210.0 C'])
        d.lcd.texts.clear()
        self.tick()
        self.assertEqual(self.values(), [])

    def test_number_edit_applies_gcode(self):
        d = self.d
        self.open_demo()
        self.key(d.ENCODER_DIFF_CW, 7)  # Speed %
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.plugin_edit, 6)
        self.key(d.ENCODER_DIFF_CW, 2)
        self.key(d.ENCODER_DIFF_FAST_CCW)
        self.key(d.ENCODER_DIFF_CW, 30)  # Clamped to max 200
        self.assertEqual(d.plugin_rows[6][1]['value'], 200)
        self.key(d.ENCODER_DIFF_CCW, 9)
        d.lcd.save('plugin_editing')
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertIsNone(d.plugin_edit)
        self.assertEqual(d.gcode.scripts[-1], 'M220 S110')

    def test_submenus_actions_and_screen_events(self):
        d = self.d
        self.open_demo()
        self.key(d.ENCODER_DIFF_CW, 8)  # Filament
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual(self.title(), 'Filament')
        self.assertEqual(self.rows(), ['Nozzle', 'Heat 200 C', 'Load 50 mm', 'Unload 50 mm'])
        d.lcd.save('plugin_filament')
        self.key(d.ENCODER_DIFF_CW, 3)
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.gcode.scripts[-1], 'M83\nG1 E50 F300')
        self.key(d.ENCODER_DIFF_CCW, 3)
        self.key(d.ENCODER_DIFF_ENTER)  # Back goes up one level
        self.assertEqual(self.title(), 'Plugin demo')
        self.key(d.ENCODER_DIFF_CW, 9)  # Host
        self.key(d.ENCODER_DIFF_ENTER)
        self.key(d.ENCODER_DIFF_CW)
        self.key(d.ENCODER_DIFF_ENTER)  # Ping host: the client answers with M117
        self.wait(lambda: d.gcode.scripts[-1:] == ['M117 pong from the plugin host'], 'ping')
        self.assertEqual(d.checkkey, d.MessagePopup)
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual((d.checkkey, self.title()), (d.PluginScreen, 'Host'))
        self.key(d.ENCODER_DIFF_CW, 2)  # Send to host: a number with an action
        self.key(d.ENCODER_DIFF_ENTER)
        self.key(d.ENCODER_DIFF_CCW, 2)
        self.key(d.ENCODER_DIFF_ENTER)
        self.wait(lambda: d.gcode.scripts[-1:] == ['M117 host got 3'], 'number action')
        self.key(d.ENCODER_DIFF_ENTER)
        self.key(d.ENCODER_DIFF_LONG_ENTER)  # Out of every level at once
        self.assertEqual((d.checkkey, d.plugin_stack), (d.Misc, []))
        self.wait(lambda: "'title': 'Filament'" in self.log()
                  and "'title': 'Host'" in self.log(), 'screen events')
        self.assertIn("'action': 'action0'", self.log())

    def test_prepare_and_control_rows(self):
        d = self.d
        self.start_client()
        with self.lock:
            d.Goto_Builtin_Menu('prepare')
        self.assertEqual(d.Attached_Count('prepare'), 1)
        d.lcd.texts.clear()
        self.key(d.ENCODER_DIFF_CW, 8)  # After Cooldown, scrolled into view
        self.assertEqual(d.select_prepare.now, d.PREPARE_PLUGIN)
        self.assertIn('Filament', self.labels())
        d.lcd.save('plugin_prepare')
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual((d.checkkey, self.title()), (d.PluginScreen, 'Filament'))
        self.key(d.ENCODER_DIFF_ENTER)  # Back leaves to Prepare
        self.assertEqual((d.checkkey, d.plugin_stack), (d.Prepare, []))

        with self.lock:
            d.Goto_Builtin_Menu('control')
        self.key(d.ENCODER_DIFF_CW, 4)
        self.assertEqual(d.select_control.now, d.CONTROL_PLUGIN)
        d.lcd.save('plugin_control')
        self.key(d.ENCODER_DIFF_ENTER)  # A button runs in place
        self.wait(lambda: d.gcode.scripts[-1:] == ['M117 pong from the plugin host']
                  and d.checkkey == d.MessagePopup, 'control ping')
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.checkkey, d.Control)

    def test_tune_row_follows_show_if_and_is_shared(self):
        d = self.d
        self.start_client()
        self.set_state('printing')
        with self.lock:
            d.Goto_Builtin_Menu('tune')
        self.assertIn('Pause', self.labels())
        d.lcd.save('plugin_tune')
        self.key(d.ENCODER_DIFF_CW, 5)
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.gcode.scripts[-1], 'PAUSE')
        self.set_state('paused')
        d.lcd.texts.clear()
        self.tick()
        self.assertEqual(self.labels(), ['Resume'])
        # A second plugin: both rows share one "Plugins" row
        other = self.raw_client()
        r = other.call('e3v3se_display/plugin', response_template={'method': 'ev'}, plugin={
            'name': 'other', 'label': 'Other',
            'attach': {'tune': [{'type': 'button', 'label': 'Beep', 'action': 'beep'}]}})
        self.assertIn('result', r)
        self.assertEqual(d.checkkey, d.Tune)
        self.assertIn('Plugins', self.labels())
        d.lcd.save('plugin_tune_shared')
        self.key(d.ENCODER_DIFF_CW, 5)
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual((self.title(), self.rows()), ('Plugins', ['Resume', 'Beep']))
        d.lcd.save('plugin_shared_menu')
        self.key(d.ENCODER_DIFF_CW, 2)
        self.key(d.ENCODER_DIFF_ENTER)  # Beep goes to its own client only
        events = other.drain()
        self.assertIn({'event': 'action', 'action': 'beep', 'value': None}, events)
        self.assertEqual(events[0]['event'], 'screen')
        # A new description keeps the open menu until it closes
        r = other.call('e3v3se_display/plugin', response_template={'method': 'ev'}, plugin={
            'name': 'other', 'label': 'Other',
            'attach': {'tune': [{'type': 'button', 'label': 'Beep twice', 'action': 'beep'}]}})
        self.assertIn('result', r)
        self.assertEqual((d.checkkey, self.title()), (d.PluginScreen, 'Plugins'))
        self.key(d.ENCODER_DIFF_CCW, 2)
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.checkkey, d.Tune)
        self.assertIn('Beep twice', [item['label'] for _, item in d.attached['tune']])

    def test_bad_descriptions_are_rejected(self):
        def nest(depth):
            item = BUTTON
            for _ in range(depth):
                item = {'type': 'menu', 'label': 'm', 'items': [item]}
            return [item]
        x = {'name': 'x', 'label': 'X'}
        cases = [
            (x, "needs 'items' or 'attach'"),
            (dict(x, attach={'main': [BUTTON]}), "unknown menu 'main'"),
            (dict(x, attach={'tune': [{'type': 'text', 'label': 't'}]}),
             "type 'text' is not allowed here"),
            (dict(x, attach={'tune': 'nope'}), 'attach.tune: must be a list'),
            (dict(x, items=[]), 'items: needs 1 to 20 entries'),
            (dict(x, items=[BUTTON] * 21), 'items: needs 1 to 20 entries'),
            (dict(x, items=['nope']), 'items[0]: must be an object'),
            (dict(x, items=[{'type': 'menu', 'label': 'm'}]), 'items[0].items: must be a list'),
            (dict(x, items=nest(4)), 'nest at most 4 levels'),
            (dict(x, items=[dict(BUTTON, show_if={'object': 'a', 'field': 'b'})]),
             "items[0].show_if: missing 'in'"),
            (dict(x, items=[dict(BUTTON, show_if='printing')]),
             "items[0]: 'show_if' has the wrong type"),
            (dict(x, items=[{'type': 'menu', 'label': 'm', 'items': [BUTTON] * 20}] * 20),
             'more than 200 rows'),
            (dict(x, items=[{'type': 'slider', 'label': 's'}]), "unknown type 'slider'"),
            (dict(x, items=[{'type': 'button', 'label': 'b'}]), "needs one of 'gcode' or 'action'"),
            (dict(x, items=[dict(BUTTON, action='a')]), "needs one of 'gcode' or 'action'"),
            (dict(x, items=[{'type': 'number', 'label': 'n', 'gcode': 'M', 'value': 5,
                             'min': 6, 'max': 9, 'step': 1}]), 'min <= value <= max'),
            (dict(x, items=[{'type': 'number', 'label': 'n', 'gcode': 'M', 'value': '5',
                             'min': 0, 'max': 9, 'step': 1}]), "'value' has the wrong type"),
            (dict(x, items=[{'type': 'value', 'label': 'v', 'object': 'extruder'}]),
             "missing 'field'"),
            (dict(x, icon='big', items=[BUTTON]), "'icon' has the wrong type"),
        ]
        raw = self.raw_client()
        for desc, message in cases:
            r = raw.call('e3v3se_display/plugin', plugin=desc)
            self.assertIn(message, r.get('error', {}).get('message', ''), desc)
        r = raw.call('e3v3se_display/plugin', plugin='text')
        self.assertIn('Invalid Argument Type', r['error']['message'])
        self.assertIn('result', raw.call('e3v3se_display/plugin', plugin=dict(x, items=nest(3))))
        # Another connection can't take the name
        r = self.raw_client().call('e3v3se_display/plugin', plugin=dict(x, items=[BUTTON]))
        self.assertIn('already registered', r['error']['message'])

    def test_row_errors(self):
        d = self.d
        raw = self.raw_client()
        r = raw.call('e3v3se_display/plugin', plugin={'name': 'x', 'label': 'X', 'items': [
            {'type': 'button', 'label': 'Fail', 'gcode': 'FAIL'},
            {'type': 'value', 'label': 'Bad format', 'object': 'extruder',
             'field': 'temperature', 'format': '{:d}'},
            {'type': 'value', 'label': 'Missing', 'object': 'nope', 'field': 'x'}]})
        self.assertIn('result', r)
        with self.lock:
            d.lcd.texts.clear()
            d.Open_Plugin_Screen('x')
        self.assertEqual(self.values(), ['error', 'n/a'])
        d.lcd.save('plugin_errors')
        self.key(d.ENCODER_DIFF_CW)
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.checkkey, d.MessagePopup)
        self.assertIn('Unknown command', ' '.join(s for _, _, s in d.lcd.texts))
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual((d.checkkey, self.title()), (d.PluginScreen, 'X'))

    def test_disconnect_removes_the_plugin(self):
        d = self.d
        self.start_client()
        with self.lock:
            d.Goto_Builtin_Menu('prepare')
        self.key(d.ENCODER_DIFF_CW, 8)
        self.key(d.ENCODER_DIFF_ENTER)
        self.assertEqual((d.checkkey, self.title()), (d.PluginScreen, 'Filament'))
        self.stop_client()
        self.wait_gone()
        self.assertNotIn('demo', d.plugins)
        self.assertEqual(d.checkkey, d.Prepare)
        self.assertEqual(d.Attached_Count('prepare'), 0)
        # A restarted client registers again
        self.start_client()
        with self.lock:
            d.Goto_Misc_Menu()
        self.assertIn('Plugin demo', self.labels())


if __name__ == '__main__':
    unittest.main()
