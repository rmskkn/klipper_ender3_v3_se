# Tests for the bed mesh viewer of klippy/extras/e3v3se_display.py
#
# Run from the repository root, in the klippy Python environment
# (scripts/klippy-requirements.txt):
#   python3 -m unittest discover -s test/e3v3se_display
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest

from fakes import MESH5, FakePD, key, make_display


class MeshViewerTest(unittest.TestCase):
    def misc_labels(self, d):
        return d.lcd.labels(d.LBLX)

    def test_misc_lists_the_mesh_entries_first(self):
        d = make_display()
        d.Goto_Misc_Menu()
        d.lcd.save('misc_no_macros')
        self.assertEqual(self.misc_labels(d), ['Bed mesh', 'Calibrate mesh'])

    def test_no_mesh_shows_a_popup(self):
        d = make_display()
        d.Goto_Misc_Menu()
        key(d, d.ENCODER_DIFF_CW)
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual((d.checkkey, d.popup_caller), (d.MessagePopup, d.Misc))
        d.lcd.save('no_mesh_popup')
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.checkkey, d.Misc)

    def test_calibrate_opens_the_viewer(self):
        d = make_display()
        d.Goto_Misc_Menu()
        key(d, d.ENCODER_DIFF_CW, 2)
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.pd.calibrations, 1)
        self.assertEqual(d.checkkey, d.MeshViewer)
        self.assertFalse(d.mesh_busy)
        d.lcd.save('mesh_5x5')
        values = [s for _, _, s in d.lcd.texts if s.startswith(('-0', '0.'))]
        # The back of the bed (last matrix row) is on top
        self.assertEqual(values[:5], ['0.02', '0.06', '0.10', '0.15', '0.21'])
        key(d, d.ENCODER_DIFF_ENTER)  # Back
        self.assertEqual(d.checkkey, d.Misc)

    def test_calibrate_error_shows_a_popup(self):
        d = make_display(FakePD(calibrate_error='Must home axis first'))
        d.Goto_Misc_Menu()
        d.select_misc.set(2)
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual((d.checkkey, d.popup_caller), (d.MessagePopup, d.Misc))
        self.assertFalse(d.mesh_busy)
        d.lcd.save('calibrate_failed')

    def test_knob_is_ignored_while_busy(self):
        d = make_display(FakePD(MESH5))
        d.checkkey = d.MeshViewer
        d.mesh_busy = True
        key(d, d.ENCODER_DIFF_ENTER)
        key(d, d.ENCODER_DIFF_CW)
        self.assertEqual(d.checkkey, d.MeshViewer)
        self.assertEqual(d.select_mesh.now, 0)

    def test_save_runs_save_config(self):
        d = make_display(FakePD(MESH5))
        d.Draw_Mesh_Viewer()
        key(d, d.ENCODER_DIFF_CW, 2)
        self.assertEqual(d.select_mesh.now, 1)
        d.lcd.save('mesh_save_selected')
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.pd.saves, 1)
        self.assertTrue(d.mesh_busy)  # Klipper restarts after SAVE_CONFIG
        d.lcd.save('mesh_saving')

    def test_save_with_nothing_pending(self):
        d = make_display(FakePD(MESH5, pending=False))
        d.Draw_Mesh_Viewer()
        key(d, d.ENCODER_DIFF_CW)
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.pd.saves, 0)
        self.assertEqual((d.checkkey, d.popup_caller), (d.MessagePopup, d.MeshViewer))
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.checkkey, d.MeshViewer)

    def test_save_error_shows_a_popup(self):
        d = make_display(FakePD(MESH5, save_error='Unable to write config file'))
        d.Draw_Mesh_Viewer()
        key(d, d.ENCODER_DIFF_CW)
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.pd.saves, 1)
        self.assertFalse(d.mesh_busy)
        self.assertEqual(d.checkkey, d.MessagePopup)
        d.lcd.save('mesh_save_failed')
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.checkkey, d.MeshViewer)

    def test_macros_follow_the_mesh_entries_and_scroll(self):
        d = make_display(FakePD(MESH5), macros=6)
        d.Goto_Misc_Menu()
        self.assertEqual(self.misc_labels(d),
                         ['Bed mesh', 'Calibrate mesh', 'Macro 0', 'Macro 1', 'Macro 2'])
        key(d, d.ENCODER_DIFF_CW, 8)
        self.assertEqual(d.select_misc.now, 8)
        d.lcd.save('misc_scrolled_down')
        key(d, d.ENCODER_DIFF_ENTER)
        self.assertEqual(d.gcode.scripts, ['M117 5'])
        key(d, d.ENCODER_DIFF_ENTER)  # Close the M117 popup
        d.Goto_Misc_Menu()
        key(d, d.ENCODER_DIFF_CW, 8)
        d.lcd.texts.clear()
        key(d, d.ENCODER_DIFF_CCW, 8)
        self.assertEqual(d.select_misc.now, 0)
        # Scrolling back up draws each new item on the top row
        top = [s for x, y, s in d.lcd.texts if x == d.LBLX and y == d.MBASE(0) - 5]
        self.assertEqual(top, ['Calibrate mesh', 'Bed mesh'])
        d.lcd.save('misc_scrolled_back')

    def test_big_mesh_draws_colors_only(self):
        d = make_display(FakePD({'profile_name': 'default', 'probed_matrix': [
            [0.01 * (r + c) - 0.05 for c in range(7)] for r in range(7)]}))
        d.Draw_Mesh_Viewer()
        d.lcd.save('mesh_7x7')
        self.assertFalse([s for _, _, s in d.lcd.texts if s.startswith(('-0', '0.'))])
        self.assertIn('Range 0.120', [s for _, _, s in d.lcd.texts])


if __name__ == '__main__':
    unittest.main()
