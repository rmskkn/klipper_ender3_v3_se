import logging
import functools
import math
import time
import textwrap
from .display.menu_keys import MenuKeys
from .TJC3224 import TJC3224_LCD
from .printerInterface import PrinterData
from .serial_bridge import PrinterSerialBridge

def current_milli_time():
    return round(time.time() * 1000)


def _MAX(lhs, rhs):
    if lhs > rhs:
        return lhs
    else:
        return rhs


def _MIN(lhs, rhs):
    if lhs < rhs:
        return lhs
    else:
        return rhs


class select_t:
    now = 0
    last = 0

    def set(self, v):
        self.now = self.last = v

    def reset(self):
        self.set(0)

    def changed(self):
        c = self.now != self.last
        if c:
            self.last = self.now
            return c

    def dec(self):
        if self.now:
            self.now -= 1
        return self.changed()

    def inc(self, v):
        if self.now < (v - 1):
            self.now += 1
        else:
            self.now = v - 1
        return self.changed()

class E3V3SEMenuKeys(MenuKeys):
    """
    E3V3SEMenuKeys is a subclass of MenuKeys designed to
    customize initialization without modifying the original MenuKeys class.

    This class defaults the pins for the menu keys to the corresponding
    pins of the ender 3 v3 se 3d printer.
    """
    def __init__(self, config, callback):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.callback = callback
        buttons = self.printer.load_object(config, "buttons")
        # Register rotary encoder
        encoder_pins = config.get('encoder_pins', '^PA12, ^PA11')
        encoder_steps_per_detent = config.getchoice('encoder_steps_per_detent',
                                                    {2: 2, 4: 4}, 4)
        if encoder_pins is not None:
            try:
                pin1, pin2 = encoder_pins.split(',')
            except:
                raise config.error("Unable to parse encoder_pins")
            buttons.register_rotary_encoder(pin1.strip(), pin2.strip(),
                                            self.encoder_cw_callback,
                                            self.encoder_ccw_callback,
                                            encoder_steps_per_detent)
        self.encoder_fast_rate = config.getfloat('encoder_fast_rate',
                                                 .030, above=0.)
        self.last_encoder_cw_eventtime = 0
        self.last_encoder_ccw_eventtime = 0
        # Register click button
        self.is_short_click = False
        self.click_timer = self.reactor.register_timer(self.long_click_event)
        self.register_click_button(config, 'click_pin', self.click_callback, False,  '^!PB1')

    def register_click_button(self, config, name, callback, push_only=True, default_value=None,):
        pin = config.get(name, default_value)
        if pin is None:
            return
        buttons = self.printer.lookup_object("buttons")
        if config.get('analog_range_' + name, None) is None:
            if push_only:
                buttons.register_button_push(pin, callback)
            else:
                buttons.register_buttons([pin], callback)
            return
        amin, amax = config.getfloatlist('analog_range_' + name, count=2)
        pullup = config.getfloat('analog_pullup_resistor', 4700., above=0.)
        if push_only:
            buttons.register_adc_button_push(pin, amin, amax, pullup, callback)
        else:
            buttons.register_adc_button(pin, amin, amax, pullup, callback)


class E3V3SEPrinterSerialBridge(PrinterSerialBridge):
    """
    E3V3SEPrinterSerialBridge is a subclass of PrinterSerialBridge designed to
    customize initialization without modifying the original PrinterSerialBridge class.

    This class defaults the serial pins, baud, eol and serial bridge config to specific
    values used for the ender 3 v3 se 3d printer.
    """
    def __init__(self, config):
        self.callbacks = []
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.eol = config.get('eol', default='')
        self._ready = False
        self.baud = config.getint("baud", 115200)
        self.serial_config = config.getint("config", 3)
        self._logging = config.getboolean("logging", False)

        self.reactor = self.printer.get_reactor()
        self.printer.register_event_handler("klippy:ready", self.handle_ready)
        self.printer.register_event_handler("klippy:disconnect",
            self.handle_disconnect)

        ppins = self.printer.lookup_object("pins")
        pin_params = ppins.lookup_pin(config.get("tx_pin", 'PA2'))
        rx_pin_params = ppins.lookup_pin(config.get("rx_pin" , 'PA3'))
        self.mcu = pin_params['chip']
        self.oid = self.mcu.create_oid()
        self.mcu.register_config_callback(self.build_config)

        self.input_buffer = ""

        self.serial_bridge = self.printer.load_object(config, "serial_bridge")
        self.serial_bridge.setup_bridge(self)


class E3v3seDisplayMacro:
    def __init__(self, config):
        self.config = config
        printer = self.config.get_printer()
        parent = printer.lookup_object("e3v3se_display")
        id = config.get_name().split()[1]

        if not id.startswith("MACRO"):
            parent.error("Invalid section '%s'" % id)
            raise Exception("Invalid section '%s'" % id)

        gcode = config.get("gcode")
        label = config.get("label")
        icon = config.getint("icon", 14) # Defaults to icon_file

        parent.log("E3V3SE Display MACRO: id: '%s' label: '%s' icon: '%i' gcode: '%s'" % (id, label, icon, gcode))

        parent.custom_macros.append({
            "id": id,
            "icon": icon,
            "label": label,
            "gcode": gcode
        })


class E3v3seDisplay:

    ENCODER_DIFF_NO = 0  # no state
    ENCODER_DIFF_CW = 1  # clockwise rotation
    ENCODER_DIFF_FAST_CW = 2  # fast clockwise rotation
    ENCODER_DIFF_CCW = 3  # counterclockwise rotation
    ENCODER_DIFF_FAST_CCW = 4  # fast counterclockwise rotation
    ENCODER_DIFF_ENTER = 5  # click
    ENCODER_DIFF_LONG_ENTER = 6  # long click

    TROWS = 6
    MROWS = TROWS - 1  # Total rows, and other-than-Back
    HEADER_HEIGHT = 24  # Title bar height
    STATUS_Y = 260  # Y position of status area
    MLINE = 39  # Menu line height
    LBLX = 45  # Menu item label X
    MENU_CHR_W = 8
    STAT_CHR_W = 10

    MANUAL_PROBE_STEPS = [1.0, 0.1, 0.05]

    dwin_abort_flag = False  # Flag to reset feedrate, return to Home

    scroll_up = 2
    scroll_down = 3

    select_page = select_t()
    select_file = select_t()
    select_print = select_t()
    select_prepare = select_t()

    select_control = select_t()
    select_axis = select_t()
    select_temp = select_t()
    select_motion = select_t()
    select_tune = select_t()
    select_PLA = select_t()
    select_TPU = select_t()
    select_confirm = select_t()
    select_cancel = select_t()
    select_misc = select_t()
    select_icon_finder = select_t()
    select_print_preview = select_t()

    index_file = MROWS
    index_prepare = MROWS
    index_control = MROWS
    index_misc = MROWS
    index_tune = MROWS

    is_dimmed = False
    time_since_movement = 0
    display_dim_timeout = 300

    mesh_busy = False  # Calibrate or save running, ignore the encoder
    select_mesh = select_t()  # Mesh viewer button: 0 = Back, 1 = Save

    MainMenu = 0
    SelectFile = 1
    Prepare = 2
    Control = 3
    Misc = 4
    PrintProcess = 5
    AxisMove = 6
    TemperatureID = 7
    Motion = 8
    Info = 9
    Tune = 10
    PLAPreheat = 11
    TPUPreheat = 12
    MaxSpeed = 13
    MaxSpeed_value = 14
    MaxAcceleration = 15
    MaxAcceleration_value = 16
    MaxJerk = 17
    MaxJerk_value = 18
    Step = 19
    Step_value = 20
    FeatureNotAvailable = 21

    # Last Process ID
    Last_Prepare = 21
    last_status = ""

    # Back Process ID
    Back_Main = 22
    Back_Print = 23

    # Date variable ID
    Move_X = 24
    Move_Y = 25
    Move_Z = 26
    Extruder = 27
    ETemp = 28
    Homeoffset = 29
    BedTemp = 30
    FanSpeed = 31
    PrintSpeed = 32

    Print_window = 33
    Popup_Window = 34

    # New menus
    ManualProbeProcess = 35
    MessagePopup = 36
    IconFinder = 37

    print_preview = 38
    MeshViewer = 39
    PluginScreen = 40

    MINUNITMULT = 10

    EncoderRateLimit = True

    dwin_zoffset = 0.0
    last_zoffset = 0.0

    # Picture ID
    Start_Process = 0

    # IMAGE LIBRARIES ID
    ICON = 0
    GIF_ICON = 27
    languages = {
        "chinese": 2,
        "english": 4,
        "german": 6,
        "russian": 9,
        "french": 12,
        "turkish": 15,
        "spanish": 17,
        "italian": 19,
        "portuguese": 21,
        "japanese": 23,
        "korean": 25
    }

    # ICON ID
    icon_logo = 0
    icon_print = 1
    icon_print_selected = 2
    icon_prepare = 3
    icon_prepare_selected = 4
    icon_control = 5
    icon_control_selected = 6
    icon_leveling = 7
    icon_leveling_selected = 8
    icon_hotend_temp = 9
    icon_bedtemp = 10
    icon_speed = 11
    icon_z_offset = 12
    icon_back = 13
    icon_file = 14
    icon_print_time = 15
    icon_remain_time = 16
    icon_tune = 17
    icon_tune_selected = 18
    icon_pause = 19
    icon_pause_selected = 20
    icon_continue = 21
    icon_continue_selected = 22
    icon_stop = 23
    icon_stop_selected = 24
    icon_bar = 25
    icon_more = 26

    icon_axis = 27
    icon_close_motor = 28
    icon_homing = 29
    icon_set_home = 30
    icon_preheat_pla = 31
    icon_preheat_tpu = 32
    icon_cool = 33
    icon_language = 34

    icon_move_x = 35
    icon_move_y = 36
    icon_move_z = 37
    icon_move_e = 38

    icon_temperature = 40
    icon_motion = 41
    icon_write_eeprom = 42
    icon_read_eeprom = 43
    icon_resume_eeprom = 44
    icon_info = 45

    icon_SetEndTemp = 46
    icon_SetBedTemp = 47
    icon_FanSpeed = 48
    icon_SetPLAPreheat = 49
    icon_SetTPUPreheat = 50

    icon_MaxSpeed = 51
    icon_MaxAccelerated = 52
    icon_MaxJerk = 53
    icon_Step = 54
    icon_PrintSize = 55
    icon_Version = 56
    icon_Contact = 57
    icon_StockConfiguraton = 58
    icon_MaxSpeedX = 59
    icon_MaxSpeedY = 60
    icon_MaxSpeedZ = 61
    icon_MaxSpeedE = 62
    icon_MaxAccX = 63
    icon_MaxAccY = 64
    icon_MaxAccZ = 65
    icon_MaxAccE = 66
    icon_MaxSpeedJerkX = 67
    icon_MaxSpeedJerkY = 68
    icon_MaxSpeedJerkZ = 69
    icon_MaxSpeedJerkE = 70
    icon_StepX = 71
    icon_StepY = 72
    icon_StepZ = 73
    icon_StepE = 74
    icon_Setspeed = 75
    icon_SetZOffset = 76
    icon_Rectangle = 77
    icon_BLTouch = 78
    icon_TempTooLow = 79
    icon_AutoLeveling = 80
    icon_TempTooHigh = 81
    icon_NoTips_C = 82
    icon_NoTips_E = 83
    icon_continue_button = 96
    icon_continue_button_hovered = 96
    icon_cancel_button = 72
    icon_confirm_button = 73
    icon_Info_0 = 90
    icon_Info_1 = 91
    icon_preview_placeholder = 143

    icon_progress_0 = 145
    icon_nozzle_heating_0 = 110
    icon_bed_heating_0 = 125

    # TEXT ICON ID
    icon_TEXT_header_main = 1
    icon_TEXT_header_printing = 20
    icon_TEXT_header_tune = 17
    icon_TEXT_header_file_selection = 26
    icon_TEXT_header_motion = 33
    icon_TEXT_header_move = 39
    icon_TEXT_header_prepare = 40
    icon_TEXT_header_pause = 27
    icon_TEXT_header_temperature = 49
    icon_TEXT_header_control = 80
    icon_TEXT_header_print_finish = 81
    icon_TEXT_header_leveling = 85
    icon_TEXT_header_max_speed = 88
    icon_TEXT_header_language_selection = 106
    icon_TEXT_header_info = 61
    icon_TEXT_header_PLA_settings = 62
    icon_TEXT_header_TPU_settings = 64

    icon_popup_nozzle_temp_too_high = 71
    icon_popup_nozzle_temp_too_low = 69
    icon_popup_bed_temp_too_low = 140
    icon_popup_bed_temp_too_high = 141
    icon_popup_unexpected_stoppage = 70
    icon_popup_filament_reloaded = 67
    icon_popup_filament_runout = 68
    icon_popup_pause_print = 76
    icon_popup_stop_print = 77
    icon_popup_homing = 84

    icon_TEXT_Print = 2
    icon_TEXT_Print_selected = 8
    icon_TEXT_Prepare = 3
    icon_TEXT_Prepare_selected = 9
    icon_TEXT_Control = 4
    icon_TEXT_Control_selected = 10
    icon_TEXT_Leveling = 14
    icon_TEXT_Leveling_selected = 15
    icon_TEXT_Info = 5
    icon_TEXT_Info_selected = 11
    icon_TEXT_Stop = 6
    icon_TEXT_Stop_selected = 12
    icon_TEXT_Pause = 7
    icon_TEXT_Pause_selected = 13
    icon_TEXT_Z_Offset = 16
    icon_TEXT_Tune = 78
    icon_TEXT_Tune_selected = 79
    icon_TEXT_Printing_Speed = 19
    icon_TEXT_continue = 96
    icon_TEXT_nozzle_temperature = 23
    icon_TEXT_fan_speed = 22
    icon_TEXT_back = 21
    icon_TEXT_bed_temperature = 24
    icon_TEXT_remain = 25
    icon_TEXT_store_configuration = 28
    icon_TEXT_read_configuration = 29
    icon_TEXT_reset_configuration = 30
    icon_TEXT_temperature = 31
    icon_TEXT_motion = 32
    # icon_TEXT_ =33
    icon_TEXT_preheat_tpu = 34
    icon_TEXT_preheat_pla = 35
    icon_TEXT_auto_home = 36
    icon_TEXT_Info = 37
    icon_TEXT_disable_stepper = 38
    icon_TEXT_cooldown = 41
    icon_TEXT_move_x = 42
    icon_TEXT_move_y = 43
    icon_TEXT_move_z = 44
    icon_TEXT_move_e = 45
    icon_TEXT_move_axis = 46
    icon_TEXT_preheat_pla_settings = 47
    icon_TEXT_preheat_tpu_settings = 48
    icon_TEXT_steps_per_mm = 54
    icon_TEXT_max_acceleration = 55
    icon_TEXT_max_corner = 56
    icon_TEXT_max_speed = 57
    icon_TEXT_save_pla_parameters = 63
    icon_TEXT_save_tpu_parameters = 65
    icon_TEXT_language_selection = 66
    icon_TEXT_pla_fan_speed = 100
    icon_TEXT_pla_nozzle_temperature = 101
    icon_TEXT_pla_bed_temperature = 102
    icon_TEXT_tpu_nozzle_temperature = 103
    icon_TEXT_tpu_bed_temperature = 104
    icon_TEXT_tpu_fan_speed = 105
    icon_TEXT_max_speed_x = 107
    icon_TEXT_max_speed_y = 108
    icon_TEXT_max_speed_z = 109
    icon_TEXT_max_speed_e = 110
    icon_TEXT_max_acceleration_x = 112
    icon_TEXT_max_acceleration_y = 113
    icon_TEXT_max_acceleration_z = 114
    icon_TEXT_max_acceleration_e = 115
    icon_TEXT_estimated_time = 127
    icon_TEXT_filament_used = 128
    icon_TEXT_layer_height = 129
    icon_TEXT_hardware_version = 156
    icon_TEXT_bed_size = 59
    icon_TEXT_contact = 60

    icon_text_printing_time = 18
    icon_text_remain_time = 25

    # Color Palette
    color_white = 0xFFFF
    color_yellow = 0xFF0F
    color_popup_background = 0x31E8  # Popup background color
    color_background_grey = 0x1145  # Dark grey background color
    color_background_black = 0x0841  # Black background color
    color_background_red = 0xF00F  # Red background color
    color_popup_text = 0xD6BA  # Popup font_ background color
    color_line = 0x3A6A  # Split line color
    Rectangle_color = 0xEE2F  # Blue square cursor color
    Percent_color = 0xFE29  # Percentage color
    BarFill_color = 0x10E4  # Fill color of progress bar
    Selected_color = 0x33BB  # Selected color

    MENU_CHAR_LIMIT = 24

    MOTION_CASE_RATE = 1
    MOTION_CASE_ACCEL = 2
    MOTION_CASE_JERK = MOTION_CASE_ACCEL + 0
    MOTION_CASE_STEPS = MOTION_CASE_JERK + 1
    MOTION_CASE_TOTAL = MOTION_CASE_STEPS

    PREPARE_CASE_MOVE = 1
    PREPARE_CASE_DISA = 2
    PREPARE_CASE_HOME = 3
    PREPARE_CASE_ZOFF = PREPARE_CASE_HOME + 1
    PREPARE_CASE_PLA = PREPARE_CASE_ZOFF + 1
    PREPARE_CASE_TPU = PREPARE_CASE_PLA + 1
    PREPARE_CASE_COOL = PREPARE_CASE_TPU + 1
    PREPARE_CASE_LANG = PREPARE_CASE_COOL + 0
    PREPARE_CASE_TOTAL = PREPARE_CASE_LANG

    CONTROL_CASE_TEMP = 1
    CONTROL_CASE_MOVE = 2
    CONTROL_CASE_INFO = 3
    CONTROL_CASE_TOTAL = 3

    TUNE_CASE_SPEED = 1
    TUNE_CASE_TEMP = TUNE_CASE_SPEED + 1
    TUNE_CASE_BED = TUNE_CASE_TEMP + 1
    TUNE_CASE_FAN = TUNE_CASE_BED + 0
    TUNE_CASE_ZOFF = TUNE_CASE_FAN + 1
    TUNE_CASE_TOTAL = TUNE_CASE_ZOFF

    TEMP_CASE_TEMP = 0 + 1
    TEMP_CASE_BED = TEMP_CASE_TEMP + 1
    TEMP_CASE_FAN = TEMP_CASE_BED + 0
    TEMP_CASE_PLA = TEMP_CASE_FAN + 1
    TEMP_CASE_TPU = TEMP_CASE_PLA + 1
    TEMP_CASE_TOTAL = TEMP_CASE_TPU

    PREHEAT_CASE_TEMP = 0 + 1
    PREHEAT_CASE_BED = PREHEAT_CASE_TEMP + 1
    PREHEAT_CASE_FAN = PREHEAT_CASE_BED + 0
    PREHEAT_CASE_SAVE = PREHEAT_CASE_FAN + 1
    PREHEAT_CASE_TOTAL = PREHEAT_CASE_SAVE

    def __init__(self, config):
        self.printer = config.get_printer()
        self.config = config
        self.mutex = self.printer.get_reactor().mutex()
        self.name = config.get_name()
        self.reactor = self.printer.get_reactor()
        self._logging = config.getboolean("logging", False)
        self.gcode = self.printer.lookup_object("gcode")
        self.printer.register_event_handler("klippy:ready", self.handle_ready)
        self.encoder_state = self.ENCODER_DIFF_NO
        language = config.get("language", "english")
        self.selected_language = self.languages[language]

        # Manual probe feature
        self.manual_probe = None
        self.manual_probe_step_index = 0
        self.stepper_z = config.getsection("stepper_z")

        # Custom macro feature
        self.custom_macros = []

        # register for key events
        E3V3SEMenuKeys(config, self.key_event)

        # Message popup feature
        self.display_status = None
        self.last_display_status = None
        self.printer.register_event_handler("klippy:notify_mcu_error", self.handle_mcu_error)

        # Icon finder feature
        self.gcode.register_command("ENDER_SE_DISPLAY_ICON_FINDER", self.cmd_IconFinder, desc="Icon Finder")

        # Remote plugin feature: an API client describes menus in JSON
        self.plugins = {}
        self.plugin_stack = []     # Open plugin menus: {"title", "rows"} per level
        self.plugin_return = "misc"  # Built-in menu to go back to
        self.plugin_rows = []      # Visible (plugin name, item) rows of the top level
        self.select_plugin = select_t()
        self.index_plugin = self.MROWS
        self.plugin_edit = None
        self.plugin_shown = {}
        self.attached = {}         # Visible attached rows per built-in menu
        self.last_screen = None
        webhooks = self.printer.lookup_object("webhooks")
        webhooks.register_endpoint("e3v3se_display/plugin", self._wh_plugin)

        self.serial_bridge = E3V3SEPrinterSerialBridge(self.config)

        self.serial_bridge.register_callback(
            self._handle_serial_bridge_response)

        self.lcd = TJC3224_LCD(self.serial_bridge)
        self.checkkey = self.MainMenu
        self.pd = PrinterData(config)

        self._update_interval = 1
        self._update_timer = self.reactor.register_timer(self.EachMomentUpdate)

    def key_event(self, key, eventtime):
        if key == 'click':
            self.encoder_state = self.ENCODER_DIFF_ENTER
        elif key == 'long_click':
            self.encoder_state = self.ENCODER_DIFF_LONG_ENTER
        elif key == 'up':
            self.encoder_state = self.ENCODER_DIFF_CCW
        elif key == 'down':
            self.encoder_state = self.ENCODER_DIFF_CW
        elif key == 'fast_up':
            self.encoder_state = self.ENCODER_DIFF_FAST_CCW
        elif key == 'fast_down':
            self.encoder_state = self.ENCODER_DIFF_FAST_CW

        self.encoder_has_data()

    def get_encoder_state(self):
        last_state = self.encoder_state
        self.encoder_state = self.ENCODER_DIFF_NO
        return last_state

    def _handle_serial_bridge_response(self, data):
        byte_debug = ' '.join(['0x{:02x}'.format(byte) for byte in data])
        self.log("Received message: " + byte_debug)

    def cmd_IconFinder(self, gcmd):
        self.checkkey = self.IconFinder
        self.select_icon_finder.reset()
        self.Clear_Screen()
        self.Draw_IconFinder()

    def send_text(self, text):
        self.serial_bridge.send_text(text)

    def _screen_update(self, eventtime):
        self.pd.update_variable()
        return eventtime + self._update_interval

    def _screen_init(self, eventtime):
        self.reactor.update_timer(
            self._update_timer, eventtime + self._update_interval)
        return self.reactor.NEVER

    def handle_ready(self):
        self.pd.handle_ready()
        self.reactor.register_timer(self._reset_screen, self.reactor.monotonic())

        # Message popup feature
        try:
            self.display_status = self.printer.lookup_object("display_status", default=None)
            if self.display_status is None and "M117" not in self.gcode.ready_gcode_handlers:
                self.gcode.register_command("M117", self.cmd_M117)
        except Exception as e: 
            self.error("Error registering M117: %s" % e)

    def handle_mcu_error(self):
        self.show_popup(self.printer.get_state_message())

    def cmd_M117(self, gcmd):
        msg = gcmd.get_raw_command_parameters() or None
        if msg is not None:
            self.show_popup(msg)
        
    def _reset_screen(self, eventtime):
        self.log("Reset")
        self.reactor.register_timer(
            self._screen_init, self.reactor.monotonic() + 2.)
        return self.reactor.NEVER

    def is_manual_probe_active(self):
        try:
            self.manual_probe = self.printer.lookup_object("manual_probe")
            if self.manual_probe is not None:
                return self.manual_probe.status["is_active"]
        except:
            pass

        return False

    def lcdExit(self):
        logging.info("Shutting down the LCD")
        self.lcd.set_backlight_brightness(0)

    def MBASE(self, L):
        return 45 + self.MLINE * L

    def HMI_StartFrame(self, with_update):
        self.Clear_Screen()
        self.last_status = self.pd.status
        if self.pd.status == "printing":
            self.Goto_PrintProcess()
            self.Draw_Status_Area(with_update)
        elif self.pd.status in ["operational", "complete", "standby", "cancelled"]:
            self.Goto_MainMenu()
        else:
            self.Goto_MainMenu()

    def HMI_MainMenu(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_page.inc(4):
                if self.select_page.now == 0:
                    self.icon_Print()
                if self.select_page.now == 1:
                    self.icon_Print()
                    self.icon_Prepare()
                if self.select_page.now == 2:
                    self.icon_Prepare()
                    self.icon_Control()
                if self.select_page.now == 3:
                    self.icon_Control()
                    if self.pd.HAS_ONESTEP_LEVELING:
                        self.icon_Misc(True)
                    else:
                        self.icon_StartInfo(True)
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_page.dec():
                if self.select_page.now == 0:
                    self.icon_Print()
                    self.icon_Prepare()
                elif self.select_page.now == 1:
                    self.icon_Prepare()
                    self.icon_Control()
                elif self.select_page.now == 2:
                    self.icon_Control()
                    if self.pd.HAS_ONESTEP_LEVELING:
                        self.icon_Misc(False)
                    else:
                        self.icon_StartInfo(False)
                elif self.select_page.now == 3:
                    if self.pd.HAS_ONESTEP_LEVELING:
                        self.icon_Misc(True)
                    else:
                        self.icon_StartInfo(True)
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_page.now == 0:  # Print File
                self.checkkey = self.SelectFile
                self.Draw_Print_File_Menu()
            if self.select_page.now == 1:  # Prepare
                self.checkkey = self.Prepare
                self.select_prepare.reset()
                self.index_prepare = self.MROWS
                self.Draw_Prepare_Menu()
            if self.select_page.now == 2:  # Control
                self.checkkey = self.Control
                self.select_control.reset()
                self.index_control = self.MROWS
                self.Draw_Control_Menu()
            if self.select_page.now == 3:  # Leveling or Info
                if self.pd.HAS_ONESTEP_LEVELING:
                    self.checkkey = self.Misc
                    self.Clear_Screen()
                    self.Draw_Misc_Menu()
                else:
                    self.checkkey = self.Info
                    self.Draw_Info_Menu()

    def HMI_SelectFile(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        fullCnt = len(self.pd.GetFiles())

        if (encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW) and fullCnt:
            if self.select_file.inc(1 + fullCnt):
                itemnum = self.select_file.now - 1  # -1 for "Back"
                if (
                    self.select_file.now > self.MROWS
                    and self.select_file.now > self.index_file
                ):  # Cursor past the bottom
                    self.index_file = self.select_file.now  # New bottom line
                    self.Scroll_Menu(self.scroll_up)
                    self.Draw_SDItem(
                        itemnum, self.MROWS
                    )  # Draw and init the shift name
                else:
                    self.Move_Highlight(
                        1, self.select_file.now + self.MROWS - self.index_file
                    )  # Just move highlight
        elif (encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW) and fullCnt:
            if self.select_file.dec():
                itemnum = self.select_file.now - 1  # -1 for "Back"
                if (
                    self.select_file.now < self.index_file - self.MROWS
                ):  # Cursor past the top
                    self.index_file -= 1  # New bottom line
                    self.Scroll_Menu(self.scroll_down)
                    if self.index_file == self.MROWS:
                        self.Draw_Back_First()
                    else:
                        self.Draw_SDItem(
                            itemnum, 0
                        )  # Draw the item (and init shift name)
                else:
                    self.Move_Highlight(
                        -1, self.select_file.now + self.MROWS - self.index_file
                    )  # Just move highlight
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_file.now == 0:  # Back
                if self.pd.subdirIndex == 0:
                    self.select_page.set(0)
                    self.Goto_MainMenu()
                else:
                    self.pd.fileListBack()
                    self.Redraw_SD_List()
            else:
                if self.pd.selectFile(self.select_file.now - 1):
                    self.pd.openFile(self.pd.fl[self.select_file.now - 1])

                    self.select_print.reset()
                    self.select_file.reset()

                    self.checkkey = self.print_preview
                    self.Draw_Print_Preview()
                else:
                    self.Redraw_SD_List()

    def HMI_Misc(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        item_count = len(self.Misc_Items())

        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_misc.inc(1 + item_count):
                index = self.select_misc.now - 1 # -1 for "Back"
                if self.select_misc.now > self.MROWS and self.select_misc.now > self.index_misc:
                    # Cursor past the last item, scroll up
                    self.index_misc = self.select_misc.now
                    self.Scroll_Menu(self.scroll_up)
                    self.Draw_Misc_Item(index, self.MROWS)
                else:
                    self.Move_Highlight(1, self.select_misc.now + self.MROWS - self.index_misc)# Move highlight
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_misc.dec():
                index = self.select_misc.now - 1 # -1 for "Back"
                if self.select_misc.now < self.index_misc - self.MROWS:
                    # Cursor past the first item, scroll down
                    self.index_misc -= 1
                    self.Scroll_Menu(self.scroll_down)
                    if self.index_misc == self.MROWS:
                        self.Draw_Back_First()
                    else:
                        self.Draw_Misc_Item(index, 0)
                else:
                    self.Move_Highlight(-1, self.select_misc.now + self.MROWS - self.index_misc)# Move highlight
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_misc.now == 0: # Back
                self.select_misc.set(0)
                self.Goto_MainMenu()
            else:
                _, _, action = self.Misc_Items()[self.select_misc.now - 1] # -1 for "Back"
                action()

    def Misc_Items(self):
        # (icon, label, action) for each Misc entry after "Back"
        items = [
            (self.icon_PrintSize, "Bed mesh", self.Draw_Mesh_Viewer),
            (self.icon_AutoLeveling, "Calibrate mesh", self.Start_Mesh_Calibrate),
        ]
        for name in self.plugins:
            desc = self.plugins[name]["desc"]
            if "items" not in desc:
                continue  # Attaches to built-in menus only
            items.append((desc.get("icon", self.icon_file), desc["label"],
                          functools.partial(self.Open_Plugin_Screen, name)))
        for macro in self.custom_macros:
            items.append((macro["icon"], macro["label"],
                          functools.partial(self.Run_Custom_Macro, macro)))
        return items

    def Run_Custom_Macro(self, macro):
        self.log("Running custom macro '%s'" % macro["id"])

        try:
            self.gcode.run_script_from_command(macro["gcode"])
        except Exception as e:
            self.error("Error running custom macro '%s': %s" % (macro["id"], e))
            self.gcode.respond_info("Error running custom macro '%s': %s" % (macro["id"], e))
            self.show_popup("Error: %s" % e)

    def HMI_MeshViewer(self):
        encoder_state = self.get_encoder_state()
        if self.mesh_busy or encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_mesh.inc(2):
                self.Draw_Mesh_Buttons()
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_mesh.dec():
                self.Draw_Mesh_Buttons()
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_mesh.now == 1:
                self.Start_Save_Config()
            else:
                self.Goto_Misc_Menu()

    def HMI_Prepare(self):
        """
        This function handles the logic for scrolling through the prepare menu options,
        selecting different actions, and executing the corresponding actions based on user input.
        """
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_prepare.inc(1 + self.PREPARE_CASE_TOTAL + self.Attached_Count("prepare")):
                if (
                    self.select_prepare.now > self.MROWS
                    and self.select_prepare.now > self.index_prepare
                ):
                    self.index_prepare = self.select_prepare.now

                    # Scroll up and draw a blank bottom line
                    self.Scroll_Menu(self.scroll_up)
                    self.Draw_Menu_Icon(
                        self.MROWS, self.icon_axis + self.select_prepare.now - 1
                    )

                    # Draw "More" icon for sub-menus
                    if self.index_prepare < 7:
                        self.Draw_More_Icon(self.MROWS - self.index_prepare + 1)

                    if self.pd.HAS_HOTEND:
                        if self.index_prepare == self.PREPARE_CASE_TPU:
                            self.Item_Prepare_TPU(self.MROWS)
                    if self.pd.HAS_PREHEAT:
                        if self.index_prepare == self.PREPARE_CASE_COOL:
                            self.Item_Prepare_Cool(self.MROWS)
                    if self.index_prepare == self.PREPARE_PLUGIN:
                        self.Draw_Attached_Row("prepare", self.MROWS)
                else:
                    self.Move_Highlight(
                        1, self.select_prepare.now + self.MROWS - self.index_prepare
                    )
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_prepare.dec():
                if self.select_prepare.now < self.index_prepare - self.MROWS:
                    self.index_prepare -= 1
                    self.Scroll_Menu(self.scroll_down)

                    if self.index_prepare == self.MROWS:
                        self.Draw_Back_First()
                    else:
                        self.Draw_Menu_Line(
                            0, self.icon_axis + self.select_prepare.now - 1
                        )

                    if self.index_prepare < 7:
                        self.Draw_More_Icon(self.MROWS - self.index_prepare + 1)

                    if self.index_prepare == 6:
                        self.Item_Prepare_Move(0)
                    elif self.index_prepare == 7:
                        self.Item_Prepare_Disable(0)
                    elif self.index_prepare == 8:
                        self.Item_Prepare_Home(0)
                else:
                    self.Move_Highlight(
                        -1, self.select_prepare.now + self.MROWS - self.index_prepare
                    )

        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_prepare.now == 0:  # Back
                self.select_page.set(1)
                self.Goto_MainMenu()

            elif self.select_prepare.now == self.PREPARE_CASE_MOVE:  # Axis move
                self.checkkey = self.AxisMove
                self.select_axis.reset()
                self.Draw_Move_Menu()
                self.pd.sendGCode("G92 E0")
                self.pd.current_position.e = self.pd.HMI_ValueStruct.Move_E_scale = 0
            elif self.select_prepare.now == self.PREPARE_CASE_DISA:  # Disable steppers
                self.pd.sendGCode("M84")
            elif self.select_prepare.now == self.PREPARE_CASE_HOME:  # Homing
                self.checkkey = self.Last_Prepare
                self.index_prepare = self.MROWS
                self.pd.current_position.homing()
                self.pd.HMI_flag.home_flag = True
                self.Popup_Window_Home()
                self.pd.sendGCode("G28")
            elif self.select_prepare.now == self.PREPARE_CASE_ZOFF:  # Z-offset
                self.checkkey = self.Homeoffset

                self.pd.HMI_ValueStruct.show_mode = -4

                self.lcd.draw_signed_float(
                    True,
                    self.lcd.font_8x8,
                    self.color_white,
                    self.color_background_black,
                    2,
                    3,
                    175,
                    self.MBASE(self.PREPARE_CASE_ZOFF + self.MROWS - self.index_prepare)
                    - 10,
                    self.pd.HMI_ValueStruct.offset_value,
                )

                self.EncoderRateLimit = False

            elif self.select_prepare.now == self.PREPARE_CASE_PLA:  # PLA preheat
                self.pd.preheat("PLA")

            elif self.select_prepare.now == self.PREPARE_CASE_TPU:  # TPU preheat
                self.pd.preheat("TPU")

            elif self.select_prepare.now == self.PREPARE_CASE_COOL:  # Cool
                if self.pd.HAS_FAN:
                    self.pd.zero_fan_speeds()
                self.pd.disable_all_heaters()

            elif self.select_prepare.now == self.PREPARE_PLUGIN:  # Plugin row
                self.Run_Attached_Row("prepare")

            elif self.select_prepare.now == self.PREPARE_CASE_LANG:  # Toggle Language
                #self.HMI_ToggleLanguage()
                self.Draw_Prepare_Menu()

    def HMI_Control(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_control.inc(1 + self.CONTROL_CASE_TOTAL + self.Attached_Count("control")):
                if (
                    self.select_control.now > self.MROWS
                    and self.select_control.now > self.index_control
                ):
                    self.index_control = self.select_control.now
                    self.Scroll_Menu(self.scroll_up)
                    self.Draw_Menu_Icon(
                        self.MROWS, self.icon_temperature + self.index_control - 1
                    )
                    self.Draw_More_Icon(
                        self.CONTROL_CASE_TEMP + self.MROWS - self.index_control
                    )  # Temperature >
                    self.Draw_More_Icon(
                        self.CONTROL_CASE_MOVE + self.MROWS - self.index_control
                    )  # Motion >
                    if self.index_control > self.MROWS:
                        self.Draw_More_Icon(
                            self.CONTROL_CASE_INFO + self.MROWS - self.index_control
                        )  # Info >
                        self.lcd.move_screen_area(
                            1,
                            0,
                            104,
                            24,
                            114,
                            self.LBLX,
                            self.MBASE(self.CONTROL_CASE_INFO - 1),
                        )
                else:
                    self.Move_Highlight(
                        1, self.select_control.now + self.MROWS - self.index_control
                    )
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_control.dec():
                if self.select_control.now < self.index_control - self.MROWS:
                    self.index_control -= 1
                    self.Scroll_Menu(self.scroll_down)
                    if self.index_control == self.MROWS:
                        self.Draw_Back_First()
                    else:
                        self.Draw_Menu_Line(
                            0, self.icon_temperature + self.select_control.now - 1
                        )
                    self.Draw_More_Icon(
                        0 + self.MROWS - self.index_control + 1
                    )  # Temperature >
                    self.Draw_More_Icon(
                        1 + self.MROWS - self.index_control + 1
                    )  # Motion >
                else:
                    self.Move_Highlight(
                        -1, self.select_control.now + self.MROWS - self.index_control
                    )
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_control.now == 0:  # Back
                self.select_page.set(2)
                self.Goto_MainMenu()
            if self.select_control.now == self.CONTROL_CASE_TEMP:  # Temperature
                self.checkkey = self.TemperatureID
                self.pd.HMI_ValueStruct.show_mode = -1
                self.select_temp.reset()
                self.Draw_Temperature_Menu()
            if self.select_control.now == self.CONTROL_CASE_MOVE:  # Motion
                self.checkkey = self.Motion
                self.select_motion.reset()
                self.Draw_Motion_Menu()
            if self.select_control.now == self.CONTROL_CASE_INFO:  # Info
                self.checkkey = self.Info
                self.Draw_Info_Menu()
            if self.select_control.now == self.CONTROL_PLUGIN:  # Plugin row
                self.Run_Attached_Row("control")

    def HMI_FeatureNotAvailable(self):
        """
        Handles the "feature not available" popup.
        This method is called when the user enters a menu that
        is not implemented yet in the display interface. After
        the user presses the confirmation, he needs to go back to
        where he came from.
        """
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_ENTER:
            self.checkkey = self.popup_caller
            if self.popup_caller == self.MainMenu:
                self.Goto_MainMenu()
            if self.popup_caller == self.Motion:
                self.Draw_Motion_Menu()

    def HMI_Info(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_ENTER:
            if self.pd.HAS_ONESTEP_LEVELING:
                self.checkkey = self.Control
                self.select_control.set(self.CONTROL_CASE_INFO)
                self.Draw_Control_Menu()
            else:
                self.select_page.set(3)
                self.Goto_MainMenu()

    def HMI_Printing(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if self.pd.HMI_flag.done_confirm_flag:
            if encoder_state == self.ENCODER_DIFF_ENTER:
                self.pd.HMI_flag.done_confirm_flag = False
                self.dwin_abort_flag = True  # Reset feedrate, return to Home
            return

        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_print.inc(3):
                if self.select_print.now == 0:
                    self.show_tune()
                elif self.select_print.now == 1:
                    self.show_tune()
                    if self.pd.printingIsPaused():
                        self.show_continue()
                    else:
                        self.show_pause()
                elif self.select_print.now == 2:
                    if self.pd.printingIsPaused():
                        self.show_continue()
                    else:
                        self.show_pause()
                    self.show_stop()
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_print.dec():
                if self.select_print.now == 0:
                    self.show_tune()
                    if self.pd.printingIsPaused():
                        self.show_continue()
                    else:
                        self.show_pause()
                elif self.select_print.now == 1:
                    if self.pd.printingIsPaused():
                        self.show_continue()
                    else:
                        self.show_pause()
                    self.show_stop()
                elif self.select_print.now == 2:
                    self.show_stop()
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_print.now == 0:  # Tune
                self.checkkey = self.Tune
                self.pd.HMI_ValueStruct.show_mode = 0
                self.select_tune.reset()
                self.index_tune = self.MROWS
                self.Draw_Tune_Menu()
            elif self.select_print.now == 1:  # Pause
                if self.pd.HMI_flag.pause_flag:
                    self.show_pause()
                    self.pd.resume_job()
                else:
                    self.pd.HMI_flag.select_flag = True
                    self.checkkey = self.Print_window
                    self.Popup_window_PauseOrStop()
            elif self.select_print.now == 2:  # Stop
                self.pd.HMI_flag.select_flag = True
                self.checkkey = self.Print_window
                self.Popup_window_PauseOrStop()

    def HMI_PrintPreview(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        elif encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.select_cancel.set(1)
            self.select_confirm.reset()
            self.Draw_Print_Confirmation_Buttons()
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.select_confirm.set(1)
            self.select_cancel.reset()
            self.Draw_Print_Confirmation_Buttons()
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_confirm.now:
                self.pd.HMI_flag.heat_flag = True
                self.pd.HMI_flag.print_finish = False
                self.pd.HMI_ValueStruct.show_mode = 0

                self.pd.printSelectedFile()
                self.Goto_PrintProcess()
            else:
                self.pd.selectedFile = None
                self.checkkey = self.SelectFile
                self.Draw_Print_File_Menu()
    def HMI_ManualProbe(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO or self.manual_probe == None:
            return

        step = self.MANUAL_PROBE_STEPS[self.manual_probe_step_index]
        current_pos = self.manual_probe.status["z_position"]
        min_z = self.stepper_z.getfloat("position_min", self.pd.Z_MIN_POS, note_valid=False)
        max_z = self.stepper_z.getfloat("position_max", self.pd.Z_MAX_POS, note_valid=False)
        update = False
        error = False

        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if math.floor(current_pos - step) <= min_z:
                self.error(f"Ignoring move '{current_pos - step}' as it is lower than Z limit '{min_z}'!")
                error = True
            else:
                self.gcode.run_script_from_command(f"TESTZ Z=-{step}")
            update = True
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            step = self.MANUAL_PROBE_STEPS[self.manual_probe_step_index]
            if math.ceil(current_pos + step) >= max_z:
                self.error(f"Ignoring move '{current_pos + step}' as it is greater than Z limit '{max_z}'!")
                error = True
            else:
                self.gcode.run_script_from_command(f"TESTZ Z={step}")
            update = True
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            self.manual_probe_step_index = (self.manual_probe_step_index + 1) % len(self.MANUAL_PROBE_STEPS)
            update = True
        elif encoder_state == self.ENCODER_DIFF_LONG_ENTER:
            self.gcode.run_script_from_command("ACCEPT")
            self.Goto_MainMenu()

        if update:
            self.Draw_Manual_Probe_Menu(draw_static_elements=False, draw_error=error)

    def HMI_MessagePopup(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        if encoder_state == self.ENCODER_DIFF_ENTER:
            self.checkkey = self.popup_caller
            if self.popup_caller == self.Motion:
                self.Draw_Motion_Menu()
            elif self.popup_caller == self.Misc:
                self.Draw_Misc_Menu()
            elif self.popup_caller == self.MeshViewer:
                if self.mesh_busy:
                    self.Draw_Mesh_Busy("Busy")
                else:
                    self.Draw_Mesh_Viewer()
            elif self.popup_caller == self.PluginScreen:
                if self.plugin_stack:
                    self.Draw_Plugin_Menu()
                else:
                    self.Goto_Builtin_Menu(self.plugin_return)
            elif self.popup_caller == self.Info:
                self.Draw_Info_Menu()
            elif self.popup_caller == self.TemperatureID:
                self.Draw_Temperature_Menu()
            elif self.popup_caller == self.Prepare:
                self.Draw_Prepare_Menu()
            elif self.popup_caller == self.Control:
                self.Draw_Control_Menu()
            elif self.popup_caller == self.Tune:
                self.Draw_Tune_Menu()
            else:
                self.Goto_MainMenu()

            self.popup_caller = None

    def HMI_IconFinder(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        
        updated = False
        if encoder_state == self.ENCODER_DIFF_ENTER:
            self.Goto_MainMenu()
        elif encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.select_icon_finder.inc(255)
            updated = True
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.select_icon_finder.dec()
            updated = True

        if updated:
            self.lcd.draw_rectangle(
                1,
                self.color_background_black,
                0, self.HEADER_HEIGHT,
                self.lcd.screen_width,
                self.lcd.screen_height - self.MENU_CHR_W - 15
            )
            self.Draw_IconFinder()

    # Pause and Stop window */
    def HMI_PauseOrStop(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.select_cancel.set(1)
            self.select_confirm.reset()
            self.Draw_Confirm_Cancel_Buttons()
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.select_confirm.set(1)
            self.select_cancel.reset()
            self.Draw_Confirm_Cancel_Buttons()
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_print.now == 1:  # pause window
                if self.pd.HMI_flag.select_flag:
                    self.pd.HMI_flag.pause_action = True
                    self.show_continue()
                    self.pd.pause_job()
                self.Goto_PrintProcess()
            elif self.select_print.now == 2:  # stop window
                if self.pd.HMI_flag.select_flag:
                    self.dwin_abort_flag = True  # Reset feedrate, return to Home
                    self.pd.cancel_job()
                    self.Goto_MainMenu()
                else:
                    self.Goto_PrintProcess()  # cancel stop

    # Tune  */
    def HMI_Tune(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_tune.inc(1 + self.TUNE_CASE_TOTAL + self.Attached_Count("tune")):
                if (
                    self.select_tune.now > self.MROWS
                    and self.select_tune.now > self.index_tune
                ):
                    self.index_tune = self.select_tune.now
                    self.Scroll_Menu(self.scroll_up)
                else:
                    self.Move_Highlight(
                        1, self.select_tune.now + self.MROWS - self.index_tune
                    )
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_tune.dec():
                if self.select_tune.now < self.index_tune - self.MROWS:
                    self.index_tune -= 1
                    self.Scroll_Menu(self.scroll_down)
                    if self.index_tune == self.MROWS:
                        self.Draw_Back_First()
                else:
                    self.Move_Highlight(
                        -1, self.select_tune.now + self.MROWS - self.index_tune
                    )
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_tune.now == 0:  # Back
                self.select_print.set(0)
                self.Goto_PrintProcess()
            elif self.select_tune.now == self.TUNE_CASE_SPEED:  # Print speed
                self.checkkey = self.PrintSpeed
                self.pd.HMI_ValueStruct.print_speed = self.pd.feedrate_percentage
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_white,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(self.TUNE_CASE_SPEED + self.MROWS - self.index_tune) - 8,
                    self.pd.feedrate_percentage,
                )
                self.EncoderRateLimit = False
            elif self.select_tune.now == self.TUNE_CASE_ZOFF:  # z offset
                self.checkkey = self.Homeoffset
                self.lcd.draw_signed_float(
                    True,
                    self.lcd.font_8x8,
                    self.color_white,
                    self.color_background_black,
                    2,
                    3,
                    175,
                    self.MBASE(self.TUNE_CASE_ZOFF) - 10,
                    self.pd.HMI_ValueStruct.offset_value,
                )
            elif self.select_tune.now == self.TUNE_PLUGIN:  # Plugin row
                self.Run_Attached_Row("tune")

    def HMI_PrintSpeed(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        if encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.print_speed += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.print_speed -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.print_speed += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.print_speed -= 10

        elif encoder_state == self.ENCODER_DIFF_ENTER:
            self.checkkey = self.Tune
            self.encoderRate = True
            self.pd.set_feedrate(self.pd.HMI_ValueStruct.print_speed)

        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            200,
            self.MBASE(self.select_tune.now + self.MROWS - self.index_tune) - 8,
            self.pd.HMI_ValueStruct.print_speed,
        )

    def HMI_AxisMove(self):
        """
        Handles the axis movement in the HMI (Human Machine Interface).

        This function checks the encoder state and performs the corresponding action based on the state.
        It updates the display and handles the movement of the X, Y, Z axes, and the extruder.
        """
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        # In case of "nozzle too cold" popup is on the screen
        if self.pd.PREVENT_COLD_EXTRUSION:
            if self.pd.HMI_flag.ETempTooLow_flag:
                # Resuming after "nozzle too cold" popup should clear the flag and draw move menu again
                if encoder_state == self.ENCODER_DIFF_ENTER:
                    self.pd.HMI_flag.ETempTooLow_flag = False
                    self.pd.current_position.e = (
                        self.pd.HMI_ValueStruct.Move_E_scale
                    ) = 0
                    self.Draw_Move_Menu()
                return

        # Avoid flicker by updating only the previous menu
        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_axis.inc(1 + 4):
                self.Move_Highlight(1, self.select_axis.now)
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_axis.dec():
                self.Move_Highlight(-1, self.select_axis.now)
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            selected_line = self.select_axis.now
            if selected_line == 0:  # Back
                self.checkkey = self.Prepare
                self.select_prepare.set(1)
                self.index_prepare = self.MROWS
                self.Draw_Prepare_Menu()
            elif selected_line == 1:  # X axis move
                self.checkkey = self.Move_X
                self.pd.HMI_ValueStruct.Move_X_scale = (
                    self.pd.current_position.x * self.MINUNITMULT
                )
                self.lcd.draw_float_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    1,
                    175,
                    self.MBASE(selected_line) - 10,
                    self.pd.HMI_ValueStruct.Move_X_scale,
                )
                self.EncoderRateLimit = False
            elif selected_line == 2:  # Y axis move
                self.checkkey = self.Move_Y
                self.pd.HMI_ValueStruct.Move_Y_scale = (
                    self.pd.current_position.y * self.MINUNITMULT
                )
                self.lcd.draw_float_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    1,
                    175,
                    self.MBASE(selected_line) - 10,
                    self.pd.HMI_ValueStruct.Move_Y_scale,
                )
                self.EncoderRateLimit = False
            elif selected_line == 3:  # Z axis move
                self.checkkey = self.Move_Z
                self.pd.HMI_ValueStruct.Move_Z_scale = (
                    self.pd.current_position.z * self.MINUNITMULT
                )
                self.lcd.draw_float_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    1,
                    175,
                    self.MBASE(selected_line) - 10,
                    self.pd.HMI_ValueStruct.Move_Z_scale,
                )
                self.EncoderRateLimit = False
            elif selected_line == 4:  # Extruder
                # Check if nozzle is too cold and don't allow extrusion. Popup warning instead
                if self.pd.PREVENT_COLD_EXTRUSION:
                    if (
                        self.pd.thermalManager["temp_hotend"][0]["celsius"]
                        < self.pd.EXTRUDE_MINTEMP
                    ):
                        self.pd.HMI_flag.ETempTooLow_flag = True
                        self.Popup_Window_ETempTooLow()
                        return
                self.checkkey = self.Extruder
                self.pd.HMI_ValueStruct.Move_E_scale = (
                    self.pd.current_position.e * self.MINUNITMULT
                )
                self.lcd.draw_signed_float(
                    False,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    1,
                    175,
                    self.MBASE(selected_line) - 10,
                    self.pd.HMI_ValueStruct.Move_E_scale,
                )
                self.EncoderRateLimit = False

    def HMI_Move_X(self):
        """
        Handles the X axis move logic based on the encoder input.
        """
        encoder_state = self.get_encoder_state()

        if encoder_state == self.ENCODER_DIFF_NO:
            return
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            # Enable change in Move X value, draw text as yellow
            self.checkkey = self.AxisMove
            self.EncoderRateLimit = True
            self.lcd.draw_float_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_yellow,
                self.color_background_black,
                3,
                1,
                175,
                self.MBASE(1) - 10,
                self.pd.HMI_ValueStruct.Move_X_scale,
            )
            self.pd.moveAbsolute("X", self.pd.current_position.x, 5000)

            return
        elif encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.Move_X_scale += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.Move_X_scale -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.Move_X_scale += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.Move_X_scale -= 10

        if (
            self.pd.HMI_ValueStruct.Move_X_scale
            < (self.pd.X_MIN_POS) * self.MINUNITMULT
        ):
            self.pd.HMI_ValueStruct.Move_X_scale = (
                self.pd.X_MIN_POS
            ) * self.MINUNITMULT

        if (
            self.pd.HMI_ValueStruct.Move_X_scale
            > (self.pd.X_MAX_POS) * self.MINUNITMULT
        ):
            self.pd.HMI_ValueStruct.Move_X_scale = (
                self.pd.X_MAX_POS
            ) * self.MINUNITMULT

        self.pd.current_position.x = self.pd.HMI_ValueStruct.Move_X_scale / 10
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_yellow,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(1) - 10,
            self.pd.HMI_ValueStruct.Move_X_scale,
        )

    def HMI_Move_Y(self):
        """
        Handles the Y axis move logic based on the encoder input.
        """
        encoder_state = self.get_encoder_state()

        if encoder_state == self.ENCODER_DIFF_NO:
            return
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            self.checkkey = self.AxisMove
            self.EncoderRateLimit = True
            self.lcd.draw_float_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_yellow,
                self.color_background_black,
                3,
                1,
                175,
                self.MBASE(2) - 10,
                self.pd.HMI_ValueStruct.Move_Y_scale,
            )

            self.pd.moveAbsolute("Y", self.pd.current_position.y, 5000)

            return
        elif encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.Move_Y_scale += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.Move_Y_scale -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.Move_Y_scale += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.Move_Y_scale -= 10

        if (
            self.pd.HMI_ValueStruct.Move_Y_scale
            < (self.pd.Y_MIN_POS) * self.MINUNITMULT
        ):
            self.pd.HMI_ValueStruct.Move_Y_scale = (
                self.pd.Y_MIN_POS
            ) * self.MINUNITMULT

        if (
            self.pd.HMI_ValueStruct.Move_Y_scale
            > (self.pd.Y_MAX_POS) * self.MINUNITMULT
        ):
            self.pd.HMI_ValueStruct.Move_Y_scale = (
                self.pd.Y_MAX_POS
            ) * self.MINUNITMULT

        self.pd.current_position.y = self.pd.HMI_ValueStruct.Move_Y_scale / 10
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_yellow,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(2) - 10,
            self.pd.HMI_ValueStruct.Move_Y_scale,
        )

    def HMI_Move_Z(self):
        """
        Handles the Z axis move logic based on the encoder input.
        """
        encoder_state = self.get_encoder_state()

        if encoder_state == self.ENCODER_DIFF_NO:
            return
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            self.checkkey = self.AxisMove
            self.EncoderRateLimit = True
            self.lcd.draw_float_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_yellow,
                self.color_background_black,
                3,
                1,
                175,
                self.MBASE(3) - 10,
                self.pd.HMI_ValueStruct.Move_Z_scale,
            )
            self.pd.moveAbsolute("Z", self.pd.current_position.z, 600)

            return
        elif encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.Move_Z_scale += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.Move_Z_scale -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.Move_Z_scale += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.Move_Z_scale -= 10

        if (
            self.pd.HMI_ValueStruct.Move_Z_scale
            < (self.pd.Z_MIN_POS) * self.MINUNITMULT
        ):
            self.pd.HMI_ValueStruct.Move_Z_scale = (
                self.pd.Z_MIN_POS
            ) * self.MINUNITMULT

        if (
            self.pd.HMI_ValueStruct.Move_Z_scale
            > (self.pd.Z_MAX_POS) * self.MINUNITMULT
        ):
            self.pd.HMI_ValueStruct.Move_Z_scale = (
                self.pd.Z_MAX_POS
            ) * self.MINUNITMULT

        self.pd.current_position.z = self.pd.HMI_ValueStruct.Move_Z_scale / 10
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_yellow,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(3) - 10,
            self.pd.HMI_ValueStruct.Move_Z_scale,
        )

    def HMI_Move_E(self):
        """
        Handles the Extruder move logic based on the encoder input.
        """
        self.pd.last_E_scale = 0
        encoder_state = self.get_encoder_state()

        if encoder_state == self.ENCODER_DIFF_NO:
            return

        elif encoder_state == self.ENCODER_DIFF_ENTER:
            self.checkkey = self.AxisMove
            self.EncoderRateLimit = True
            self.pd.last_E_scale = self.pd.HMI_ValueStruct.Move_E_scale
            self.lcd.draw_signed_float(
                True,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                3,
                1,
                175,
                self.MBASE(4) - 10,
                self.pd.HMI_ValueStruct.Move_E_scale,
            )
            self.pd.moveAbsolute("E", self.pd.current_position.e, 300)
        elif encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.Move_E_scale += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.Move_E_scale -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.Move_E_scale += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.Move_E_scale -= 10

        if (self.pd.HMI_ValueStruct.Move_E_scale - self.pd.last_E_scale) > (
            self.pd.EXTRUDE_MAXLENGTH
        ) * self.MINUNITMULT:
            self.pd.HMI_ValueStruct.Move_E_scale = (
                self.pd.last_E_scale + (self.pd.EXTRUDE_MAXLENGTH) * self.MINUNITMULT
            )
        elif (self.pd.last_E_scale - self.pd.HMI_ValueStruct.Move_E_scale) > (
            self.pd.EXTRUDE_MAXLENGTH
        ) * self.MINUNITMULT:
            self.pd.HMI_ValueStruct.Move_E_scale = (
                self.pd.last_E_scale - (self.pd.EXTRUDE_MAXLENGTH) * self.MINUNITMULT
            )
        self.pd.current_position.e = self.pd.HMI_ValueStruct.Move_E_scale / 10
        self.lcd.draw_signed_float(
            True,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(4) - 10,
            self.pd.HMI_ValueStruct.Move_E_scale,
        )

    def HMI_Temperature(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_temp.inc(1 + self.TEMP_CASE_TOTAL):
                self.Move_Highlight(1, self.select_temp.now)
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_temp.dec():
                self.Move_Highlight(-1, self.select_temp.now)
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_temp.now == 0:  # back
                self.checkkey = self.Control
                self.select_control.set(1)
                self.index_control = self.MROWS
                self.Draw_Control_Menu()
            elif self.select_temp.now == self.TEMP_CASE_TEMP:  # Nozzle temperature
                self.checkkey = self.ETemp
                self.pd.HMI_ValueStruct.E_Temp = self.pd.thermalManager["temp_hotend"][
                    0
                ]["target"]
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(1) - 8,
                    self.pd.thermalManager["temp_hotend"][0]["target"],
                )
                self.EncoderRateLimit = False
            elif self.select_temp.now == self.TEMP_CASE_BED:  # Bed temperature
                self.checkkey = self.BedTemp
                self.pd.HMI_ValueStruct.Bed_Temp = self.pd.thermalManager["temp_bed"][
                    "target"
                ]
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(2) - 8,
                    self.pd.thermalManager["temp_bed"]["target"],
                )
                self.EncoderRateLimit = False
            elif self.select_temp.now == self.TEMP_CASE_FAN:  # Fan speed
                self.checkkey = self.FanSpeed
                self.pd.HMI_ValueStruct.Fan_speed = self.pd.thermalManager["fan_speed"][
                    0
                ]
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(3) - 8,
                    self.pd.thermalManager["fan_speed"][0],
                )
                self.EncoderRateLimit = False

            elif self.select_temp.now == self.TEMP_CASE_PLA:  # PLA preheat setting
                self.checkkey = self.PLAPreheat
                self.select_PLA.reset()
                self.pd.HMI_ValueStruct.show_mode = -2

                self.Clear_Main_Window()
                self.lcd.draw_icon(
                    False,
                    self.selected_language,
                    self.icon_TEXT_header_PLA_settings,
                    self.HEADER_HEIGHT,
                    1,
                )

                self.Draw_Back_First()
                i = 1
                self.Draw_Menu_Line_With_Only_Icons(
                    i, self.icon_SetEndTemp, self.icon_TEXT_pla_nozzle_temperature
                )  # PLA nozzle temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_white,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(i) - 8,
                    self.pd.material_preset[0].hotend_temp,
                )
                if self.pd.HAS_HEATED_BED:
                    i += 1
                    self.Draw_Menu_Line_With_Only_Icons(
                        i, self.icon_SetBedTemp, self.icon_TEXT_pla_bed_temperature
                    )  # PLA bed temp
                    self.lcd.draw_int_value(
                        True,
                        True,
                        0,
                        self.lcd.font_8x8,
                        self.color_white,
                        self.color_background_black,
                        3,
                        200,
                        self.MBASE(i) - 8,
                        self.pd.material_preset[0].bed_temp,
                    )
                if self.pd.HAS_FAN:
                    i += 1
                    self.Draw_Menu_Line_With_Only_Icons(
                        i, self.icon_FanSpeed, self.icon_TEXT_pla_fan_speed
                    )  # PLA fan speed
                    self.lcd.draw_int_value(
                        True,
                        True,
                        0,
                        self.lcd.font_8x8,
                        self.color_white,
                        self.color_background_black,
                        3,
                        200,
                        self.MBASE(i) - 8,
                        self.pd.material_preset[0].fan_speed,
                    )
                i += 1
                self.Draw_Menu_Line_With_Only_Icons(
                    i, self.icon_write_eeprom, self.icon_TEXT_save_pla_parameters
                )  # Save PLA configuration
            elif self.select_temp.now == self.TEMP_CASE_TPU:  # TPU preheat setting
                self.checkkey = self.TPUPreheat
                self.select_TPU.reset()
                self.pd.HMI_ValueStruct.show_mode = -3
                self.Clear_Main_Window()
                self.lcd.draw_icon(
                    False,
                    self.selected_language,
                    self.icon_TEXT_header_TPU_settings,
                    self.HEADER_HEIGHT,
                    1,
                )

                self.Draw_Back_First()
                i = 1
                self.Draw_Menu_Line_With_Only_Icons(
                    i, self.icon_SetEndTemp, self.icon_TEXT_tpu_nozzle_temperature
                )  # TPU nozzle temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_white,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(i) - 8,
                    self.pd.material_preset[1].hotend_temp,
                )
                if self.pd.HAS_HEATED_BED:
                    i += 1
                    self.Draw_Menu_Line_With_Only_Icons(
                        i, self.icon_SetBedTemp, self.icon_TEXT_tpu_bed_temperature
                    )  # TPU bed temp
                    self.lcd.draw_int_value(
                        True,
                        True,
                        0,
                        self.lcd.font_8x8,
                        self.color_white,
                        self.color_background_black,
                        3,
                        200,
                        self.MBASE(i) - 8,
                        self.pd.material_preset[1].bed_temp,
                    )
                if self.pd.HAS_FAN:
                    i += 1
                    self.Draw_Menu_Line_With_Only_Icons(
                        i, self.icon_FanSpeed, self.icon_TEXT_tpu_fan_speed
                    )  # TPU fan speed
                    self.lcd.draw_int_value(
                        True,
                        True,
                        0,
                        self.lcd.font_8x8,
                        self.color_white,
                        self.color_background_black,
                        3,
                        200,
                        self.MBASE(i) - 8,
                        self.pd.material_preset[1].fan_speed,
                    )
                i += 1
                self.Draw_Menu_Line_With_Only_Icons(
                    i, self.icon_write_eeprom, self.icon_TEXT_save_tpu_parameters
                )  # Save TPU configuration

    def HMI_PLAPreheatSetting(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        # Avoid flicker by updating only the previous menu
        elif encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_PLA.inc(1 + self.PREHEAT_CASE_TOTAL):
                self.Move_Highlight(1, self.select_PLA.now)
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_PLA.dec():
                self.Move_Highlight(-1, self.select_PLA.now)
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_PLA.now == 0:  # Back
                self.checkkey = self.TemperatureID
                self.select_temp.now = self.TEMP_CASE_PLA
                self.pd.HMI_ValueStruct.show_mode = -1
                self.Draw_Temperature_Menu()
            elif self.select_PLA.now == self.PREHEAT_CASE_TEMP:  # Nozzle temperature
                self.checkkey = self.ETemp
                self.pd.HMI_ValueStruct.E_Temp = self.pd.material_preset[0].hotend_temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(self.PREHEAT_CASE_TEMP) - 8,
                    self.pd.material_preset[0].hotend_temp,
                )
                self.EncoderRateLimit = False
            elif self.select_PLA.now == self.PREHEAT_CASE_BED:  # Bed temperature
                self.checkkey = self.BedTemp
                self.pd.HMI_ValueStruct.Bed_Temp = self.pd.material_preset[0].bed_temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(self.PREHEAT_CASE_BED) - 8,
                    self.pd.material_preset[0].bed_temp,
                )
                self.EncoderRateLimit = False
            elif self.select_PLA.now == self.PREHEAT_CASE_FAN:  # Fan speed
                self.checkkey = self.FanSpeed
                self.pd.HMI_ValueStruct.Fan_speed = self.pd.material_preset[0].fan_speed
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(self.PREHEAT_CASE_FAN) - 8,
                    self.pd.material_preset[0].fan_speed,
                )
                self.EncoderRateLimit = False
            elif (
                self.select_PLA.now == self.PREHEAT_CASE_SAVE
            ):  # Save PLA configuration
                success = self.pd.save_settings()
                #self.HMI_AudioFeedback(success)

    def HMI_TPUPreheatSetting(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        # Avoid flicker by updating only the previous menu
        elif encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_TPU.inc(1 + self.PREHEAT_CASE_TOTAL):
                self.Move_Highlight(1, self.select_TPU.now)
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_TPU.dec():
                self.Move_Highlight(-1, self.select_TPU.now)
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_TPU.now == 0:  # Back
                self.checkkey = self.TemperatureID
                self.select_temp.now = self.TEMP_CASE_TPU
                self.pd.HMI_ValueStruct.show_mode = -1
                self.Draw_Temperature_Menu()

            elif self.select_TPU.now == self.PREHEAT_CASE_TEMP:  # Nozzle temperature
                self.checkkey = self.ETemp
                self.pd.HMI_ValueStruct.E_Temp = self.pd.material_preset[1].hotend_temp
                print(self.pd.HMI_ValueStruct.E_Temp)
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(self.PREHEAT_CASE_TEMP) - 8,
                    self.pd.material_preset[1].hotend_temp,
                )
                self.EncoderRateLimit = False
            elif self.select_TPU.now == self.PREHEAT_CASE_BED:  # Bed temperature
                self.checkkey = self.BedTemp
                self.pd.HMI_ValueStruct.Bed_Temp = self.pd.material_preset[1].bed_temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(self.PREHEAT_CASE_BED) - 8,
                    self.pd.material_preset[1].bed_temp,
                )
                self.EncoderRateLimit = False
            elif self.select_TPU.now == self.PREHEAT_CASE_FAN:  # Fan speed
                self.checkkey = self.FanSpeed
                self.pd.HMI_ValueStruct.Fan_speed = self.pd.material_preset[1].fan_speed
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(self.PREHEAT_CASE_FAN) - 8,
                    self.pd.material_preset[1].fan_speed,
                )
                self.EncoderRateLimit = False
            elif (
                self.select_TPU.now == self.PREHEAT_CASE_SAVE
            ):  # Save PLA configuration
                success = self.pd.save_settings()
                #self.HMI_AudioFeedback(success)

    def HMI_ETemp(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        if self.pd.HMI_ValueStruct.show_mode == -1:
            temp_line = self.TEMP_CASE_TEMP
        elif self.pd.HMI_ValueStruct.show_mode == -2:
            temp_line = self.PREHEAT_CASE_TEMP
        elif self.pd.HMI_ValueStruct.show_mode == -3:
            temp_line = self.PREHEAT_CASE_TEMP
        else:
            temp_line = self.TUNE_CASE_TEMP + self.MROWS - self.index_tune

        if encoder_state == self.ENCODER_DIFF_ENTER:
            self.EncoderRateLimit = True
            if self.pd.HMI_ValueStruct.show_mode == -1:  # temperature
                self.checkkey = self.TemperatureID
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(temp_line) - 8,
                    self.pd.HMI_ValueStruct.E_Temp,
                )
                self.pd.setExtTemp(self.pd.HMI_ValueStruct.E_Temp)
            elif self.pd.HMI_ValueStruct.show_mode == -2:
                self.checkkey = self.PLAPreheat
                self.pd.material_preset[0].hotend_temp = self.pd.HMI_ValueStruct.E_Temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(temp_line) - 8,
                    self.pd.material_preset[0].hotend_temp,
                )
                return
            elif self.pd.HMI_ValueStruct.show_mode == -3:
                self.checkkey = self.TPUPreheat
                self.pd.material_preset[1].hotend_temp = self.pd.HMI_ValueStruct.E_Temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(temp_line) - 8,
                    self.pd.material_preset[1].hotend_temp,
                )
                return
            else:  # tune
                self.checkkey = self.Tune
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(temp_line) - 8,
                    self.pd.HMI_ValueStruct.E_Temp,
                )
                # self.pd.setTargetHotend(self.pd.HMI_ValueStruct.E_Temp, 0)
            return
        elif encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.E_Temp += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.E_Temp -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.E_Temp += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.E_Temp -= 10

        # E_Temp limit
        if self.pd.HMI_ValueStruct.E_Temp > self.pd.MAX_E_TEMP:
            self.pd.HMI_ValueStruct.E_Temp = self.pd.MAX_E_TEMP
        if self.pd.HMI_ValueStruct.E_Temp < self.pd.MIN_E_TEMP:
            self.pd.HMI_ValueStruct.E_Temp = self.pd.MIN_E_TEMP
        # E_Temp value
        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_yellow,
            self.color_background_black,
            3,
            200,
            self.MBASE(temp_line) - 8,
            self.pd.HMI_ValueStruct.E_Temp,
        )

    def HMI_BedTemp(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

        if self.pd.HMI_ValueStruct.show_mode == -1:
            bed_line = self.TEMP_CASE_BED
        elif self.pd.HMI_ValueStruct.show_mode == -2:
            bed_line = self.PREHEAT_CASE_BED
        elif self.pd.HMI_ValueStruct.show_mode == -3:
            bed_line = self.PREHEAT_CASE_BED
        else:
            bed_line = self.TUNE_CASE_TEMP + self.MROWS - self.index_tune

        if encoder_state == self.ENCODER_DIFF_ENTER:
            self.EncoderRateLimit = True
            if self.pd.HMI_ValueStruct.show_mode == -1:  # temperature
                self.checkkey = self.TemperatureID
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(bed_line) - 8,
                    self.pd.HMI_ValueStruct.Bed_Temp,
                )
                self.pd.setBedTemp(self.pd.HMI_ValueStruct.Bed_Temp)
            elif self.pd.HMI_ValueStruct.show_mode == -2:
                self.checkkey = self.PLAPreheat
                self.pd.material_preset[0].bed_temp = self.pd.HMI_ValueStruct.Bed_Temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(bed_line) - 8,
                    self.pd.material_preset[0].bed_temp,
                )
                return
            elif self.pd.HMI_ValueStruct.show_mode == -3:
                self.checkkey = self.TPUPreheat
                self.pd.material_preset[1].bed_temp = self.pd.HMI_ValueStruct.Bed_Temp
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(bed_line) - 8,
                    self.pd.material_preset[1].bed_temp,
                )
                return
            else:  # tune
                self.checkkey = self.Tune
                self.lcd.draw_int_value(
                    True,
                    True,
                    0,
                    self.lcd.font_8x8,
                    self.color_yellow,
                    self.color_background_black,
                    3,
                    200,
                    self.MBASE(bed_line) - 8,
                    self.pd.HMI_ValueStruct.Bed_Temp,
                )
                # self.pd.setTargetHotend(self.pd.HMI_ValueStruct.Bed_Temp, 0)
            return
        elif encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.Bed_Temp += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.Bed_Temp -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.Bed_Temp += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.Bed_Temp -= 10

        # Bed_Temp limit
        if self.pd.HMI_ValueStruct.Bed_Temp > self.pd.BED_MAX_TARGET:
            self.pd.HMI_ValueStruct.Bed_Temp = self.pd.BED_MAX_TARGET
        if self.pd.HMI_ValueStruct.Bed_Temp < self.pd.MIN_BED_TEMP:
            self.pd.HMI_ValueStruct.Bed_Temp = self.pd.MIN_BED_TEMP
        # Bed_Temp value
        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_yellow,
            self.color_background_black,
            3,
            200,
            self.MBASE(bed_line) - 8,
            self.pd.HMI_ValueStruct.Bed_Temp,
        )

    # ---------------------Todo--------------------------------#

    def HMI_Motion(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_CW or encoder_state == self.ENCODER_DIFF_FAST_CW:
            if self.select_motion.inc(1 + self.MOTION_CASE_TOTAL):
                self.Move_Highlight(1, self.select_motion.now)
        elif encoder_state == self.ENCODER_DIFF_CCW or encoder_state == self.ENCODER_DIFF_FAST_CCW:
            if self.select_motion.dec():
                self.Move_Highlight(-1, self.select_motion.now)
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_motion.now == 0:  # back
                self.checkkey = self.Control
                self.select_control.set(self.CONTROL_CASE_MOVE)
                self.index_control = self.MROWS
                self.Draw_Control_Menu()
            else:
                # Max speed, acceleration and steps per mm menu
                # are not implemented yet. Popup a "feature not
                # available" window and return to motion menu
                # when confirm is pressed.
                self.popup_caller = self.Motion
                self.checkkey = self.FeatureNotAvailable
                self.Draw_FeatureNotAvailable_Popup()

    def HMI_Zoffset(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        zoff_line = 0
        if self.pd.HMI_ValueStruct.show_mode == -4:
            zoff_line = self.PREPARE_CASE_ZOFF + self.MROWS - self.index_prepare
        else:
            zoff_line = self.TUNE_CASE_ZOFF + self.MROWS - self.index_tune

        if encoder_state == self.ENCODER_DIFF_ENTER:
            self.EncoderRateLimit = True
            if self.pd.HAS_BED_PROBE:
                self.pd.offset_z(self.dwin_zoffset)
            else:
                self.pd.setZOffset(self.dwin_zoffset)  # manually set

            self.checkkey = (
                self.Prepare if self.pd.HMI_ValueStruct.show_mode == -4 else self.Tune
            )
            self.lcd.draw_signed_float(
                True,
                self.lcd.font_8x8,
                self.color_yellow,
                self.color_background_black,
                2,
                3,
                175,
                self.MBASE(zoff_line) - 10,
                self.pd.HMI_ValueStruct.offset_value,
            )

            return
        elif encoder_state == self.ENCODER_DIFF_CW:
            self.pd.HMI_ValueStruct.offset_value += 1
        elif encoder_state == self.ENCODER_DIFF_CCW:
            self.pd.HMI_ValueStruct.offset_value -= 1
        elif encoder_state == self.ENCODER_DIFF_FAST_CW:
            self.pd.HMI_ValueStruct.offset_value += 10
        elif encoder_state == self.ENCODER_DIFF_FAST_CCW:
            self.pd.HMI_ValueStruct.offset_value -= 10

        if (
            self.pd.HMI_ValueStruct.offset_value
            < (self.pd.Z_PROBE_OFFSET_RANGE_MIN) * 1000
        ):
            self.pd.HMI_ValueStruct.offset_value = (
                self.pd.Z_PROBE_OFFSET_RANGE_MIN * 1000
            )
        elif (
            self.pd.HMI_ValueStruct.offset_value
            > (self.pd.Z_PROBE_OFFSET_RANGE_MAX) * 1000
        ):
            self.pd.HMI_ValueStruct.offset_value = (
                self.pd.Z_PROBE_OFFSET_RANGE_MAX * 1000
            )

        self.last_zoffset = self.dwin_zoffset
        self.dwin_zoffset = self.pd.HMI_ValueStruct.offset_value / 1000.0
        if self.pd.HAS_BED_PROBE:
            self.pd.add_mm("Z", self.dwin_zoffset - self.last_zoffset)

        self.lcd.draw_signed_float(
            True,
            self.lcd.font_8x8,
            self.color_yellow,
            self.color_background_black,
            2,
            3,
            175,
            self.MBASE(zoff_line) - 10,
            self.pd.HMI_ValueStruct.offset_value,
        )

    def HMI_MaxSpeed(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

    def HMI_MaxAcceleration(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

    def HMI_MaxJerk(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

    def HMI_Step(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

    def HMI_MaxFeedspeedXYZE(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

    def HMI_MaxAccelerationXYZE(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

    def HMI_MaxJerkXYZE(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return

    def HMI_StepXYZE(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return


    # --------------------------------------------------------------#

    def Draw_Status_Area(self, with_update=True):
        #  Clear the bottom area of the screen
        self.lcd.draw_rectangle(
            1,
            self.color_background_black,
            0,
            self.STATUS_Y,
            self.lcd.screen_width,
            self.lcd.screen_height - 1,
        )

        # nozzle temp area
        if self.pd.nozzleIsHeating():
            self.lcd.draw_icon(True, self.GIF_ICON, self.icon_nozzle_heating_0, 6, 262)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_hotend_temp, 6, 262)

        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_yellow if self.pd.nozzleIsHeating() else self.color_white,
            self.color_background_black,
            3,
            26,
            268,
            self.pd.thermalManager["temp_hotend"][0]["celsius"],
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            26 + 3 * self.STAT_CHR_W + 4,
            268,
            "/",
        )
        self.lcd.draw_int_value(
            False,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            26 + 3 * self.STAT_CHR_W + 5,
            268,
            self.pd.thermalManager["temp_hotend"][0]["target"],
        )

        # bed temp area
        if self.pd.bedIsHeating():
            self.lcd.draw_icon(True, self.GIF_ICON, self.icon_bed_heating_0, 6, 294)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_bedtemp, 6, 294)

        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_yellow if self.pd.bedIsHeating() else self.color_white,
            self.color_background_black,
            3,
            26,
            300,
            self.pd.thermalManager["temp_bed"]["celsius"],
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            26 + 3 * self.STAT_CHR_W + 4,
            300,
            "/",
        )
        self.lcd.draw_int_value(
            False,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            26 + 3 * self.STAT_CHR_W + 5,
            300,
            self.pd.thermalManager["temp_bed"]["target"],
        )

        # speed area
        self.lcd.draw_icon(True, self.ICON, self.icon_speed, 99, 262)
        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            99 + 2 * self.STAT_CHR_W,
            268,
            self.pd.feedrate_percentage,
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            99 + 5 * self.STAT_CHR_W + 2,
            268,
            "%",
        )

        # extrude area
        self.lcd.draw_icon(True, self.ICON, self.icon_MaxSpeedE, 99, 294)
        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            99 + 2 * self.STAT_CHR_W,
            300,
            self.pd.extrusion_multiplier,
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            99 + 5 * self.STAT_CHR_W + 2,
            300,
            "%",
        )

        # fan speed area
        self.lcd.draw_icon(True, self.ICON, self.icon_FanSpeed, 165, 262)
        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            165 + 2 * self.STAT_CHR_W,
            268,
            self.pd.fan_speed,
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            165 + 5 * self.STAT_CHR_W + 2,
            268,
            "%",
        )

        # Z offset area
        self.lcd.draw_icon(True, self.ICON, self.icon_z_offset, 165, 294)
        self.lcd.draw_signed_float(
            True,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            1,
            3,
            191,
            300,
            self.pd.BABY_Z_VAR * 1000,
        )

        if with_update:
            time.sleep(0.005)

    def Draw_Title(self, title):
        self.lcd.draw_string(
            False,
            self.lcd.font_12x24,
            self.color_white,
            self.color_background_grey,
            14,
            4,
            title,
        )

    def Draw_Popup_Bkgd_105(self):
        self.lcd.draw_rectangle(
            1,
            self.color_popup_background,
            6,
            self.HEADER_HEIGHT + 6,
            self.lcd.screen_width - 6,
            self.STATUS_Y + 78,
        )

    def Draw_More_Icon(self, line):
        self.lcd.draw_icon(True, self.ICON, self.icon_more, 206, self.MBASE(line) - 14)

    def Draw_Menu_Cursor(self, line):
        self.lcd.draw_rectangle(
            1,
            self.Rectangle_color,
            0,
            self.MBASE(line) - 18,
            10,
            self.MBASE(line + 1) - 20,
        )

    def Draw_Menu_Icon(self, line, icon):
        self.lcd.draw_icon(True, self.ICON, icon, 20, self.MBASE(line) - 14)

    def Draw_Menu_Text_Icon(self, line, text_icon):
        self.lcd.draw_icon(
            True, self.selected_language, text_icon, self.LBLX, self.MBASE(line) - 16
        )

    def Draw_Menu_Line(self, line, icon=False, label=False):
        if label:
            self.lcd.draw_rectangle(
                1,
                self.color_background_black,
                self.LBLX,
                self.MBASE(line) - 5,
                self.lcd.screen_width,
                self.MBASE(line + 1) - 22,
            )
            self.lcd.draw_string(
                True,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                self.LBLX,
                self.MBASE(line) - 5,
                label,
            )
        if icon:
            self.Draw_Menu_Icon(line, icon)
        self.lcd.draw_line(
            self.color_line,
            15,
            self.MBASE(line + 1) - 22,
            235,
            self.MBASE(line + 1) - 22,
        )

    def Draw_Menu_Line_With_Only_Icons(
        self, line, icon_left=False, text_icon=False, dividing_line=True
    ):
        if icon_left:
            self.Draw_Menu_Icon(line, icon_left)
        if text_icon:
            self.lcd.draw_rectangle(
                1,
                self.color_background_black,
                self.LBLX,
                self.MBASE(line) - 5,
                self.lcd.screen_width,
                self.MBASE(line + 1) - 22,
            )
            self.Draw_Menu_Text_Icon(line, text_icon)
        if dividing_line:
            self.lcd.draw_line(
                self.color_line,
                15,
                self.MBASE(line + 1) - 22,
                235,
                self.MBASE(line + 1) - 22,
            )

    # Draw "Back" line at the top
    def Draw_Back_First(self, is_sel=True):
        self.Draw_Menu_Line_With_Only_Icons(0, self.icon_back, self.icon_TEXT_back)

        if is_sel:
            self.Draw_Menu_Cursor(0)

    def draw_move_en(self, line):
        self.lcd.move_screen_area(1, 69, 61, 102, 71, self.LBLX, line)  # "Move"

    def draw_max_en(self, line):
        self.lcd.move_screen_area(1, 245, 119, 269, 129, self.LBLX, line)  # "Max"

    def draw_max_accel_en(self, line):
        self.draw_max_en(line)
        self.lcd.move_screen_area(
            1, 1, 135, 79, 145, self.LBLX + 27, line
        )  # "Acceleration"

    def draw_speed_en(self, inset, line):
        self.lcd.move_screen_area(
            1, 184, 119, 224, 132, self.LBLX + inset, line
        )  # "Speed"

    def draw_jerk_en(self, line):
        self.lcd.move_screen_area(1, 64, 119, 106, 129, self.LBLX + 27, line)  # "Jerk"

    def draw_steps_per_mm(self, line):
        self.lcd.move_screen_area(
            1, 1, 151, 101, 161, self.LBLX, line
        )  # "Steps-per-mm"

    # Display an SD item
    def Draw_SDItem(self, item, row=0):
        fl = self.pd.GetFiles()[item]
        if len(self.pd.fl[item].split('/')) > self.pd.subdirIndex + 1:
            self.Draw_Menu_Line(row, self.icon_more, fl)
        else:
            self.Draw_Menu_Line(row, self.icon_file, fl)

    # Display a Misc menu item: the mesh entries, plugins, then the custom macros
    def Draw_Misc_Item(self, item, row=0):
        icon, label, _ = self.Misc_Items()[item]
        self.Draw_Menu_Line(row, icon, label)

    def Draw_Confirm_Cancel_Buttons(self):
        if self.select_confirm.now == 1:
            c1 = self.color_white
            c2 = self.color_popup_background
        elif self.select_cancel.now == 1:
            c1 = self.color_popup_background
            c2 = self.color_white
        else:
            c1 = self.color_popup_background
            c2 = self.color_popup_background
        self.lcd.draw_rectangle(1, c1, 28, 152, 113, 187)
        self.lcd.draw_rectangle(1, c2, 128, 152, 213, 187)
        self.lcd.draw_icon(
            True,
            self.selected_language,
            self.icon_confirm_button,
            30,
            self.HEADER_HEIGHT + 130,
        )
        self.lcd.draw_icon(
            True,
            self.selected_language,
            self.icon_cancel_button,
            130,
            self.HEADER_HEIGHT + 130,
        )

    def Draw_Print_Confirmation_Buttons(self):
        if self.select_confirm.now:
            c1 = self.color_white
            c2 = self.color_popup_background
        elif self.select_cancel.now == 1:
            c1 = self.color_popup_background
            c2 = self.color_white
        else:
            c1 = self.color_popup_background
            c2 = self.color_popup_background
        self.lcd.draw_rectangle(1, c1, 12, 225, 97, 260)
        self.lcd.draw_rectangle(1, c2, 136, 225, 221, 260)
        self.lcd.draw_icon(
            True,
            self.selected_language,
            self.icon_confirm_button,
            14,
            227
        )
        self.lcd.draw_icon(
            True,
            self.selected_language,
            self.icon_cancel_button,
            138,
            227
        )          

    def Draw_Printing_Screen(self):
        # Tune
        self.lcd.draw_icon(True, self.ICON, self.icon_tune, 12, 191)
        self.lcd.draw_icon(False, self.selected_language, self.icon_TEXT_Tune, 12, 225)
        # Pause
        self.lcd.draw_icon(True, self.ICON, self.icon_pause, 86, 191)
        self.lcd.draw_icon(False, self.selected_language, self.icon_TEXT_Pause, 86, 225)
        # Stop
        self.lcd.draw_icon(True, self.ICON, self.icon_stop, 160, 191)
        self.lcd.draw_icon(False, self.selected_language, self.icon_TEXT_Stop, 160, 225)
        # Print elapsed time
        self.lcd.draw_icon(True, self.ICON, self.icon_print_time, 117, 77)
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_text_printing_time, 170, 61
        )
        # Print remain time
        self.lcd.draw_icon(True, self.ICON, self.icon_remain_time, 117, 138)
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_text_remain_time, 170, 122
        )

    def Draw_Print_ProgressBar(self, Percentrecord=None):
        if not Percentrecord:
            Percentrecord = self.pd.getPercent()
        progress_icon_id = self.icon_progress_0 + Percentrecord
        self.lcd.draw_icon(True, self.GIF_ICON, progress_icon_id, 12, 75)

    def Draw_Print_ProgressElapsed(self):
        elapsed = self.pd.duration()  # print timer
        self.lcd.draw_int_value(
            True,
            True,
            1,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            2,
            160,
            100,
            elapsed / 3600,
        )
        self.lcd.draw_string(
            True,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            183,
            100,
            ":",
        )
        self.lcd.draw_int_value(
            True,
            True,
            1,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            2,
            190,
            100,
            (elapsed % 3600) / 60,
        )

    def Draw_Print_ProgressRemain(self):
        remain_time = self.pd.remain()
        if not remain_time:
            return  # time remaining is None during warmup.
        self.lcd.draw_int_value(
            True,
            True,
            1,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            2,
            160,
            166,
            remain_time / 3600,
        )
        self.lcd.draw_string(
            True,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            183,
            166,
            ":",
        )
        self.lcd.draw_int_value(
            True,
            True,
            1,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            2,
            190,
            166,
            (remain_time % 3600) / 60,
        )

    def Draw_Print_Preview(self):
        self.Clear_Main_Window()

        

        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            self.MENU_CHR_W,
            self.MENU_CHR_W,
            self.lcd.screen_width / 2,
            self.HEADER_HEIGHT / 2,
            self.pd.selectedFile.split('/')[-1][:28]
        )

        self.lcd.draw_icon(   # Draw preview image
            False,
            self.ICON,
            self.icon_preview_placeholder,
            self.lcd.screen_width / 2 - 48,
            30
        )

        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_estimated_time,
            12, 134
        )
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_filament_used,
            12, 159
        )
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_layer_height,
            12, 184
        )

        self.pd.scanMetadata()

        # Show print information
        self.lcd.draw_string(
            False,
            self.lcd.font_6x12,
            self.color_white,
            self.color_background_black,
            self.lcd.screen_width - 80 if self.pd.metadata['estimated_time'] else 205,
            134 + 5,
            self.pd.metadata['estimated_time'] if self.pd.metadata['estimated_time'] else "N/A"
        )

        self.lcd.draw_string(
            False,
            self.lcd.font_6x12,
            self.color_white,
            self.color_background_black,
            self.lcd.screen_width - 80 if self.pd.metadata['filament_used'] else 205,
            159 + 5,
            self.pd.metadata['filament_used'] if self.pd.metadata['filament_used'] else "N/A"
        )

        self.lcd.draw_string(
            False,
            self.lcd.font_6x12,
            self.color_white,
            self.color_background_black,
            self.lcd.screen_width - 80 if self.pd.metadata['layer_height'] else 205,
            184 + 5,
            self.pd.metadata['layer_height'] if self.pd.metadata['layer_height'] else 'N/A'
        )

        self.select_confirm.set(1)
        self.select_cancel.reset()

        self.Draw_Print_Confirmation_Buttons()

        self.Draw_Status_Area()

    def Draw_Print_File_Menu(self):
        self.Clear_Title_Bar()
        # Draw "File Selection" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_file_selection,
            self.HEADER_HEIGHT,
            1,
        )
        self.Redraw_SD_List()
        self.Draw_Status_Area()

    def Draw_Prepare_Menu(self):
        self.Clear_Main_Window()
        # Draw "Prepare" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_prepare,
            self.HEADER_HEIGHT,
            1,
        )

        scroll = self.MROWS - self.index_prepare
        self.attached["prepare"] = self.Attached_Rows("prepare")
        # self.Frame_TitleCopy(1, 178, 2, 229, 14)  # "Prepare"
        self.Draw_Back_First(self.select_prepare.now == 0)  # < Back
        if scroll + self.PREPARE_CASE_MOVE <= self.MROWS:
            self.Item_Prepare_Move(self.PREPARE_CASE_MOVE)  # Move >
        if scroll + self.PREPARE_CASE_DISA <= self.MROWS:
            self.Item_Prepare_Disable(self.PREPARE_CASE_DISA)  # Disable Stepper
        if scroll + self.PREPARE_CASE_HOME <= self.MROWS:
            self.Item_Prepare_Home(self.PREPARE_CASE_HOME)  # Auto Home
        if self.pd.HAS_ZOFFSET_ITEM:
            if scroll + self.PREPARE_CASE_ZOFF <= self.MROWS:
                self.Item_Prepare_Offset(
                    self.PREPARE_CASE_ZOFF
                )  # Edit Z-Offset / Babystep / Set Home Offset
        if self.pd.HAS_HOTEND:
            if scroll + self.PREPARE_CASE_PLA <= self.MROWS:
                self.Item_Prepare_PLA(self.PREPARE_CASE_PLA)  # Preheat PLA
            if scroll + self.PREPARE_CASE_TPU <= self.MROWS:
                self.Item_Prepare_TPU(self.PREPARE_CASE_TPU)  # Preheat TPU
        if self.pd.HAS_PREHEAT:
            if scroll + self.PREPARE_CASE_COOL <= self.MROWS:
                self.Item_Prepare_Cool(self.PREPARE_CASE_COOL)  # Cooldown
        if scroll + self.PREPARE_PLUGIN <= self.MROWS:
            self.Draw_Attached_Row("prepare", scroll + self.PREPARE_PLUGIN)  # Plugins
        if self.select_prepare.now:
            self.Draw_Menu_Cursor(self.select_prepare.now)
        self.Draw_Status_Area()

    def Draw_Control_Menu(self):
        self.Clear_Main_Window()
        # Draw "Control" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_control,
            self.HEADER_HEIGHT,
            1,
        )

        self.Draw_Back_First(self.select_control.now == 0)

        # self.Frame_TitleCopy(1, 128, 2, 176, 12)
        # self.lcd.move_screen_area(1, 1, 89, 83, 101, self.LBLX, self.MBASE(self.CONTROL_CASE_TEMP))  # Temperature >
        # self.lcd.move_screen_area(1, 84, 89, 128, 99, self.LBLX, self.MBASE(self.CONTROL_CASE_MOVE))  # Motion >
        # self.lcd.move_screen_area(1, 0, 104, 25, 115, self.LBLX, self.MBASE(self.CONTROL_CASE_INFO))  # Info >

        if self.select_control.now and self.select_control.now < self.MROWS:
            self.Draw_Menu_Cursor(self.select_control.now)

        # # Draw icons and lines
        self.Draw_Menu_Line_With_Only_Icons(
            1, self.icon_temperature, self.icon_TEXT_temperature
        )
        self.Draw_More_Icon(1)
        self.Draw_Menu_Line_With_Only_Icons(2, self.icon_motion, self.icon_TEXT_motion)
        self.Draw_More_Icon(2)
        self.Draw_Menu_Line_With_Only_Icons(3, self.icon_info, self.icon_TEXT_Info)
        self.Draw_More_Icon(3)
        self.attached["control"] = self.Attached_Rows("control")
        self.Draw_Attached_Row("control", self.CONTROL_PLUGIN)
        self.Draw_Status_Area()

    def Draw_Misc_Menu(self):
        # Draw "Miscellaneous" on header
        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            self.MENU_CHR_W,
            self.MENU_CHR_W,
            self.lcd.screen_width / 2,
            self.HEADER_HEIGHT / 2,
            "Miscellaneous"
        )

        self.select_misc.reset()
        self.index_misc = self.MROWS
        self.Clear_Menu_Area() # Leave title bar unchanged, clear only middle of screen
        self.Draw_Back_First()

        item_count = min(len(self.Misc_Items()), self.MROWS)
        for i in range(item_count):
            self.Draw_Misc_Item(i, i + 1)

        if not self.custom_macros and not any("items" in p["desc"] for p in self.plugins.values()):
            self.lcd.draw_string_centered(
                False,
                self.lcd.font_16x32,
                self.color_white,
                self.color_background_black,
                14,
                32,
                self.lcd.screen_width / 2,
                self.lcd.screen_height / 2,
                "No macros"
            )

            self.lcd.draw_string_centered(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                self.MENU_CHR_W,
                0,
                self.lcd.screen_width / 2,
                self.lcd.screen_height / 2 + 32,
                "Please follow WIKI"
            )

            self.lcd.draw_string_centered(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                self.MENU_CHR_W,
                0,
                self.lcd.screen_width / 2,
                self.lcd.screen_height / 2 + 45,
                "to include macros here"
            )

    def Draw_Info_Menu(self):
        """
        Draws the "Info" menu on the display.
        As the text stays on the bottom of each line instead of
        a normal menu item, this is manually drawn.
        """
        self.Clear_Main_Window()
        # Draw "Info" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_info,
            self.HEADER_HEIGHT,
            1,
        )

        self.Draw_Back_First()

        # Bed size 80,95,110,140,155,170,200,215,230,260
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_TEXT_bed_size, self.LBLX, 75
        )
        self.lcd.draw_icon(True, self.ICON, self.icon_PrintSize, 20, 90)
        self.lcd.draw_string(
            False,
            self.lcd.font_6x12,
            self.color_white,
            self.color_background_black,
            70,
            105,
            self.pd.MACHINE_SIZE,
        )

        # Klipper version
        self.lcd.draw_icon(
            True,
            self.selected_language,
            self.icon_TEXT_hardware_version,
            self.LBLX,
            135,
        )
        self.lcd.draw_icon(True, self.ICON, self.icon_Version, 20, 140)
        self.lcd.draw_string(
            False,
            self.lcd.font_6x12,
            self.color_white,
            self.color_background_black,
            50,
            155,
            "Klipper " + self.pd.SHORT_BUILD_VERSION,
        )

        # Contact details
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_TEXT_contact, self.LBLX, 185
        )
        self.lcd.draw_icon(True, self.ICON, self.icon_Contact, 20, 200)
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            50,
            215,
            "github.com/jpcurti/",
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            30,
            230,
            "ender3-v3-se-klipper-with-display",
        )
        self.Draw_Status_Area()

    def Draw_Tune_Menu(self):
        self.Clear_Main_Window()
        # Draw "Tune" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_tune,
            self.HEADER_HEIGHT,
            1,
        )
        self.lcd.move_screen_area(1, 94, 2, 126, 12, 14, 9)
        self.lcd.move_screen_area(
            1, 1, 179, 92, 190, self.LBLX, self.MBASE(self.TUNE_CASE_SPEED)
        )  # Print speed
        if self.pd.HAS_HOTEND:
            self.lcd.move_screen_area(
                1, 197, 104, 238, 114, self.LBLX, self.MBASE(self.TUNE_CASE_TEMP)
            )  # Hotend...
            self.lcd.move_screen_area(
                1, 1, 89, 83, 101, self.LBLX + 44, self.MBASE(self.TUNE_CASE_TEMP)
            )  # Temperature
        if self.pd.HAS_HEATED_BED:
            self.lcd.move_screen_area(
                1, 240, 104, 264, 114, self.LBLX, self.MBASE(self.TUNE_CASE_BED)
            )  # Bed...
            self.lcd.move_screen_area(
                1, 1, 89, 83, 101, self.LBLX + 27, self.MBASE(self.TUNE_CASE_BED)
            )  # ...Temperature
        if self.pd.HAS_FAN:
            self.lcd.move_screen_area(
                1, 0, 119, 64, 132, self.LBLX, self.MBASE(self.TUNE_CASE_FAN)
            )  # Fan speed
        if self.pd.HAS_ZOFFSET_ITEM:
            self.lcd.move_screen_area(
                1, 93, 179, 141, 189, self.LBLX, self.MBASE(self.TUNE_CASE_ZOFF)
            )  # Z-offset
        self.Draw_Back_First(self.select_tune.now == 0)
        if self.select_tune.now:
            self.Draw_Menu_Cursor(self.select_tune.now)

        self.Draw_Menu_Line_With_Only_Icons(
            self.TUNE_CASE_SPEED, self.icon_speed, self.icon_TEXT_Printing_Speed
        )
        self.lcd.draw_int_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            200,
            self.MBASE(self.TUNE_CASE_SPEED) - 8,
            self.pd.feedrate_percentage,
        )

        if self.pd.HAS_HOTEND:
            self.Draw_Menu_Line_With_Only_Icons(
                self.TUNE_CASE_TEMP,
                self.icon_hotend_temp,
                self.icon_TEXT_nozzle_temperature,
            )
            self.lcd.draw_int_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                3,
                200,
                self.MBASE(self.TUNE_CASE_TEMP) - 8,
                self.pd.thermalManager["temp_hotend"][0]["target"],
            )

        if self.pd.HAS_HEATED_BED:
            self.Draw_Menu_Line_With_Only_Icons(
                self.TUNE_CASE_BED, self.icon_bedtemp, self.icon_TEXT_bed_temperature
            )
            self.lcd.draw_int_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                3,
                200,
                self.MBASE(self.TUNE_CASE_BED) - 8,
                self.pd.thermalManager["temp_bed"]["target"],
            )

        if self.pd.HAS_FAN:
            self.Draw_Menu_Line_With_Only_Icons(
                self.TUNE_CASE_FAN, self.icon_FanSpeed, self.icon_TEXT_fan_speed
            )
            self.lcd.draw_int_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                3,
                200,
                self.MBASE(self.TUNE_CASE_FAN) - 8,
                self.pd.thermalManager["fan_speed"][0],
            )
        if self.pd.HAS_ZOFFSET_ITEM:
            self.Draw_Menu_Line_With_Only_Icons(
                self.TUNE_CASE_ZOFF, self.icon_z_offset, self.icon_TEXT_Z_Offset
            )
            self.lcd.draw_signed_float(
                True,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                2,
                3,
                175,
                self.MBASE(self.TUNE_CASE_ZOFF) - 10,
                self.pd.BABY_Z_VAR * 100,
            )
        self.attached["tune"] = self.Attached_Rows("tune")
        self.Draw_Attached_Row("tune", self.TUNE_PLUGIN)

    def Draw_Temperature_Menu(self):
        self.Clear_Main_Window()
        # Draw "Temperature" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_temperature,
            self.HEADER_HEIGHT,
            1,
        )

        self.Draw_Back_First(self.select_temp.now == 0)
        if self.select_temp.now:
            self.Draw_Menu_Cursor(self.select_temp.now)

        # Draw icons and lines
        i = 0
        if self.pd.HAS_HOTEND:
            i += 1
            # self.Draw_Menu_Line( self.TEMP_CASE_TEMP, self.icon_SetEndTemp, "Nozzle Temperature")
            self.Draw_Menu_Line_With_Only_Icons(
                self.TEMP_CASE_TEMP,
                self.icon_SetEndTemp,
                self.icon_TEXT_nozzle_temperature,
            )
            self.lcd.draw_int_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                3,
                200,
                self.MBASE(i) - 8,
                self.pd.thermalManager["temp_hotend"][0]["target"],
            )
        if self.pd.HAS_HEATED_BED:
            i += 1
            # self.Draw_Menu_Line( (self.TEMP_CASE_BED), self.icon_SetEndTemp, "Bed Temperature")
            self.Draw_Menu_Line_With_Only_Icons(
                self.TEMP_CASE_BED, self.icon_SetEndTemp, self.icon_TEXT_bed_temperature
            )
            self.lcd.draw_int_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                3,
                200,
                self.MBASE(i) - 8,
                self.pd.thermalManager["temp_bed"]["target"],
            )
        if self.pd.HAS_FAN:
            i += 1
            self.Draw_Menu_Line_With_Only_Icons(
                (self.TEMP_CASE_FAN),
                self.icon_SetEndTemp,
                self.icon_TEXT_nozzle_temperature,
            )
            self.lcd.draw_int_value(
                True,
                True,
                0,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                3,
                200,
                self.MBASE(i) - 8,
                self.pd.thermalManager["fan_speed"][0],
            )
        if self.pd.HAS_HOTEND:
            # PLA/TPU items have submenus
            i += 1
            self.Draw_Menu_Line_With_Only_Icons(
                self.TEMP_CASE_PLA,
                self.icon_SetEndTemp,
                self.icon_TEXT_preheat_pla_settings,
            )
            self.Draw_More_Icon(i)
            i += 1
            self.Draw_Menu_Line_With_Only_Icons(
                self.TEMP_CASE_TPU,
                self.icon_SetEndTemp,
                self.icon_TEXT_preheat_tpu_settings,
            )
            self.Draw_More_Icon(i)

    def Draw_Motion_Menu(self):
        self.Clear_Main_Window()
        # Draw "Motion" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_motion,
            self.HEADER_HEIGHT,
            1,
        )
        self.draw_max_en(self.MBASE(self.MOTION_CASE_RATE))
        self.draw_speed_en(27, self.MBASE(self.MOTION_CASE_RATE))  # "Max Speed"
        self.draw_max_accel_en(self.MBASE(self.MOTION_CASE_ACCEL))  # "Max Acceleration"
        self.draw_steps_per_mm(self.MBASE(self.MOTION_CASE_STEPS))  # "Steps-per-mm"

        self.Draw_Back_First(self.select_motion.now == 0)
        if self.select_motion.now:
            self.Draw_Menu_Cursor(self.select_motion.now)

        self.Draw_Menu_Line_With_Only_Icons(
            self.MOTION_CASE_RATE, self.icon_MaxSpeed, self.icon_TEXT_max_speed
        )
        self.Draw_More_Icon(self.MOTION_CASE_RATE)

        self.Draw_Menu_Line_With_Only_Icons(
            self.MOTION_CASE_ACCEL,
            self.icon_MaxAccelerated,
            self.icon_TEXT_max_acceleration,
        )
        self.Draw_More_Icon(self.MOTION_CASE_ACCEL)

        self.Draw_Menu_Line_With_Only_Icons(
            self.MOTION_CASE_STEPS, self.icon_Step, self.icon_TEXT_steps_per_mm
        )
        self.Draw_More_Icon(self.MOTION_CASE_STEPS)

    def Draw_Move_Menu(self):
        """
        Only visual: Draws the "Move" menu on the display.

        This method clears the main window and then proceeds to draw the "Move" header.
        It also draws the options for moving the X, Y, and Z axes, as well as the extruder
        option if available. It also handles drawing the menu cursor and separators.
        """
        self.Clear_Main_Window()
        self.pd.get_additional_values()
        # Draw "Move" on header
        self.lcd.draw_icon(
            False,
            self.selected_language,
            self.icon_TEXT_header_move,
            self.HEADER_HEIGHT,
            1,
        )

        self.Draw_Back_First(self.select_axis.now == 0)
        if self.select_axis.now:
            self.Draw_Menu_Cursor(self.select_axis.now)

        line_count = 1
        self.Draw_Menu_Line_With_Only_Icons(
            line_count, self.icon_move_x, self.icon_TEXT_move_x
        )
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(line_count) - 10,
            self.pd.current_position.x * self.MINUNITMULT,
        )

        line_count += 1
        self.Draw_Menu_Line_With_Only_Icons(
            line_count, self.icon_move_y, self.icon_TEXT_move_y
        )
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(line_count) - 10,
            self.pd.current_position.y * self.MINUNITMULT,
        )

        line_count += 1
        self.Draw_Menu_Line_With_Only_Icons(
            line_count, self.icon_move_z, self.icon_TEXT_move_z
        )
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(line_count) - 10,
            self.pd.current_position.z * self.MINUNITMULT,
        )

        line_count += 1
        self.Draw_Menu_Line_With_Only_Icons(
            line_count, self.icon_move_e, self.icon_TEXT_move_e
        )
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            3,
            1,
            175,
            self.MBASE(line_count) - 10,
            self.pd.current_position.e * self.MINUNITMULT,
        )

    def Draw_Manual_Probe_Menu(self, draw_static_elements=False, draw_error=False):
        if self.manual_probe == None or self.manual_probe.status["is_active"] == False:
            self.Goto_MainMenu()
            return

        PADDING = 15
        WINDOW_X = PADDING
        WINDOW_Y = self.HEADER_HEIGHT + PADDING
        WINDOW_WIDTH = self.lcd.screen_width - PADDING * 2
        line_height = self.MLINE - 10

        if draw_static_elements:
            # Draw header
            self.lcd.draw_icon(
                False,
                self.selected_language,
                self.icon_TEXT_header_leveling,
                self.HEADER_HEIGHT,
                1
            )
    
            self.lcd.draw_string(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                WINDOW_X,
                WINDOW_Y,
                "Step sizes:"
            )
            
            # Draw footer
            self.lcd.draw_string_centered(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                self.MENU_CHR_W,
                line_height,
                self.lcd.screen_width / 2.0,
                self.lcd.screen_height - line_height * 2.0,
                "Tap to toggle between steps"
            )
            
            self.lcd.draw_string_centered(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                self.MENU_CHR_W,
                line_height,
                self.lcd.screen_width / 2.0,
                self.lcd.screen_height - line_height,
                "Long press to confirm"
            )
            
        # Draw the individual steps in the selector
        step_count = len(self.MANUAL_PROBE_STEPS)
        box_margin = 5
        box_width = (WINDOW_WIDTH - (step_count - 1) * box_margin) / step_count
        line_count = 0
        for i in range(step_count):
            box_x = WINDOW_X + i * (box_width + box_margin)
            box_y = WINDOW_Y + self.MBASE(line_count) - 10
            box_bottom = WINDOW_Y + self.MBASE(line_count + 1) - 10
            box_height = box_bottom - box_y
            self.lcd.draw_rectangle(
                0,
                self.color_yellow if i == self.manual_probe_step_index else self.color_popup_background,
                box_x,
                box_y,
                box_x + box_width,
                box_bottom
            )
            
            if self.MANUAL_PROBE_STEPS[i] >= 0.1:
                # Acount for both 1.0 and 0.1 steps
                text = "%.1f" % self.MANUAL_PROBE_STEPS[i]
            else:
                # Account for 0.05 step
                text = "%.2f" % self.MANUAL_PROBE_STEPS[i]
            
            self.lcd.draw_string_centered(
                True,
                self.lcd.font_8x8,
                self.color_yellow if i == self.manual_probe_step_index else self.color_white,
                self.color_background_black,
                self.MENU_CHR_W,
                self.MENU_CHR_W,
                box_x + box_width / 2.0,
                box_y + box_height / 2.0,
                text
            )
        
        # Draw the current offset
        line_count += 2
        if not draw_static_elements:
            # No need to clear the region, as the caller will clear the whole screen
            self.lcd.draw_rectangle(
                1,
                self.color_background_black,
                WINDOW_X,
                WINDOW_Y + self.MBASE(line_count) - 10,
                WINDOW_X + WINDOW_WIDTH,
                WINDOW_Y + self.MBASE(line_count + 1) - 10
            )
        self.lcd.draw_float_value(
            True,
            True,
            0,
            self.lcd.font_8x16,
            self.color_background_red if draw_error else self.color_yellow,
            self.color_background_black,
            3,
            1,
            WINDOW_WIDTH / 2 - (5 * self.STAT_CHR_W) / 2,
            WINDOW_Y + self.MBASE(line_count) - 10,
            self.manual_probe.status["z_position"] * self.MINUNITMULT
        )

        # Draw the error message
        line_count += 1
        self.lcd.draw_rectangle(
            1,
            self.color_background_black,
            WINDOW_X,
            WINDOW_Y + self.MBASE(line_count) - 10,
            WINDOW_X + WINDOW_WIDTH,
            WINDOW_Y + self.MBASE(line_count + 1) - 10
        )
        if draw_error:
            self.lcd.draw_string_centered(
                True,
                self.lcd.font_8x8,
                self.color_background_red,
                self.color_background_black,
                self.MENU_CHR_W,
                line_height,
                self.lcd.screen_width / 2,
                WINDOW_Y + self.MBASE(line_count) - 10,
                "Out of range!"
            )

    def Draw_IconFinder(self):
        # Draw header
        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            self.MENU_CHR_W,
            self.MENU_CHR_W,
            self.lcd.screen_width / 2,
            self.HEADER_HEIGHT / 2,
            f"Icon finder"
        )

        self.lcd.draw_icon(
            True,
            self.ICON,
            self.select_icon_finder.now,
            self.lcd.screen_width / 2 - 16,
            self.lcd.screen_height / 2 - 16
        )

        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            self.color_yellow,
            self.color_background_black,
            self.MENU_CHR_W,
            0,
            self.lcd.screen_width / 2,
            self.lcd.screen_height - (self.MENU_CHR_W + 15) * 2,
            "Icon %i" % self.select_icon_finder.now
        )

        # Draw footer
        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            self.MENU_CHR_W,
            0,
            self.lcd.screen_width / 2,
            self.lcd.screen_height - self.MENU_CHR_W - 15,
            "Press to exit"
        )

    def Goto_Misc_Menu(self):
        self.checkkey = self.Misc
        self.Clear_Screen()
        self.Draw_Misc_Menu()

    def Draw_Mesh_Header(self):
        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            self.MENU_CHR_W,
            self.MENU_CHR_W,
            self.lcd.screen_width / 2,
            self.HEADER_HEIGHT / 2,
            "Bed mesh"
        )

    def Draw_Mesh_Text(self, y, text, color=None):
        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            color or self.color_white,
            self.color_background_black,
            self.MENU_CHR_W,
            0,
            self.lcd.screen_width / 2,
            y,
            text
        )

    def Mesh_Color(self, t):
        # RGB565 color for t in 0..1: blue (low), green (middle), red (high)
        if t < 0.5:
            r, g, b = 0, int(510 * t), int(255 * (1 - 2 * t))
        else:
            r, g, b = int(255 * (2 * t - 1)), int(510 * (1 - t)), 0
        return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)

    def Draw_Mesh_Viewer(self):
        mesh = self.pd.get_probed_mesh()
        if mesh is None:
            self.Goto_Misc_Menu()
            self.show_popup("No bed mesh loaded. Run Calibrate mesh first.")
            return

        self.checkkey = self.MeshViewer
        self.Clear_Screen()
        self.Draw_Mesh_Header()
        self.Draw_Mesh_Text(28, "Profile: %s" % mesh["profile_name"])

        matrix = mesh["probed_matrix"]
        values = [z for row in matrix for z in row]
        z_min, z_max = min(values), max(values)
        z_range = z_max - z_min

        rows, cols = len(matrix), len(matrix[0])
        cell_w, cell_h = 220 // cols, 180 // rows
        left = (self.lcd.screen_width - cell_w * cols) // 2
        top = 46
        # Row 0 of the matrix is the front of the bed, draw it at the bottom
        for r, row in enumerate(reversed(matrix)):
            for c, z in enumerate(row):
                x = left + c * cell_w
                y = top + r * cell_h
                t = (z - z_min) / z_range if z_range else 0.5
                self.lcd.draw_rectangle(
                    1, self.Mesh_Color(t), x + 1, y + 1, x + cell_w - 1, y + cell_h - 1
                )
                text = "%.2f" % z
                if len(text) * self.MENU_CHR_W < cell_w:  # Skip text in small cells
                    self.lcd.draw_string_centered(
                        True,
                        self.lcd.font_8x8,
                        self.color_white,
                        self.color_background_black,
                        self.MENU_CHR_W,
                        16,
                        x + cell_w / 2,
                        y + cell_h / 2,
                        text
                    )

        self.Draw_Mesh_Text(232, "Min %.3f  Max %.3f" % (z_min, z_max))
        self.Draw_Mesh_Text(250, "Range %.3f" % z_range, self.color_yellow)
        self.select_mesh.reset()
        self.Draw_Mesh_Buttons()

    def Draw_Mesh_Buttons(self):
        for i, label in enumerate(["Back", "Save"]):
            x = 20 + i * 110
            frame = self.color_white if self.select_mesh.now == i else self.color_popup_background
            self.lcd.draw_rectangle(1, self.color_popup_background, x, 274, x + 90, 304)
            self.lcd.draw_rectangle(0, frame, x, 274, x + 90, 304)
            self.lcd.draw_string_centered(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_popup_background,
                self.MENU_CHR_W,
                16,
                x + 45,
                289,
                label
            )

    def Draw_Mesh_Busy(self, text):
        self.Clear_Screen()
        self.Draw_Mesh_Header()
        self.Draw_Mesh_Text(self.lcd.screen_height / 2, text)
        self.Draw_Mesh_Text(self.lcd.screen_height / 2 + 20, "Please wait")

    def Start_Mesh_Calibrate(self):
        self.checkkey = self.MeshViewer
        self.mesh_busy = True
        self.Draw_Mesh_Busy("Probing bed...")
        # Run outside the key handler, like Klipper's own menu does
        self.reactor.register_callback(self._run_mesh_calibrate)

    def _run_mesh_calibrate(self, eventtime):
        try:
            self.pd.mesh_calibrate()
        except Exception as e:
            self.mesh_busy = False
            self.Goto_Misc_Menu()
            self.show_popup("Mesh calibration failed: %s" % e)
            return
        self.mesh_busy = False
        self.Draw_Mesh_Viewer()

    def Start_Save_Config(self):
        if not self.pd.save_config_pending():
            self.show_popup("No changes to save.")
            return
        self.mesh_busy = True
        self.Draw_Mesh_Busy("Saving, Klipper restarts")
        self.reactor.register_callback(self._run_save_config)

    def _run_save_config(self, eventtime):
        # On success Klipper restarts and the display starts over
        try:
            self.pd.save_config()
        except Exception as e:
            self.mesh_busy = False
            self.Draw_Mesh_Viewer()
            self.show_popup("Save failed: %s" % e)

    # ---------------- Remote plugins ----------------
    # An API client (klippy.sock, or the same socket forwarded over SSH)
    # sends one JSON description to e3v3se_display/plugin;
    # scripts/e3v3se_display_plugin.py builds it from Python. The display
    # runs the menus itself: rows of text, live values from printer objects,
    # buttons and number editors that run gcode or send an "action" event
    # back to the client, and submenus. "items" adds a Misc entry, "attach"
    # adds rows to the end of Prepare, Control or Tune (one row per menu;
    # several attached rows share a "Plugins" submenu). Any row can carry
    # "show_if", and every client gets a "screen" event when the display
    # changes screens. Long click always leaves the plugin menus. The
    # plugin lives as long as the client's connection.
    #
    # {"name": "demo", "label": "Plugin demo", "icon": 14, "items": [
    #   {"type": "text", "label": "Hello"},
    #   {"type": "value", "label": "Nozzle", "object": "extruder",
    #    "field": "temperature", "format": "{:.1f} C"},
    #   {"type": "button", "label": "Preheat", "gcode": "M104 S200"},
    #   {"type": "button", "label": "Ping", "action": "ping"},
    #   {"type": "number", "label": "Speed", "value": 100, "min": 10,
    #    "max": 200, "step": 10, "gcode": "M220 S{value}"},
    #   {"type": "menu", "label": "Filament", "items": [...]}],
    #  "attach": {"tune": [
    #   {"type": "button", "label": "Pause", "gcode": "PAUSE",
    #    "show_if": {"object": "print_stats", "field": "state",
    #                "in": ["printing"]}}]}}

    PLUGIN_MAX_ITEMS = 20      # Rows per menu
    PLUGIN_MAX_TOTAL = 200     # Rows per plugin, all menus together
    PLUGIN_MAX_DEPTH = 4       # Menu levels per plugin
    PLUGIN_VALUE_X = 150  # Values sit right of the labels, 11 characters wide
    PLUGIN_MENUS = ("prepare", "control", "tune")  # Built-in menus for "attach"
    PREPARE_PLUGIN = PREPARE_CASE_TOTAL + 1  # Attached row, after Cooldown
    CONTROL_PLUGIN = CONTROL_CASE_TOTAL + 1  # After Info
    TUNE_PLUGIN = TUNE_CASE_TOTAL + 1        # After Z-offset, the last row that fits

    SCREEN_NAMES = {
        MainMenu: "main", SelectFile: "files", Prepare: "prepare",
        Control: "control", Misc: "misc", PrintProcess: "printing",
        AxisMove: "move", TemperatureID: "temperature", Motion: "motion",
        Info: "info", Tune: "tune", MessagePopup: "popup",
        ManualProbeProcess: "manual_probe", print_preview: "print_preview",
        MeshViewer: "mesh", PluginScreen: "plugin",
    }

    def _wh_plugin(self, web_request):
        desc = web_request.get_dict("plugin")
        self._check_plugin(web_request.error, desc)
        name = desc["name"]
        cconn = web_request.get_client_connection()
        old = self.plugins.get(name)
        if old is not None and old["cconn"] is not cconn and not old["cconn"].is_closed():
            raise web_request.error("Plugin '%s' is already registered" % name)
        self.plugins[name] = {
            "cconn": cconn,
            "template": web_request.get_dict("response_template", {}),
            "desc": desc,
        }
        self.Plugins_Changed([name])
        screen, title = self.Current_Screen()
        self.Plugin_Event(name, "screen", screen=screen, title=title)

    def _check_plugin(self, error, desc):
        # Raise error() for any bad field; other exceptions would shut down klippy
        self._need(error, desc, "name", (str,), "plugin")
        self._need(error, desc, "label", (str,), "plugin")
        self._need(error, desc, "icon", (int,), "plugin", optional=True)
        if "items" not in desc and "attach" not in desc:
            raise error("plugin: needs 'items' or 'attach'")
        total = 0
        if "items" in desc:
            total += self._check_items(error, desc["items"], "items", 1)
        if "attach" in desc:
            self._need(error, desc, "attach", (dict,), "plugin")
            for menu, items in desc["attach"].items():
                if menu not in self.PLUGIN_MENUS:
                    raise error("attach: unknown menu '%s'" % menu)
                total += self._check_items(error, items, "attach.%s" % menu, 1,
                                           ("button", "menu"))
        if total > self.PLUGIN_MAX_TOTAL:
            raise error("plugin: more than %d rows" % self.PLUGIN_MAX_TOTAL)

    def _need(self, error, obj, key, types, where, optional=False):
        if key not in obj:
            if not optional:
                raise error("%s: missing '%s'" % (where, key))
        elif type(obj[key]) not in types:
            raise error("%s: '%s' has the wrong type" % (where, key))

    def _check_items(self, error, items, where, depth, kinds=None):
        # Check one menu level and the menus below it; return the row count
        if type(items) is not list:
            raise error("%s: must be a list" % where)
        if not 1 <= len(items) <= self.PLUGIN_MAX_ITEMS:
            raise error("%s: needs 1 to %d entries" % (where, self.PLUGIN_MAX_ITEMS))
        if depth > self.PLUGIN_MAX_DEPTH:
            raise error("%s: menus nest at most %d levels" % (where, self.PLUGIN_MAX_DEPTH))
        need = functools.partial(self._need, error)
        total = len(items)
        for i, item in enumerate(items):
            here = "%s[%d]" % (where, i)
            if not isinstance(item, dict):
                raise error("%s: must be an object" % here)
            need(item, "type", (str,), here)
            need(item, "label", (str,), here)
            kind = item["type"]
            if kinds is not None and kind not in kinds:
                raise error("%s: type '%s' is not allowed here" % (here, kind))
            if "show_if" in item:
                need(item, "show_if", (dict,), here)
                cond = item["show_if"]
                need(cond, "object", (str,), here + ".show_if")
                need(cond, "field", (str,), here + ".show_if")
                need(cond, "in", (list,), here + ".show_if")
            if kind == "value":
                need(item, "object", (str,), here)
                need(item, "field", (str,), here)
                need(item, "format", (str,), here, optional=True)
            elif kind in ("button", "number"):
                if ("gcode" in item) == ("action" in item):
                    raise error("%s: needs one of 'gcode' or 'action'" % here)
                need(item, "gcode", (str,), here, optional=True)
                need(item, "action", (str,), here, optional=True)
                if kind == "number":
                    for key in ("value", "min", "max", "step"):
                        need(item, key, (int, float), here)
                    if not item["min"] <= item["value"] <= item["max"] or item["step"] <= 0:
                        raise error("%s: needs min <= value <= max and step > 0" % here)
            elif kind == "menu":
                total += self._check_items(error, item.get("items"), here + ".items", depth + 1)
            elif kind != "text":
                raise error("%s: unknown type '%s'" % (here, kind))
        return total

    def Plugin_Event(self, name, event, **params):
        plugin = self.plugins.get(name)
        if plugin is None or plugin["cconn"].is_closed():
            return
        msg = dict(plugin["template"])
        msg["params"] = dict(params, event=event)
        plugin["cconn"].send(msg)

    def Current_Screen(self):
        screen = self.SCREEN_NAMES.get(self.checkkey, "other")
        title = None
        if self.checkkey == self.PluginScreen and self.plugin_stack:
            title = self.plugin_stack[-1]["title"]
        return screen, title

    def Report_Screen(self):
        # Tell every plugin when the display shows another screen
        current = self.Current_Screen()
        if current == self.last_screen:
            return
        self.last_screen = current
        for name in list(self.plugins):
            self.Plugin_Event(name, "screen", screen=current[0], title=current[1])

    def Plugin_Visible(self, item):
        cond = item.get("show_if")
        if cond is None:
            return True
        obj = self.printer.lookup_object(cond["object"], None)
        if obj is None or not hasattr(obj, "get_status"):
            return False
        try:
            return obj.get_status(self.reactor.monotonic()).get(cond["field"]) in cond["in"]
        except Exception:
            return False

    def Attached_Rows(self, menu):
        # (plugin name, item) for the visible rows plugins attach to a built-in menu
        return [(name, item)
                for name, plugin in self.plugins.items()
                for item in plugin["desc"].get("attach", {}).get(menu, [])
                if self.Plugin_Visible(item)]

    def Draw_Attached_Row(self, menu, row):
        # One row at the end of a built-in menu; the rows of all plugins
        # share it, and more than one opens a "Plugins" submenu. The menu's
        # Draw function fills self.attached[menu] first.
        rows = self.attached.get(menu)
        if not rows:
            return
        if len(rows) == 1:
            name, item = rows[0]
            icon = self.plugins[name]["desc"].get("icon", self.icon_file)
            label, more = item["label"], item["type"] == "menu"
        else:
            icon, label, more = self.icon_file, "Plugins", True
        self.Draw_Menu_Line(row, icon, label)
        if more:
            self.Draw_More_Icon(row)

    def Attached_Count(self, menu):
        return 1 if self.attached.get(menu) else 0

    def Run_Attached_Row(self, menu):
        rows = self.attached.get(menu)
        if not rows:
            return
        self.plugin_return = menu
        self.plugin_stack = []
        if len(rows) > 1:
            self.Push_Plugin_Menu("Plugins", rows)
            return
        name, item = rows[0]
        if item["type"] == "menu":
            self.Push_Plugin_Menu(item["label"], [(name, sub) for sub in item["items"]])
        else:
            self.Run_Plugin_Item(name, item)  # A button stays in the built-in menu

    def Open_Plugin_Screen(self, name):
        # The plugin's Misc entry
        desc = self.plugins[name]["desc"]
        self.plugin_return = "misc"
        self.plugin_stack = []
        self.Push_Plugin_Menu(desc["label"], [(name, item) for item in desc["items"]])

    def Push_Plugin_Menu(self, title, rows):
        self.plugin_stack.append({"title": title, "rows": rows})
        self.Draw_Plugin_Menu()

    def Pop_Plugin_Menu(self):
        self.plugin_stack.pop()
        if self.plugin_stack:
            self.Draw_Plugin_Menu()
        else:
            self.Leave_Plugin_Screen()

    def Leave_Plugin_Screen(self):
        self.plugin_stack = []
        self.Goto_Builtin_Menu(self.plugin_return)

    def Goto_Builtin_Menu(self, menu):
        if menu == "prepare":
            self.checkkey = self.Prepare
            self.select_prepare.reset()
            self.index_prepare = self.MROWS
            self.Draw_Prepare_Menu()
        elif menu == "control":
            self.checkkey = self.Control
            self.select_control.reset()
            self.index_control = self.MROWS
            self.Draw_Control_Menu()
        elif menu == "tune":
            self.checkkey = self.Tune
            self.select_tune.reset()
            self.index_tune = self.MROWS
            self.Draw_Tune_Menu()
        else:
            self.Goto_Misc_Menu()

    def Draw_Plugin_Menu(self):
        level = self.plugin_stack[-1]
        self.checkkey = self.PluginScreen
        self.plugin_rows = [r for r in level["rows"] if self.Plugin_Visible(r[1])]
        self.select_plugin.reset()
        self.index_plugin = self.MROWS
        self.plugin_edit = None  # Index of the number row being edited
        self.plugin_shown = {}   # Value text drawn for each row index
        self.Clear_Screen()
        self.lcd.draw_string_centered(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_background_black,
            self.MENU_CHR_W,
            self.MENU_CHR_W,
            self.lcd.screen_width / 2,
            self.HEADER_HEIGHT / 2,
            level["title"]
        )
        self.Draw_Back_First()
        for i in range(min(len(self.plugin_rows), self.MROWS)):
            self.Draw_Plugin_Item(i, i + 1)

    def Plugin_Value_Text(self, item):
        if item["type"] == "number":
            return "{:g}".format(item["value"])
        if item["type"] != "value":
            return None
        obj = self.printer.lookup_object(item["object"], None)
        if obj is None or not hasattr(obj, "get_status"):
            return "n/a"
        try:
            status = obj.get_status(self.reactor.monotonic())
            value = status.get(item["field"])
            if value is None:
                return "n/a"
            return item.get("format", "{}").format(value)
        except Exception:
            # Runs from the display timer; a bad format must not stop it
            return "error"

    def Draw_Plugin_Item(self, index, row):
        item = self.plugin_rows[index][1]
        self.Draw_Menu_Line(row, False, item["label"])
        if item["type"] == "menu":
            self.Draw_More_Icon(row)
        self.Draw_Plugin_Value(index, row)

    def Draw_Plugin_Value(self, index, row):
        text = self.Plugin_Value_Text(self.plugin_rows[index][1])
        self.plugin_shown[index] = text
        if text is None:
            return
        color = self.color_yellow if index == self.plugin_edit else self.color_white
        self.lcd.draw_string(
            True,
            self.lcd.font_8x8,
            color,
            self.color_background_black,
            self.PLUGIN_VALUE_X,
            self.MBASE(row) - 5,
            "%11s" % text[:11]
        )

    def Plugin_Row(self, index):
        # Screen row of an item, or None when scrolled out of view
        row = index + 1 - (self.index_plugin - self.MROWS)
        return row if 0 <= row <= self.MROWS else None

    def Refresh_Plugin_Screen(self):
        # Called every second while a plugin menu is open
        level_rows = self.plugin_stack[-1]["rows"]
        visible = [r for r in level_rows if self.Plugin_Visible(r[1])]
        if [id(r[1]) for r in visible] != [id(r[1]) for r in self.plugin_rows]:
            if self.plugin_edit is None:
                self.Draw_Plugin_Menu()  # A show_if changed: lay the menu out again
            return
        for index, (_, item) in enumerate(self.plugin_rows):
            row = self.Plugin_Row(index)
            if (item["type"] == "value" and row is not None
                    and self.Plugin_Value_Text(item) != self.plugin_shown.get(index)):
                self.Draw_Plugin_Value(index, row)

    def Run_Plugin_Item(self, name, item):
        value = item.get("value")
        if "action" in item:
            self.Plugin_Event(name, "action", action=item["action"], value=value)
            return
        script = item["gcode"]
        if value is not None:
            script = script.replace("{value}", "{:g}".format(value))
        # Run outside the key handler, like Klipper's own menu does
        self.reactor.register_callback(lambda e: self._run_plugin_gcode(script))

    def _run_plugin_gcode(self, script):
        try:
            self.gcode.run_script(script)
        except Exception as e:
            self.show_popup("Error: %s" % e)

    def HMI_PluginScreen(self):
        encoder_state = self.get_encoder_state()
        if encoder_state == self.ENCODER_DIFF_NO:
            return
        if encoder_state == self.ENCODER_DIFF_LONG_ENTER:
            self.Leave_Plugin_Screen()
            return
        rows = self.plugin_rows
        turn = 0
        if encoder_state in (self.ENCODER_DIFF_CW, self.ENCODER_DIFF_FAST_CW):
            turn = 1
        elif encoder_state in (self.ENCODER_DIFF_CCW, self.ENCODER_DIFF_FAST_CCW):
            turn = -1

        if self.plugin_edit is not None:
            # Editing a number: turn changes it, click applies it
            index = self.plugin_edit
            name, item = rows[index]
            if turn:
                value = round(item["value"] + turn * item["step"], 6)
                item["value"] = min(max(value, item["min"]), item["max"])
            elif encoder_state == self.ENCODER_DIFF_ENTER:
                self.plugin_edit = None
                self.Run_Plugin_Item(name, item)
            self.Draw_Plugin_Value(index, self.Plugin_Row(index))
            return

        if turn > 0:
            if self.select_plugin.inc(1 + len(rows)):
                if self.select_plugin.now > self.MROWS and self.select_plugin.now > self.index_plugin:
                    # Cursor past the last item, scroll up
                    self.index_plugin = self.select_plugin.now
                    self.Scroll_Menu(self.scroll_up)
                    self.Draw_Plugin_Item(self.select_plugin.now - 1, self.MROWS)
                else:
                    self.Move_Highlight(1, self.select_plugin.now + self.MROWS - self.index_plugin)
        elif turn < 0:
            if self.select_plugin.dec():
                if self.select_plugin.now < self.index_plugin - self.MROWS:
                    # Cursor past the first item, scroll down
                    self.index_plugin -= 1
                    self.Scroll_Menu(self.scroll_down)
                    if self.index_plugin == self.MROWS:
                        self.Draw_Back_First()
                    else:
                        self.Draw_Plugin_Item(self.select_plugin.now - 1, 0)
                else:
                    self.Move_Highlight(-1, self.select_plugin.now + self.MROWS - self.index_plugin)
        elif encoder_state == self.ENCODER_DIFF_ENTER:
            if self.select_plugin.now == 0:  # Back to the parent menu
                self.Pop_Plugin_Menu()
                return
            index = self.select_plugin.now - 1
            name, item = rows[index]
            if item["type"] == "button":
                self.Run_Plugin_Item(name, item)
            elif item["type"] == "menu":
                self.Push_Plugin_Menu(item["label"], [(name, sub) for sub in item["items"]])
            elif item["type"] == "number":
                self.plugin_edit = index
                self.Draw_Plugin_Value(index, self.Plugin_Row(index))

    def Plugins_Changed(self, names, gone=False):
        # A plugin came, went or sent a new description: redraw what shows it.
        # Open plugin menus keep their rows until they close, unless the
        # plugin went away.
        if gone and any(n in names for level in self.plugin_stack for n, _ in level["rows"]):
            if self.checkkey == self.PluginScreen:
                self.Leave_Plugin_Screen()
            else:
                self.plugin_stack = []  # Under a popup: leave on confirm
        elif self.checkkey == self.Misc:  # Misc rows map to indexes
            self.Goto_Misc_Menu()
        elif self.checkkey in (self.Prepare, self.Control, self.Tune):
            self.Goto_Builtin_Menu(self.SCREEN_NAMES[self.checkkey])

    def Refresh_Attached(self):
        # Called every second: follow show_if changes of attached rows
        menu = self.SCREEN_NAMES.get(self.checkkey)
        if menu not in self.PLUGIN_MENUS:
            return
        rows = self.Attached_Rows(menu)
        old = self.attached.get(menu) or []
        if [id(item) for _, item in rows] == [id(item) for _, item in old]:
            return
        if bool(rows) != bool(old):
            self.Goto_Builtin_Menu(menu)  # The menu gains or loses its last row
            return
        self.attached[menu] = rows
        row = {"prepare": self.PREPARE_PLUGIN + self.MROWS - self.index_prepare,
               "control": self.CONTROL_PLUGIN, "tune": self.TUNE_PLUGIN}[menu]
        if 0 < row <= self.MROWS:
            self.Draw_Attached_Row(menu, row)

    def Check_Plugins(self):
        # Called every second: drop plugins whose connection closed
        closed = [n for n, p in self.plugins.items() if p["cconn"].is_closed()]
        for name in closed:
            del self.plugins[name]
        if closed:
            self.Plugins_Changed(closed, gone=True)

    def Goto_MainMenu(self):
        self.checkkey = self.MainMenu
        self.Clear_Screen()
        # Draw "Main" on header
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_TEXT_header_main, 29, 1
        )

        self.icon_Print()
        self.icon_Prepare()
        self.icon_Control()
        if self.pd.HAS_ONESTEP_LEVELING:
            self.icon_Misc(self.select_page.now == 3)
        else:
            self.icon_StartInfo(self.select_page.now == 3)

    def Goto_PrintProcess(self):
        self.checkkey = self.PrintProcess
        self.Clear_Main_Window()
        # Draw "Printing" on header
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_TEXT_header_printing, 29, 1
        )
        self.Draw_Printing_Screen()

        self.show_tune()
        if self.pd.printingIsPaused():
            self.show_continue()
        else:
            self.show_pause()
        self.show_stop()

        # Copy into filebuf string before entry
        name = self.pd.file_name
        if name:
            npos = _MAX(0, self.lcd.screen_width - len(name) * self.MENU_CHR_W) / 2
            self.lcd.draw_string(
                False,
                self.lcd.font_6x12,
                self.color_white,
                self.color_background_black,
                npos,
                40,
                name,
            )

        self.Draw_Print_ProgressBar()
        self.Draw_Print_ProgressElapsed()
        self.Draw_Print_ProgressRemain()
        self.Draw_Status_Area()

    def Goto_ManualProbe_Menu(self):
        self.checkkey = self.ManualProbeProcess
        self.Clear_Screen()
        self.Draw_Manual_Probe_Menu(draw_static_elements=True)

    # --------------------------------------------------------------#
    # --------------------------------------------------------------#

    def Clear_Title_Bar(self):
        self.lcd.draw_rectangle(
            1,
            self.color_background_grey,
            0,
            0,
            self.lcd.screen_width,
            self.HEADER_HEIGHT,
        )

    def Clear_Menu_Area(self):
        self.lcd.draw_rectangle(
            1,
            self.color_background_black,
            0,
            self.HEADER_HEIGHT,
            self.lcd.screen_width,
            self.STATUS_Y,
        )

    def Clear_Status_Area(self):
        self.lcd.draw_rectangle(
            1,
            self.color_background_black,
            0,
            self.STATUS_Y,
            self.lcd.screen_width,
            self.lcd.screen_height,
        )

    def Clear_Main_Window(self):
        self.Clear_Title_Bar()
        self.Clear_Menu_Area()

    def Clear_Screen(self):
        self.Clear_Title_Bar()
        self.Clear_Menu_Area()
        self.Clear_Status_Area()

    def Clear_Popup_Area(self):
        self.Clear_Title_Bar()
        self.lcd.draw_rectangle(
            1,
            self.color_background_black,
            0,
            31,
            self.lcd.screen_width,
            self.lcd.screen_height,
        )

    def Popup_window_PauseOrStop(self):
        self.Clear_Main_Window()
        if self.select_print.now == 1:
            self.lcd.draw_icon(
                True,
                self.selected_language,
                self.icon_popup_pause_print,
                15,
                self.HEADER_HEIGHT + 50,
            )

        elif self.select_print.now == 2:
            self.lcd.draw_icon(
                True,
                self.selected_language,
                self.icon_popup_stop_print,
                15,
                self.HEADER_HEIGHT + 50,
            )
        self.lcd.draw_rectangle(
            0, self.color_white, 15, self.HEADER_HEIGHT + 50, 225, 195
        )
        self.select_cancel.set(1) # Cancel is the default option, so leave it hovered
        self.select_confirm.reset()
        self.Draw_Confirm_Cancel_Buttons()

    def Popup_Window_Home(self):
        """
        Displays a popup window indicating that the printer is homing.
        """
        self.Clear_Main_Window()
        self.lcd.draw_icon(
            True,
            self.selected_language,
            self.icon_popup_homing,
            18,
            self.HEADER_HEIGHT + 60,
        )

    def Popup_Window_ETempTooLow(self):
        """
        Displays a popup window indicating that the extruder temperature is too low.
        """
        self.Clear_Main_Window()
        self.lcd.draw_rectangle(
            1, self.color_popup_background, 15, self.HEADER_HEIGHT + 50, 225, 195
        )
        self.lcd.draw_icon(
            True,
            self.selected_language,
            self.icon_popup_nozzle_temp_too_low,
            15,
            self.HEADER_HEIGHT + 50,
        )
        self.lcd.draw_rectangle(
            0, self.color_white, 15, self.HEADER_HEIGHT + 50, 225, 195
        )

        # Draw ok button
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_confirm_button, 80, 154
        )
        self.lcd.draw_rectangle(0, self.color_white, 80, 154, 160, 185)

    def Draw_FeatureNotAvailable_Popup(self):
        """
        Displays a popup window indicating that this feature is not available.
        """
        # self.Clear_Main_Window()
        self.lcd.draw_rectangle(
            1, self.color_popup_background, 15, self.HEADER_HEIGHT + 50, 225, 195
        )
        self.lcd.draw_rectangle(
            0, self.color_white, 15, self.HEADER_HEIGHT + 50, 225, 195
        )
        # Draw text with "Feature not available on the screen. Please use klipper"
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_popup_background,
            20,
            self.HEADER_HEIGHT + 55,
            "Feature not available on",
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_popup_background,
            20,
            self.HEADER_HEIGHT + 75,
            "the screen yet, please",
        )
        self.lcd.draw_string(
            False,
            self.lcd.font_8x8,
            self.color_white,
            self.color_popup_background,
            20,
            self.HEADER_HEIGHT + 95,
            "use the klipper interface.",
        )
        # Draw ok button
        self.lcd.draw_icon(
            True, self.selected_language, self.icon_confirm_button, 80, 154
        )
        self.lcd.draw_rectangle(0, self.color_white, 80, 154, 160, 185)

    def show_popup(self, message=""):
        try:
            if not message or len(message) == 0:
                return

            self.time_since_movement = 0
            if self.checkkey != self.MessagePopup:
                self.popup_caller = self.checkkey
            self.checkkey = self.MessagePopup

            # Given the message length, split it into multiple lines
            padding = 15
            max_line = int((self.lcd.screen_width - padding * 4) / self.MENU_CHR_W)
            lines = textwrap.wrap(message, width=max_line)

            # Calculate sizing
            line_height = 18
            button_height = 31
            height = line_height * len(lines) + button_height + padding * 3
            y = (self.lcd.screen_height - self.HEADER_HEIGHT) / 2 - height / 2 + self.HEADER_HEIGHT

            # Draw the outline and fill
            self.lcd.draw_rectangle(1, self.color_popup_background, padding, y, self.lcd.screen_width - padding, y + height)
            self.lcd.draw_rectangle(0, self.color_white, padding, y, self.lcd.screen_width - padding, y + height)

            # Draw each line
            y += padding
            for line in lines:
                self.lcd.draw_string(
                    False,
                    self.lcd.font_8x8,
                    self.color_white,
                    self.color_popup_background,
                    padding * 2,
                    y,
                    line.strip()
                )
                y += line_height 
            
            # Draw ok button
            y += padding
            self.lcd.draw_icon(True, self.selected_language, self.icon_confirm_button, 80, y)
            self.lcd.draw_rectangle(0, self.color_white, 80, y, 160, y + 31)
        except Exception as e:
            # I imagine that on an extreme scenario where firmware_restart is called and this tries to communicate with the LCD
            # This could error out, very unlikely scenario, but either way it's better to catch it and log it
            self.error("Error in show_popup: %s" % e)

    def Erase_Menu_Cursor(self, line):
        self.lcd.draw_rectangle(
            1,
            self.color_background_black,
            0,
            self.MBASE(line) - 18,
            14,
            self.MBASE(line + 1) - 20,
        )

    def Erase_Menu_Text(self, line):
        self.lcd.draw_rectangle(
            1,
            self.color_background_black,
            self.LBLX,
            self.MBASE(line) - 14,
            271,
            self.MBASE(line) + 28,
        )

    def Move_Highlight(self, ffrom, newline):
        self.Erase_Menu_Cursor(newline - ffrom)
        self.Draw_Menu_Cursor(newline)

    def Add_Menu_Line(self):
        self.Move_Highlight(1, self.MROWS)
        self.lcd.draw_line(
            self.color_line,
            18,
            self.MBASE(self.MROWS + 1) - 22,
            238,
            self.MBASE(self.MROWS + 1) - 22,
        )

    def Scroll_Menu(self, dir):
        self.lcd.move_screen_area(
            dir,
            self.MLINE,
            self.color_background_grey,
            12,
            self.HEADER_HEIGHT,
            self.lcd.screen_width - 1,
            self.STATUS_Y,
        )
        if dir == self.scroll_down:
            self.Move_Highlight(-1, 0)
        elif dir == self.scroll_up:
            self.Add_Menu_Line()

    # Redraw the first set of SD Files
    def Redraw_SD_List(self):
        self.select_file.reset()
        self.index_file = self.MROWS
        self.Clear_Menu_Area()  # Leave title bar unchanged, clear only middle of screen
        self.Draw_Back_First()
        fl = self.pd.GetFiles()
        ed = len(fl)
        if ed > 0:
            if ed > self.MROWS:
                ed = self.MROWS
            for i in range(ed):
                self.Draw_SDItem(i, i + 1)
        else:
            self.lcd.draw_string_centered(
                False,
                self.lcd.font_16x32,
                self.color_white,
                self.color_background_black,
                14,
                32,
                self.lcd.screen_width / 2,
                self.lcd.screen_height / 2,
                "No Media"
            )

    def CompletedHoming(self):
        self.pd.HMI_flag.home_flag = False
        if self.checkkey == self.Last_Prepare:
            self.checkkey = self.Prepare
            self.select_prepare.now = self.PREPARE_CASE_HOME
            self.index_prepare = self.MROWS
            self.Draw_Prepare_Menu()
        elif self.checkkey == self.Back_Main:
            self.pd.HMI_ValueStruct.print_speed = self.pd.feedrate_percentage = 100
            # dwin_zoffset = TERN0(HAS_BED_PROBE, probe.offset.z)
            # planner.finish_and_disable()
            self.Goto_MainMenu()

    # --------------------------------------------------------------#
    # --------------------------------------------------------------#

    def icon_Print(self):
        if self.select_page.now == 0:
            self.lcd.draw_icon(True, self.ICON, self.icon_print_selected, 12, 51)
            self.lcd.draw_icon(
                True, self.selected_language, self.icon_TEXT_Print_selected, 13, 120
            )
            self.lcd.draw_rectangle(0, self.color_white, 12, 51, 112, 165)
            # self.lcd.move_screen_area(1, 1, 451, 31, 463, 57, 201)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_print, 12, 51)
            self.lcd.draw_icon(
                True, self.selected_language, self.icon_TEXT_Print, 13, 120
            )
            # self.lcd.move_screen_area(1, 1, 423, 31, 435, 57, 201)

    def icon_Prepare(self):
        if self.select_page.now == 1:
            self.lcd.draw_icon(True, self.ICON, self.icon_prepare_selected, 126, 51)
            self.lcd.draw_icon(
                True, self.selected_language, self.icon_TEXT_Prepare_selected, 127, 120
            )
            self.lcd.draw_rectangle(0, self.color_white, 126, 51, 226, 165)
            # self.lcd.move_screen_area(1, 33, 451, 82, 466, 175, 201)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_prepare, 126, 51)
            self.lcd.draw_icon(
                True, self.selected_language, self.icon_TEXT_Prepare, 127, 120
            )
            # self.lcd.move_screen_area(1, 33, 423, 82, 438, 175, 201)

    def icon_Control(self):
        if self.select_page.now == 2:
            self.lcd.draw_icon(True, self.ICON, self.icon_control_selected, 12, 178)
            self.lcd.draw_icon(
                True, self.selected_language, self.icon_TEXT_Control_selected, 13, 247
            )
            self.lcd.draw_rectangle(0, self.color_white, 12, 178, 112, 292)
            # self.lcd.move_screen_area(1, 85, 451, 132, 463, 48, 318)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_control, 12, 178)
            self.lcd.draw_icon(
                True, self.selected_language, self.icon_TEXT_Control, 13, 247
            )
            # self.lcd.move_screen_area(1, 85, 423, 132, 434, 48, 318)

    def icon_Misc(self, show):
        if show:
            self.lcd.draw_icon(True, self.ICON, self.icon_leveling_selected, 126, 178)
            self.lcd.draw_string_centered(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                self.MENU_CHR_W,
                0,
                175,
                247,
                "Misc"
            )
            self.lcd.draw_rectangle(0, self.color_white, 126, 178, 226, 292)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_leveling, 126, 178)
            self.lcd.draw_string_centered(
                False,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                self.MENU_CHR_W,
                0,
                175,
                247,
                "Misc"
            )

    def icon_StartInfo(self, show):
        if show:
            self.lcd.draw_icon(True, self.ICON, self.icon_Info_1, 145, 246)
            self.lcd.draw_rectangle(0, self.color_white, 126, 178, 226, 292)
            # self.lcd.move_screen_area(1, 132, 451, 159, 466, 186, 318)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_Info_0, 145, 246)
            # self.lcd.move_screen_area(1, 132, 423, 159, 435, 186, 318)

    def show_tune(self):
        if self.select_print.now == 0:
            self.lcd.draw_icon(True, self.ICON, self.icon_tune_selected, 12, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Tune_selected, 12, 225
            )
            self.lcd.draw_rectangle(0, self.color_white, 12, 191, 78, 251)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_tune, 12, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Tune, 12, 225
            )

    def show_continue(self):
        # Todo: Where is icon for continue text? replace for text if not found
        if self.select_print.now == 1:
            self.lcd.draw_icon(True, self.ICON, self.icon_continue_selected, 86, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Pause_selected, 86, 225
            )
            self.lcd.draw_rectangle(0, self.color_white, 86, 191, 151, 251)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_continue, 86, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Pause, 86, 225
            )
            # self.lcd.move_screen_area(1, 1, 424, 31, 434, 121, 325)

    def show_pause(self):
        if self.select_print.now == 1:
            self.lcd.draw_icon(True, self.ICON, self.icon_pause_selected, 86, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Pause_selected, 86, 225
            )
            self.lcd.draw_rectangle(0, self.color_white, 86, 191, 151, 251)
        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_pause, 86, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Pause, 86, 225
            )

    def show_stop(self):
        if self.select_print.now == 2:
            self.lcd.draw_icon(True, self.ICON, self.icon_stop_selected, 160, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Stop_selected, 160, 225
            )
            self.lcd.draw_rectangle(0, self.color_white, 160, 191, 225, 251)

        else:
            self.lcd.draw_icon(True, self.ICON, self.icon_stop, 160, 191)
            self.lcd.draw_icon(
                False, self.selected_language, self.icon_TEXT_Stop, 160, 225
            )

    def Item_Prepare_Move(self, row):
        # Draw Move icon and text
        self.draw_move_en(self.MBASE(row))
        self.Draw_Menu_Line_With_Only_Icons(
            row, self.icon_axis, self.icon_TEXT_move_axis
        )
        self.Draw_More_Icon(row)

    def Item_Prepare_Disable(self, row):
        # Draw Disable Stepper icon and text
        self.Draw_Menu_Line_With_Only_Icons(
            row, self.icon_close_motor, self.icon_TEXT_disable_stepper
        )

    def Item_Prepare_Home(self, row):
        # Draw auto home icon and text
        self.Draw_Menu_Line_With_Only_Icons(
            row, self.icon_homing, self.icon_TEXT_auto_home
        )

    def Item_Prepare_Offset(self, row):
        if self.pd.HAS_BED_PROBE:
            # Draw Z-offset icon and text, iv available
            self.Draw_Menu_Line_With_Only_Icons(
                row, self.icon_z_offset, self.icon_TEXT_Z_Offset
            )
            self.lcd.draw_signed_float(
                True,
                self.lcd.font_8x8,
                self.color_white,
                self.color_background_black,
                2,
                3,
                175,
                self.MBASE(row) - 10,
                self.pd.BABY_Z_VAR * 100,
            )
        else:
            # If not, dont write text, only icon
            self.Draw_Menu_Line(row, self.icon_set_home, "...")

    def Item_Prepare_PLA(self, row):
        # Draw preheat pla icon and text
        self.Draw_Menu_Line_With_Only_Icons(
            row, self.icon_preheat_pla, self.icon_TEXT_preheat_pla
        )

    def Item_Prepare_TPU(self, row):
        # Draw preheat tpu icon and text
        self.Draw_Menu_Line_With_Only_Icons(
            row, self.icon_preheat_tpu, self.icon_TEXT_preheat_tpu
        )

    def Item_Prepare_Cool(self, row):
        # Draw cooldown icon and text
        self.Draw_Menu_Line_With_Only_Icons(
            row, self.icon_cool, self.icon_TEXT_cooldown
        )

    # --------------------------------------------------------------#
    # --------------------------------------------------------------#

    def EachMomentUpdate(self, eventtime):
        # variable update
        update = self.pd.update_variable()
        self.Check_Plugins()
        if self.checkkey == self.PluginScreen:
            self.Refresh_Plugin_Screen()
        self.Refresh_Attached()
        if self.last_status != self.pd.status:
            self.last_status = self.pd.status
            print(self.pd.status)
            if self.pd.status == "printing":
                self.Goto_PrintProcess()
            elif self.pd.status in ["operational", "complete", "standby", "cancelled"]:
                self.Goto_MainMenu()
            elif self.pd.status == "error":
                self.show_popup(self.printer.get_state_message())

        if self.is_manual_probe_active():
            if self.checkkey != self.ManualProbeProcess:
                self.Goto_ManualProbe_Menu()

            # Ensure the status area won't redraw
            update = False
        elif self.checkkey == self.ManualProbeProcess:
            self.Goto_MainMenu()

        if self.checkkey == self.PrintProcess:
            if self.pd.HMI_flag.print_finish and not self.pd.HMI_flag.done_confirm_flag:
                self.pd.HMI_flag.print_finish = False
                self.pd.HMI_flag.done_confirm_flag = True
                # show percent bar and value
                self.Draw_Print_ProgressBar(0)
                # show print done confirm
                self.lcd.draw_rectangle(
                    1,
                    self.color_background_black,
                    0,
                    250,
                    self.lcd.screen_width - 1,
                    self.STATUS_Y,
                )
                self.lcd.draw_icon(
                    True,
                    self.selected_language,
                    self.icon_confirm_button,
                    86,
                    283,
                )
            elif self.pd.HMI_flag.pause_flag != self.pd.printingIsPaused():
                # print status update
                self.pd.HMI_flag.pause_flag = self.pd.printingIsPaused()
                if self.pd.HMI_flag.pause_flag:
                    self.show_continue()
                else:
                    self.show_pause()
            self.Draw_Print_ProgressBar()
            self.Draw_Print_ProgressElapsed()
            self.Draw_Print_ProgressRemain()

        if self.pd.HMI_flag.home_flag:
            if self.pd.ishomed():
                self.CompletedHoming()

        # If not in the following, draw the status area
        status_area_blocklist = [self.MainMenu, self.MessagePopup, self.Misc, self.ManualProbeProcess, self.IconFinder, self.MeshViewer, self.PluginScreen]
        if update and self.checkkey not in status_area_blocklist:
            self.Draw_Status_Area(update)

        # Check for errors and/or incoming messages
        if self.display_status is not None and self.display_status.message and len(self.display_status.message) > 0 and self.last_display_status != self.display_status.message:
            self.show_popup(self.display_status.message)
            self.last_display_status = self.display_status.message

        self.time_since_movement += 1
        if (self.time_since_movement >= self.display_dim_timeout) & (not self.is_dimmed):
            self.lcd.set_backlight_brightness(5)
            self.is_dimmed = True
        elif (self.time_since_movement < self.display_dim_timeout) & (self.is_dimmed):
            self.lcd.set_backlight_brightness(40)
            self.is_dimmed = False

        self.Report_Screen()
        return eventtime + self._update_interval

    def encoder_has_data(self):
        if self.checkkey == self.MainMenu:
            self.HMI_MainMenu()
        elif self.checkkey == self.SelectFile:
            self.HMI_SelectFile()
        elif self.checkkey == self.Prepare:
            self.HMI_Prepare()
        elif self.checkkey == self.Control:
            self.HMI_Control()
        elif self.checkkey == self.PrintProcess:
            self.HMI_Printing()
        elif self.checkkey == self.Print_window:
            self.HMI_PauseOrStop()
        elif self.checkkey == self.AxisMove:
            self.HMI_AxisMove()
        elif self.checkkey == self.TemperatureID:
            self.HMI_Temperature()
        elif self.checkkey == self.Motion:
            self.HMI_Motion()
        elif self.checkkey == self.Info:
            self.HMI_Info()
        elif self.checkkey == self.Tune:
            self.HMI_Tune()
        elif self.checkkey == self.PLAPreheat:
            self.HMI_PLAPreheatSetting()
        elif self.checkkey == self.TPUPreheat:
            self.HMI_TPUPreheatSetting()
        elif self.checkkey == self.MaxSpeed:
            self.HMI_MaxSpeed()
        elif self.checkkey == self.MaxAcceleration:
            self.HMI_MaxAcceleration()
        elif self.checkkey == self.MaxJerk:
            self.HMI_MaxJerk()
        elif self.checkkey == self.Step:
            self.HMI_Step()
        elif self.checkkey == self.Move_X:
            self.HMI_Move_X()
        elif self.checkkey == self.Move_Y:
            self.HMI_Move_Y()
        elif self.checkkey == self.Move_Z:
            self.HMI_Move_Z()
        elif self.checkkey == self.Extruder:
            self.HMI_Move_E()
        elif self.checkkey == self.ETemp:
            self.HMI_ETemp()
        elif self.checkkey == self.Homeoffset:
            self.HMI_Zoffset()
        elif self.checkkey == self.BedTemp:
            self.HMI_BedTemp()
        # elif self.checkkey == self.FanSpeed:
        #     self.HMI_FanSpeed()
        elif self.checkkey == self.PrintSpeed:
            self.HMI_PrintSpeed()
        elif self.checkkey == self.MaxSpeed_value:
            self.HMI_MaxFeedspeedXYZE()
        elif self.checkkey == self.MaxAcceleration_value:
            self.HMI_MaxAccelerationXYZE()
        elif self.checkkey == self.MaxJerk_value:
            self.HMI_MaxJerkXYZE()
        elif self.checkkey == self.Step_value:
            self.HMI_StepXYZE()
        elif self.checkkey == self.FeatureNotAvailable:
            self.HMI_FeatureNotAvailable()
        elif self.checkkey == self.ManualProbeProcess:
            self.HMI_ManualProbe()
        elif self.checkkey == self.Misc:
            self.HMI_Misc()
        elif self.checkkey == self.MessagePopup:
            self.HMI_MessagePopup()
        elif self.checkkey == self.IconFinder:
            self.HMI_IconFinder()
        elif self.checkkey == self.print_preview:
            self.HMI_PrintPreview()
        elif self.checkkey == self.MeshViewer:
            self.HMI_MeshViewer()
        elif self.checkkey == self.PluginScreen:
            self.HMI_PluginScreen()

        self.time_since_movement = 0
        self.Report_Screen()

    def log(self, msg, *args, **kwargs):
        if self._logging:
            logging.info("E3V3SE Display: " + str(msg))

    def error(self, msg, *args, **kwargs):
        logging.error("E3V3SE Display: " + str(msg))

def load_config(config):
    return E3v3seDisplay(config)

def load_config_prefix(config):
    return E3v3seDisplayMacro(config)
