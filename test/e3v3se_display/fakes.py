# Fakes for the e3v3se_display tests: an LCD that records what the display
# draws, a reactor that runs callbacks at once, printer objects with
# get_status(), and a Klipper API socket server for the plugin endpoint.
#
# Set E3V3SE_RENDER_DIR to a directory to also save each screen a test
# names as a PNG (needs Pillow).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import contextlib, json, os, socket, sys, tempfile, threading, time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'klippy'))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
import gcode, webhooks
from extras import e3v3se_display as ed
from extras.printerInterface import PrinterData

RENDER_DIR = os.environ.get('E3V3SE_RENDER_DIR')


class FakeLCD:
    screen_width, screen_height = 240, 320
    font_8x8, font_6x12, font_8x16, font_12x24, font_16x32 = 0, 1, 2, 3, 4
    color_white, color_black = 0xFFFF, 0x0000

    def __init__(self):
        self.ops = []    # Every draw call, for render()
        self.texts = []  # (x, y, text) of every string drawn

    def draw_rectangle(self, mode, color, x0, y0, x1, y1):
        self.ops.append(('rect', mode, color, x0, y0, x1, y1))

    def draw_string(self, show_bg, size, fg, bg, x, y, s):
        self.texts.append((x, y, s))
        self.ops.append(('text', show_bg, fg, bg, x, y, s))

    def draw_string_centered(self, show_bg, size, fg, bg, cw, ch, x, y, s):
        self.draw_string(show_bg, size, fg, bg, int(x - len(s) * cw / 2.),
                         int(y - ch / 2.), s)

    def draw_int_value(self, *args):
        self.draw_string(True, 0, 0xFFFF, 0x0841, args[-3], args[-2], str(args[-1]))

    def draw_signed_float(self, *args):
        self.draw_string(True, 0, 0xFFFF, 0x0841, args[-3], args[-2],
                         "%.2f" % (args[-1] / 100.,))

    def draw_icon(self, show_bg, lib, icon, x, y):
        self.ops.append(('icon', icon, x, y))

    def draw_line(self, color, x0, y0, x1, y1):
        self.ops.append(('line', color, x0, y0, x1, y1))

    def move_screen_area(self, direction, offset, bg, x0, y0, x1, y1):
        # 2/3 scroll an area; 1 copies label art from the LCD's flash
        if direction in (2, 3):
            self.ops.append(('scroll', direction, offset, bg, x0, y0, x1, y1))

    def labels(self, x):
        return [s for tx, _, s in self.texts if tx == x]

    def save(self, name):
        if RENDER_DIR:
            render(self.ops, os.path.join(RENDER_DIR, name + '.png'))


def render(ops, path):
    from PIL import Image, ImageDraw

    def rgb(c):
        return (((c >> 11) & 0x1F) << 3, ((c >> 5) & 0x3F) << 2, (c & 0x1F) << 3)

    img = Image.new('RGB', (240, 320))
    draw = ImageDraw.Draw(img)
    for op in ops:
        if op[0] == 'rect':
            _, mode, color, x0, y0, x1, y1 = op
            if mode == 1:
                draw.rectangle([x0, y0, x1, y1], fill=rgb(color))
            else:
                draw.rectangle([x0, y0, x1, y1], outline=rgb(color))
        elif op[0] == 'text':
            _, show_bg, fg, bg, x, y, s = op
            if show_bg:
                draw.rectangle([x, y, x + 8 * len(s), y + 16], fill=rgb(bg))
            draw.text((x, y + 2), s, fill=rgb(fg))
        elif op[0] == 'icon':
            _, icon, x, y = op
            draw.rectangle([x, y, x + 15, y + 15], outline=(120, 120, 120))
            draw.text((x + 1, y + 2), str(icon), fill=(120, 120, 120))
        elif op[0] == 'line':
            _, color, x0, y0, x1, y1 = op
            draw.line([x0, y0, x1, y1], fill=rgb(color))
        elif op[0] == 'scroll':
            _, direction, offset, bg, x0, y0, x1, y1 = op
            region = img.crop((x0, y0, x1, y1))
            draw.rectangle([x0, y0, x1, y1], fill=rgb(bg))
            img.paste(region, (x0, y0 + (-offset if direction == 2 else offset)))
            draw = ImageDraw.Draw(img)
    img.save(path)


class FakeReactor:
    def register_callback(self, callback):
        callback(0.)

    def monotonic(self):
        return time.monotonic()


class Status:
    def __init__(self, **fields):
        self.fields = fields

    def get_status(self, eventtime):
        return dict(self.fields)


class FakePrinter:
    def __init__(self, objects):
        self.objects = objects

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)


class FakePD(PrinterData):
    """PrinterData with its class defaults and a scripted bed mesh."""

    def __init__(self, mesh=None, calibrate_error=None, pending=True, save_error=None):
        self.mesh, self.calibrate_error = mesh, calibrate_error
        self.pending, self.save_error = pending, save_error
        self.calibrations = self.saves = 0

    def get_probed_mesh(self):
        return self.mesh

    def mesh_calibrate(self):
        self.calibrations += 1
        if self.calibrate_error:
            raise Exception(self.calibrate_error)
        self.mesh = MESH5

    def save_config_pending(self):
        return self.pending

    def save_config(self):
        self.saves += 1
        if self.save_error:
            raise Exception(self.save_error)


class FakeGcode:
    """Records scripts; M117 shows a popup, FAIL raises like an unknown command."""

    def __init__(self):
        self.display = None
        self.scripts = []

    def run_script(self, script):
        self.scripts.append(script)
        if script.startswith('M117 '):
            self.display.show_popup(script[5:])
        if script == 'FAIL':
            raise gcode.CommandError('Unknown command FAIL')

    run_script_from_command = run_script

    def respond_info(self, msg):
        pass


MESH5 = {'profile_name': 'default', 'probed_matrix': [
    [-0.12, -0.05, 0.01, 0.04, 0.08],
    [-0.08, -0.02, 0.03, 0.06, 0.10],
    [-0.04, 0.00, 0.05, 0.09, 0.13],
    [-0.01, 0.03, 0.07, 0.11, 0.16],
    [0.02, 0.06, 0.10, 0.15, 0.21]]}


def make_display(pd=None, macros=0, objects=None):
    """An E3v3seDisplay without klippy: the state __init__ sets, fake I/O."""
    d = ed.E3v3seDisplay.__new__(ed.E3v3seDisplay)
    d.lcd = FakeLCD()
    d.reactor = FakeReactor()
    d.pd = pd if pd is not None else FakePD()
    d.printer = FakePrinter(objects if objects is not None else {})
    d.gcode = FakeGcode()
    d.gcode.display = d
    d.selected_language = 0
    d._logging = False
    d.custom_macros = [{'id': 'MACRO%d' % i, 'icon': 14, 'label': 'Macro %d' % i,
                        'gcode': 'M117 %d' % i} for i in range(macros)]
    d.plugins, d.plugin_stack, d.plugin_return, d.plugin_rows = {}, [], 'misc', []
    d.select_plugin, d.index_plugin = ed.select_t(), d.MROWS
    d.plugin_edit, d.plugin_shown, d.attached, d.last_screen = None, {}, {}, None
    # The class shares its select_t objects between instances; give each
    # display its own
    for name in ('select_misc', 'select_mesh', 'select_prepare', 'select_control',
                 'select_tune'):
        setattr(d, name, ed.select_t())
    d.checkkey = d.Misc
    d.encoder_state = d.ENCODER_DIFF_NO
    d.Goto_MainMenu = lambda: setattr(d, 'checkkey', d.MainMenu)
    d.Draw_Status_Area = lambda *args, **kwargs: None
    return d


def key(d, state, times=1, lock=None):
    for _ in range(times):
        with lock or contextlib.nullcontext():
            d.encoder_state = state
            d.encoder_has_data()


class ApiServer:
    """Klipper API socket server: each request goes through
    webhooks.WebRequest into a handler, like klippy's ClientConnection.
    An exception other than a command error is recorded where klippy
    would call invoke_shutdown."""

    def __init__(self, endpoints):
        self.endpoints = endpoints
        self.lock = threading.RLock()
        self.shutdowns = []
        self.conns = []
        self.dir = tempfile.mkdtemp(prefix='e3v3se_display_')
        self.path = os.path.join(self.dir, 'klippy.sock')
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.bind(self.path)
        self.sock.listen(4)
        threading.Thread(target=self._accept, daemon=True).start()

    def close(self):
        self.sock.close()
        for conn in self.conns:
            conn.sock.close()
        os.remove(self.path)
        os.rmdir(self.dir)

    def _accept(self):
        while True:
            try:
                sock, _ = self.sock.accept()
            except OSError:
                return
            conn = Conn(sock)
            self.conns.append(conn)
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        buf = b''
        while True:
            try:
                data = conn.sock.recv(4096)
            except OSError:
                data = b''
            if not data:
                conn.closed = True
                return
            parts = (buf + data).split(b'\x03')
            buf = parts.pop()
            for raw in parts:
                with self.lock:
                    wr = webhooks.WebRequest(conn, raw)
                    try:
                        self.endpoints[wr.get_method()](wr)
                    except gcode.CommandError as e:
                        wr.set_error(webhooks.WebRequestError(str(e)))
                    except Exception as e:
                        self.shutdowns.append(repr(e))
                        wr.set_error(webhooks.WebRequestError(str(e)))
                    result = wr.finish()
                if result is not None:
                    conn.send(result)


class Conn:
    def __init__(self, sock):
        self.sock, self.closed = sock, False

    def send(self, data):
        try:
            self.sock.sendall(json.dumps(data).encode() + b'\x03')
        except OSError:
            self.closed = True

    def is_closed(self):
        return self.closed


class RawClient:
    """An API client that speaks the socket protocol by hand."""

    def __init__(self, path):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.connect(path)
        self.buf, self.events = b'', []

    def _read(self):
        while b'\x03' not in self.buf:
            self.buf += self.sock.recv(4096)
        msg, self.buf = self.buf.split(b'\x03', 1)
        return json.loads(msg)

    def call(self, method, **params):
        request = {'id': 1, 'method': method, 'params': params}
        self.sock.sendall(json.dumps(request).encode() + b'\x03')
        while True:
            msg = self._read()
            if msg.get('id') == 1:
                return msg
            self.events.append(msg['params'])

    def drain(self):
        self.sock.settimeout(0.3)
        try:
            while True:
                self.events.append(self._read()['params'])
        except socket.timeout:
            pass
        self.sock.settimeout(None)
        return self.events

    def close(self):
        self.sock.close()


def wait_for(lock, cond, what, timeout=5.):
    end = time.time() + timeout
    while time.time() < end:
        with lock:
            if cond():
                return
        time.sleep(0.02)
    raise AssertionError('timeout waiting for ' + what)
