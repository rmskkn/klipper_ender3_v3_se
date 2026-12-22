#!/usr/bin/env python3
# Remote plugins for the Ender 3 V3 SE display ([e3v3se_display])
#
# Build a plugin in Python from a few primitives, and run() sends it to the
# display as one JSON description through the e3v3se_display/plugin
# endpoint. The display runs the menus itself: the plugin's own rows form a
# Misc entry, submenus nest, attach() adds a row to the end of Prepare,
# Control or Tune, and show_if hides rows by printer state. Rows with a
# Python callback come back here as "action" events and run on this host,
# and on_screen hears every screen change of the display, so a plugin can
# live on any machine that reaches the Klipper API socket.
#
#   from e3v3se_display_plugin import Plugin, state_in
#   plugin = Plugin("hello", "Hello")
#   plugin.value("Nozzle", "extruder", "temperature", "{:.1f} C")
#   plugin.button("Home", gcode="G28")
#   plugin.button("Say hi", on_click=lambda p: p.gcode("M117 hi"))
#   tools = plugin.menu("Tools")
#   tools.button("Level", gcode="BED_MESH_CALIBRATE")
#   plugin.attach("tune").button("Pause", gcode="PAUSE",
#                                show_if=state_in("printing"))
#   plugin.run("/home/pi/printer_data/comms/klippy.sock")
#
# Running this file starts the demo plugin. On the printer host:
#   python3 scripts/e3v3se_display_plugin.py ~/printer_data/comms/klippy.sock
#
# On another machine, forward the Klipper API socket over SSH first:
#   ssh -N -o StreamLocalBindUnlink=yes \
#       -L /tmp/klippy.sock:/home/pi/printer_data/comms/klippy.sock pi@printer &
#   python3 scripts/e3v3se_display_plugin.py /tmp/klippy.sock
#
# Restart the script after a change: the display drops the entry when the
# connection closes and takes the new one when it connects again.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json, socket, sys


class Klippy:
    """Minimal client for the Klipper API socket (JSON messages ending in 0x03)."""

    def __init__(self, path):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.connect(path)
        self.buffer = b""
        self.last_id = 0
        self.pending = []  # Messages that arrived while waiting for a response

    def _read(self):
        while b"\x03" not in self.buffer:
            data = self.sock.recv(4096)
            if not data:
                raise ConnectionError("Klipper closed the connection")
            self.buffer += data
        msg, self.buffer = self.buffer.split(b"\x03", 1)
        return json.loads(msg)

    def call(self, method, **params):
        self.last_id += 1
        request = {"id": self.last_id, "method": method, "params": params}
        self.sock.sendall(json.dumps(request).encode() + b"\x03")
        while True:
            msg = self._read()
            if msg.get("id") == self.last_id:
                if "error" in msg:
                    raise RuntimeError("%s: %s" % (method, msg["error"]["message"]))
                return msg["result"]
            self.pending.append(msg)

    def next_message(self):
        if self.pending:
            return self.pending.pop(0)
        return self._read()


def show_if(obj, field, *values):
    """Condition for a row: show it only while obj.field is one of values."""
    return {"object": obj, "field": field, "in": list(values)}


def state_in(*states):
    """Condition on the print state: standby, printing, paused, complete, ..."""
    return show_if("print_stats", "state", *states)


class Menu:
    """A list of rows. Each add method takes show_if=<condition>."""

    def __init__(self, plugin, items):
        self.plugin, self.items = plugin, items

    def text(self, label, show_if=None):
        """Static row."""
        self._add({"type": "text", "label": label}, show_if)

    def value(self, label, obj, field, format="{}", show_if=None):
        """Live row: printer object field, refreshed by the display every second."""
        self._add({"type": "value", "label": label, "object": obj,
                   "field": field, "format": format}, show_if)

    def button(self, label, gcode=None, on_click=None, show_if=None):
        """Click runs gcode on the printer, or on_click(plugin) on this host."""
        self._add({"type": "button", "label": label}, show_if, gcode, on_click)

    def number(self, label, value, min, max, step, gcode=None, on_change=None,
               show_if=None):
        """Click edits, turn changes, click applies: gcode with {value}
        filled in, or on_change(plugin, value) on this host."""
        self._add({"type": "number", "label": label, "value": value,
                   "min": min, "max": max, "step": step}, show_if, gcode, on_change)

    def menu(self, label, show_if=None):
        """Submenu row; returns the new Menu to fill."""
        item = {"type": "menu", "label": label, "items": []}
        self._add(item, show_if)
        return Menu(self.plugin, item["items"])

    def _add(self, item, show_if, gcode=None, callback=None):
        if show_if is not None:
            item["show_if"] = show_if
        if item["type"] in ("button", "number"):
            if (gcode is None) == (callback is None):
                raise ValueError("%s: give gcode or a callback" % item["label"])
            if gcode is not None:
                item["gcode"] = gcode
            else:
                item["action"] = "action%d" % len(self.plugin.callbacks)
                self.plugin.callbacks[item["action"]] = callback
        self.items.append(item)


class Plugin(Menu):
    """A display plugin. Its own rows form a Misc entry; attach() adds rows
    to the end of a built-in menu (buttons and submenus only)."""

    def __init__(self, name, label, icon=14):
        self.name, self.label, self.icon = name, label, icon
        self.callbacks = {}     # action name -> Python callback
        self.attached = {}      # built-in menu -> rows
        self.on_screen = None   # on_screen(plugin, screen, title) on every screen change
        self.klippy = None
        Menu.__init__(self, self, [])

    def attach(self, menu):
        """Rows at the end of "prepare", "control" or "tune"."""
        return Menu(self, self.attached.setdefault(menu, []))

    def description(self):
        desc = {"name": self.name, "label": self.label, "icon": self.icon}
        if self.items:
            desc["items"] = self.items
        attach = {menu: rows for menu, rows in self.attached.items() if rows}
        if attach:
            desc["attach"] = attach
        return desc

    def gcode(self, script):
        """Run gcode on the printer, for use inside callbacks."""
        self.klippy.call("gcode/script", script=script)

    def send(self):
        """Send the description; call again after changing rows."""
        self.klippy.call("e3v3se_display/plugin", plugin=self.description(),
                         response_template={"method": "display_event"})

    def run(self, socket_path):
        self.klippy = Klippy(socket_path)
        self.send()
        print("Registered plugin %s" % self.name)
        try:
            while True:
                msg = self.klippy.next_message()
                if msg.get("method") == "display_event":
                    self._on_event(msg["params"])
        except (ConnectionError, KeyboardInterrupt) as e:
            print(e or "Stopped")

    def _on_event(self, event):
        print("event:", event)
        try:
            if event["event"] == "screen" and self.on_screen is not None:
                self.on_screen(self, event["screen"], event["title"])
            elif event["event"] == "action":
                callback = self.callbacks[event["action"]]
                if event["value"] is None:
                    callback(self)
                else:
                    callback(self, event["value"])
        except RuntimeError as e:  # A gcode error from a callback
            print(e)


def add_filament_rows(menu):
    menu.value("Nozzle", "extruder", "temperature", "{:.1f} C")
    menu.button("Heat 200 C", gcode="M104 S200")
    menu.button("Load 50 mm", gcode="M83\nG1 E50 F300")
    menu.button("Unload 50 mm", gcode="M83\nG1 E-50 F1200")


def demo_plugin():
    plugin = Plugin("demo", "Plugin demo")
    plugin.text("Remote plugin")
    plugin.value("Nozzle", "extruder", "temperature", "{:.1f} C")
    plugin.value("Bed", "heater_bed", "temperature", "{:.1f} C")
    plugin.value("State", "print_stats", "state")
    plugin.button("Preheat PLA", gcode="M140 S60\nM104 S200",
                  show_if=state_in("standby", "complete", "cancelled"))
    plugin.button("Cool down", gcode="TURN_OFF_HEATERS")
    plugin.number("Speed %", 100, 10, 200, 10, gcode="M220 S{value}")
    add_filament_rows(plugin.menu("Filament"))
    host = plugin.menu("Host")
    host.button("Ping host",
                on_click=lambda p: p.gcode("M117 pong from the plugin host"))
    host.number("Send to host", 5, 0, 10, 1,
                on_change=lambda p, value: p.gcode("M117 host got %s" % value))

    # Rows in the built-in menus
    add_filament_rows(plugin.attach("prepare").menu("Filament"))
    plugin.attach("control").button(
        "Ping host", on_click=lambda p: p.gcode("M117 pong from the plugin host"))
    tune = plugin.attach("tune")  # Shown while printing: one of the two at a time
    tune.button("Pause", gcode="PAUSE", show_if=state_in("printing"))
    tune.button("Resume", gcode="RESUME", show_if=state_in("paused"))

    plugin.on_screen = lambda p, screen, title: print("display shows", screen, title or "")
    return plugin


def main():
    if len(sys.argv) != 2:
        sys.stderr.write("Usage: %s <klippy socket>\n" % sys.argv[0])
        sys.exit(1)
    demo_plugin().run(sys.argv[1])


if __name__ == "__main__":
    main()
