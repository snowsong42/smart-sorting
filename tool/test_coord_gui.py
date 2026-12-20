"""Offline tests. Use 'python tool/test_coord_gui.py'. No real COM or network."""
import csv
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import coord_gui as gui
from corexy_link import Link, parse_status


STATUS = """INIT=READY STATE=2 FAULT=0 HOME_STAGE=0 STEP=0 MOVING=0 CAL=1 RESET=POR clean power-on
XY10=250,600 Z_US=1580 GRIP_NET=100 BASE_OK=1 HOLD=0 GRIP_mA=90 GRIP_FLAGS=03
M1=03/0 M2=03/0 (flags/rpm) UI_RX=20 TOUCH=0 BAD_CRC=0
OMEGA state=IDLE scan=tray placed=0 box1=0 box2=0 box3=0 box4=0 box5=0 box6=0 empty=0 retry=0 pick_retry=0
"""


class Port:
    port = "COM_TEST"

    def __init__(self):
        self.data = b""
        self.sent = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, length):
        chunk, self.data = self.data[:length], self.data[length:]
        return chunk

    def write(self, raw):
        self.sent.append(raw)
        return len(raw)

    def close(self):
        self.closed = True


class ProtocolTests(unittest.TestCase):
    def test_incomplete_busy_stale(self):
        self.assertIsNone(parse_status(STATUS.splitlines()[:-1]))
        for old, new in (("MOVING=0", "MOVING=1"), ("FAULT=0", "FAULT=4"),
                         ("HOLD=0", "HOLD=1"), ("CAL=1", "CAL=0"),
                         ("IDLE", "PICKING"), ("M1=03/0", "M1=03/1"),
                         ("STATE=2", "STATE=3")):
            with self.subTest(new):
                self.assertFalse(parse_status(STATUS.replace(old, new).splitlines()).idle)
        low = parse_status(STATUS.replace("Z_US=1580", "Z_US=1700").splitlines())
        self.assertTrue(low.idle)
        self.assertFalse(low.ready_xy)

    def test_inflight_timeout_and_stop(self):
        now = 1
        p = Port()
        link = Link(p, lambda text: None, lambda: now)
        link.tick()
        self.assertEqual(p.sent, [b"status\n"])
        p.data = ("> status\r\n" + STATUS[:130]).encode()
        link.tick()
        self.assertIsNone(link.current)
        p.data = STATUS[130:].encode()
        link.tick()
        self.assertTrue(link.current.idle)
        now += 0.8
        link.tick()
        self.assertTrue(link.command("step 1\ny+"))
        p.data = STATUS.encode()
        link.tick()
        self.assertIsNone(link.current)
        now += 0.3
        link.tick()
        now += 2
        link.tick()
        self.assertFalse(link.command("step 1\ny-"))
        self.assertTrue(link.command("stop"))
        self.assertEqual(p.sent[-1], b"stop\n")

    def test_camera_pairing(self):
        buf = io.BytesIO()
        gui.Image.new("RGB", (32, 16)).save(buf, "JPEG")
        image = buf.getvalue()
        with patch.object(gui, "http_post") as post, patch.object(gui, "http_get", side_effect=[
            (b'{"capture_id":9}', {}), (b'{"capture_id":1,"ready":true}', {}),
            (image, {"X-Capture-Id": "2"}), (b'{"capture_id":2,"ready":true}', {}),
            (image, {"X-Capture-Id": "2"})]):
            self.assertEqual(gui.App.request_frame()[1]["capture_id"], 2)
            post.assert_called_once_with("/capture")


    def test_firmware_map_homography(self):
        fw = gui.read_firmware_map()
        self.assertTrue(gui.fw_ok(fw), fw.get("error"))
        x, y = gui.fw_estimate(fw, *fw["origin"])
        self.assertAlmostEqual(x, 0.0, places=5)
        self.assertAlmostEqual(y, 0.0, places=5)


class WindowTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.p = Port()
        self.now = 1
        for ctx in (patch.object(gui, "TOOL_DIR", self.folder),
                    patch.object(gui, "SESSION_PATH", self.folder / "session.json"),
                    patch.object(gui, "CAPTURES", self.folder / "captures"),
                    patch("corexy_link.ports", return_value=[]),
                    patch("corexy_link.connect", return_value=self.p)):
            ctx.start()
            self.addCleanup(ctx.stop)
        self.a = a = gui.App()
        def close_window():
            for timer in a.tk.splitlist(a.tk.call("after", "info")):
                a.after_cancel(timer)
            a.destroy()
        self.addCleanup(close_window)
        a.withdraw()
        self.panel = c = a.controls
        c.after_cancel(c.timer)
        self.assertFalse(self.p.sent)
        c.port.set(self.p.port)
        c.toggle_port()
        c.link.clock = lambda: self.now
        self.respond()

    def respond(self, status=STATUS):
        self.now += 1
        conn = self.panel.link
        conn.tick()
        self.assertEqual(self.p.sent[-1], b"status\n")
        self.p.data = status.encode()
        conn.tick()
        self.panel.render()

    @unittest.skipUnless(gui.sys.platform == "win32", "Windows Tk modifier bits")
    def test_numlock_does_not_block_motion(self):
        c = self.panel
        c.keyboard.invoke()
        event = SimpleNamespace(keysym="Left", keycode=0x25, widget=self.a.canvas)
        for event.state in (0x8 | 0x4, 0x8 | 0x20000):
            c.key_down(event)
            self.assertEqual(self.p.sent, [b"status\n"])
        event.state = 0x8
        c.key_down(event)
        self.assertEqual(self.p.sent[-1], b"step 1\nx+\n")

    def test_keyboard_and_motion(self):
        panel = self.panel
        event = SimpleNamespace(keysym="Left", widget=self.a.canvas, state=0)
        panel.key_down(event)
        self.assertEqual(self.p.sent, [b"status\n"])
        panel.keys.set(True)
        event.widget = panel.coords[0]
        panel.key_down(event)
        self.assertEqual(self.p.sent, [b"status\n"])
        event.widget = self.a.canvas
        for key, cmd in (("Left", "x+"), ("Right", "x-"), ("Up", "y+"), ("Down", "y-")):
            event.keysym = key
            panel.key_down(event)
            self.assertEqual(self.p.sent[-1], f"step 1\n{cmd}\n".encode())
            self.respond()
            panel.key_down(event)
            self.assertEqual(self.p.sent[-1], b"status\n")
            panel.held.clear()
        panel.z_move(1)
        self.assertEqual(self.p.sent[-1], b"z 1600\n")
        self.respond(STATUS.replace("Z_US=1580", "Z_US=1700"))
        panel.jog("Up")
        self.assertEqual(self.p.sent[-1], b"status\n")
        panel.z_move(0)
        self.assertEqual(self.p.sent[-1], b"z 1580\n")
        self.respond()
        panel.grip_move(1)
        self.assertEqual(self.p.sent[-1], b"grip move 100\n")
        self.respond()
        panel.grip_move(-1)
        self.assertEqual(self.p.sent[-1], b"grip move -100\n")
        self.respond()
        for field in panel.coords:
            field.insert(0, "50.0")
        panel.goto()
        self.assertEqual(self.p.sent[-1], b"go 50.0 50.0\n")
        event.keysym = "Escape"
        panel.key_down(event)
        self.assertEqual(self.p.sent[-1], b"stop\n")
        panel.disconnect()
        self.assertTrue(self.p.closed)
        self.assertFalse(panel.keys.get())

    def test_window_bindings_and_checkbox(self):
        a, c = self.a, self.panel
        a.attributes("-alpha", 0)
        a.deiconify()
        a.update()
        self.assertTrue(c.keyboard.winfo_ismapped())
        self.assertFalse(c.keys.get())
        c.keyboard.invoke()
        self.assertTrue(c.keys.get())

        def press(widget, key):
            if widget in (a.log_view, a.info, a.sample_list):
                a.tabs.select(widget.master)
            a.update()
            widget.focus_force()
            a.update()
            widget.event_generate(f"<KeyPress-{key}>")
            widget.event_generate(f"<KeyRelease-{key}>")
            a.update()
            self.assertFalse(c.held)

        for widget, key, cmd in (
            (a.canvas, "Left", "step 1\nx+"),
            (a.log_view, "Left", "step 1\nx+"),
            (a.tabs, "Right", "step 1\nx-"),
            (a.sample_list, "Up", "step 1\ny+"),
            (a.info, "Down", "step 1\ny-"),
            (a.canvas, "period", "z 1600"),
            (a.canvas, "bracketleft", "grip move 100"),
            (a.log_view, "bracketright", "grip move -100"),
        ):
            press(widget, key)
            self.assertEqual(self.p.sent[-1], (cmd + "\n").encode())
            self.respond()
        press(c.coords[0], "Left")
        self.assertEqual(self.p.sent[-1], b"status\n")
        c.keyboard.invoke()
        press(a.canvas, "Right")
        self.assertEqual(self.p.sent[-1], b"status\n")
        press(c.coords[0], "Escape")
        self.assertEqual(self.p.sent[-1], b"stop\n")

    def test_four_meter_rows(self):
        meter = self.panel.meter
        self.assertEqual(meter.values, ("25.0", "60.0", "1580", "+100"))
        self.a.attributes("-alpha", 0)
        self.a.deiconify()
        self.a.update()
        meter.paint()
        rows = {meter.itemcget(i, "text"): meter.coords(i)[1]
                for i in meter.find_all() if meter.type(i) == "text"}
        y = [rows[k] for k in ("X", "Y", "Z", "夹爪")]
        self.assertEqual(y, sorted(set(y)))
        self.panel.disconnect()
        self.assertEqual(meter.values, ("-",) * 4)

    def test_record_requires_new_feedback_and_same_selection(self):
        a = self.a
        path = self.folder / "latest.jpg"
        im = gui.Image.new("RGB", (640, 480))
        im.save(path)
        data = path.read_bytes()
        a.set_image(im, path, {"capture_id": 7, "objects": [
            {"box": [40, 40, 70, 90], "u": 75, "v": 85, "shape": 2, "color_name": "red"}]})
        a.begin_object()
        a._click_object((52, 51))
        a.measure()
        self.respond(STATUS.replace("MOVING=0", "MOVING=1"))
        self.assertEqual(a.samples, [])
        self.respond()
        a.measure()
        a._click_object((88, 89), manual=True)
        self.respond()
        self.assertEqual(a.samples, [])
        a._click_object((52, 51))
        a.measure()
        self.respond(STATUS.replace("250,600", "273,645"))
        sample = a.samples[0]
        self.assertEqual((sample["x"], sample["y"], sample["u"], sample["v"]), (27.3, 64.5, 75, 85))
        self.assertEqual((self.folder / sample["frame"]).read_bytes(), data)
        a._click_object((88, 89), manual=True)
        a.add_sample(10, 20)
        with (self.folder / "samples.csv").open(encoding="utf-8-sig") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([r["measurement"] for r in rows], ["serial", "manual"])
        self.assertEqual(rows[0]["object_index"], "0")
        self.assertEqual(rows[0]["grip_net"], "100")
        self.assertEqual(rows[1]["u"], "88.00")
        self.assertEqual(len(json.loads(gui.SESSION_PATH.read_text(encoding="utf8"))["samples"]), 2)
        a._load_session()
        self.assertEqual(len(a.samples), 2)


if __name__ == "__main__":
    unittest.main()

