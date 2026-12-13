"""Run headless OVSS receiver tests, or pass --tcp for a real loopback connection."""
import argparse
import io
import os
import socket
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PyQt5.QtCore import Qt

from test_ovss_roundtrip import SensorStreamWriter
from zstudio.sources import RosSource, SourceSettings


def sample_stream():
    stream = io.BytesIO()
    writer = SensorStreamWriter(stream)
    writer.camera(0, 5, 3, {"k": [4., 4., 2., 1.]}, 0., "cam0")
    writer.imu(1., (1., 2., 3.), (4., 5., 6.))
    writer.frame(0, 1.1, 0.01, np.arange(15, dtype=np.uint8).reshape(3, 5))
    writer.end()
    return stream.getvalue()


class SourceCase(unittest.TestCase):
    def make_source(self, endpoint="tcp://localhost:9000"):
        source = RosSource(SourceSettings(transport="OVSS", image_topic=endpoint))
        self.problems = []
        self.states = []
        # Headless tests do not run a Qt event loop to deliver queued signals.
        source.problem.connect(self.problems.append, Qt.DirectConnection)
        source.state.connect(self.states.append, Qt.DirectConnection)
        return source

    def check_sample(self, source):
        self.assertEqual(self.problems, [])
        self.assertEqual(self.states[-1], "Disconnected")
        cam = source.cameras[0]
        self.assertTrue(cam["info"])
        self.assertEqual(cam["camera"].k, [4., 4., 2., 1.])
        self.assertEqual(list(source.imu), [(1., 1., 2., 3., 4., 5., 6., 0.)])
        self.assertEqual(cam["image_stamp"], 1.1)
        image = cam["image"]
        self.assertEqual((image.width(), image.height()), (5, 3))
        self.assertEqual([image.pixelColor(x, y).red() for y in range(3) for x in range(5)],
                         list(range(15)))


class ReceiverTests(SourceCase):
    def receive(self, data):
        source = self.make_source()
        conn = Mock()
        stream = io.BytesIO(data)
        conn.makefile.return_value = stream
        with patch("socket.create_connection", return_value=conn) as connect:
            source.run()
        self.assertEqual(connect.call_args[0][0], ("localhost", 9000))
        conn.close.assert_called_once()
        self.assertTrue(stream.closed)
        self.assertEqual(self.states[-1], "Disconnected")
        return source

    def test_switching_transport_keeps_ros_topic_separate(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PyQt5.QtWidgets import QApplication
        from zstudio.dialogs import SourceDialog

        app = QApplication.instance() or QApplication([])
        dialog = SourceDialog(SourceSettings(image_topic="/left/camera"))
        dialog.transport.setCurrentText("OVSS")
        dialog.endpoint.setText("tcp://localhost:9000")
        self.assertTrue(dialog.discover_button.isHidden())
        self.assertFalse(dialog.endpoint.isHidden())
        self.assertEqual(dialog.settings().image_topic, "tcp://localhost:9000")
        dialog.transport.setCurrentText("ROS 2")
        self.assertTrue(dialog.endpoint.isHidden())
        self.assertFalse(dialog.discover_button.isHidden())
        self.assertEqual(dialog.settings().image_topic, "/left/camera")
        dialog.close()
        app.processEvents()

    def test_receiver(self):
        self.check_sample(self.receive(sample_stream()))

    def test_malformed_stream_reports_error_and_discards_incomplete_frame(self):
        data = sample_stream()
        for payload, error in ((b"badmagic", "v1 sensor stream"),
                               (data[:8] + b"?", "unknown sensor record"),
                               (data[:-2], "truncated stream")):
            with self.subTest(error=error):
                source = self.receive(payload)
                self.assertEqual(len(self.problems), 1)
                self.assertIn(error, self.problems[0])
                self.assertIsNone(source.cameras[0]["image"])

    def test_invalid_endpoint_rejected_before_connect(self):
        for endpoint in ("tcp://localhost", "udp://host:9000", "host:0", "host:65536"):
            with self.subTest(endpoint=endpoint), self.assertRaises(ValueError):
                self.make_source(endpoint)

    def test_interrupt_stalled_header(self):
        source = self.make_source()
        reading = threading.Event()
        client, peer = socket.socketpair()
        with client, peer:
            # socketpair provides real blocking reads without a TCP listener.
            conn = Mock(wraps=client)
            stream = client.makefile("rb")
            original_read = stream.read

            def read(size):
                reading.set()
                return original_read(size)

            stream.read = read
            conn.makefile.return_value = stream
            peer.sendall(b"OV")
            with stream, patch("socket.create_connection", return_value=conn):
                source.start()
                try:
                    self.assertTrue(reading.wait(3), "receiver never read the header")
                    source.requestInterruption()
                    self.assertTrue(source.wait(2000), "disconnect blocked on a partial header")
                finally:
                    peer.close()
                    source.requestInterruption()
                    self.assertTrue(source.wait(4000))
            conn.close.assert_called_once()
        self.assertEqual(self.problems, [])
        self.assertEqual(self.states[-1], "Disconnected")


class LoopbackTests(SourceCase):
    def test_loopback(self):
        with socket.socket() as server:
            server.bind(("127.0.0.1", 0))
            server.listen()
            server.settimeout(5)
            source = self.make_source(f"tcp://127.0.0.1:{server.getsockname()[1]}")
            source.start()
            try:
                conn, _ = server.accept()
                with conn:
                    conn.sendall(sample_stream())
                    self.assertTrue(source.wait(5000), "end record did not stop receiver")
            finally:
                source.requestInterruption()
                self.assertTrue(source.wait(4000), "OVSS source failed to stop")
        self.check_sample(source)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tcp", action="store_true", help="run only the loopback integration test")
    suite = LoopbackTests if parser.parse_args().tcp else ReceiverTests
    tests = unittest.defaultTestLoader.loadTestsFromTestCase(suite)
    result = unittest.TextTestRunner(verbosity=2).run(tests)
    raise SystemExit(not result.wasSuccessful())
