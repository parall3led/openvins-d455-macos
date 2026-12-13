"""Exercise the patched Qt source without a camera or ROS."""
import io
import socket
from unittest.mock import Mock, patch

import numpy as np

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


def check_source(source):
    cam = source.cameras[0]
    assert cam["info"] and cam["camera"].k == [4., 4., 2., 1.]
    assert list(source.imu) == [(1., 1., 2., 3., 4., 5., 6., 0.)]
    assert cam["image_stamp"] == 1.1
    assert cam["image"].pixelColor(4, 2).red() == 14


def test_receiver():
    source = RosSource(SourceSettings(transport="OVSS", image_topic="tcp://localhost:9000"))
    conn = Mock()
    conn.makefile.return_value = io.BytesIO(sample_stream())
    with patch("socket.create_connection", return_value=conn) as connect:
        source.run()
    assert connect.call_args[0][0] == ("localhost", 9000)
    conn.close.assert_called_once()
    check_source(source)


def test_loopback():
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        server.listen()
        server.settimeout(5)
        endpoint = f"tcp://127.0.0.1:{server.getsockname()[1]}"
        source = RosSource(SourceSettings(transport="OVSS", image_topic=endpoint))
        source.start()
        try:
            conn, _ = server.accept()
            with conn:
                conn.sendall(sample_stream())
        finally:
            if not source.wait(5000):
                source.requestInterruption()
            assert source.wait(4000), "OVSS source failed to stop"
    check_source(source)


if __name__ == "__main__":
    test_receiver()
    test_loopback()
    print("ok")
