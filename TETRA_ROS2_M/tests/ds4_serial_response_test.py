"""Serial regressions using PTYs only; never opens robot hardware."""
import ctypes
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import unittest


class SerialResponseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        root = Path(__file__).resolve().parents[1] / 'tetra/include'
        lib = Path(cls.temp.name) / 'serial.so'
        subprocess.run(['gcc', '-shared', '-fPIC', '-I', str(root),
                        str(root / 'rs232.c'), str(root / 'rs232_common.c'),
                        '-o', str(lib)], check=True)
        cls.lib = ctypes.CDLL(str(lib))
        cls.lib.open_port.argtypes = [ctypes.c_char_p]

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.master, self.slave = os.openpty()
        self.lib.set_terminal(self.slave, 115200, 1)
        self.buffer = (ctypes.c_ubyte * 255)()

    def tearDown(self):
        os.close(self.master)
        os.close(self.slave)

    def test_fragmented_frame(self):
        def send():
            for byte in b'\x020123\x03\x03':
                os.write(self.master, bytes([byte]))
                time.sleep(.005)
        thread = threading.Thread(target=send)
        thread.start()
        result = self.lib.get_response(self.slave, self.buffer)
        thread.join()
        self.assertEqual(result, 0)

    def test_bad_checksum(self):
        os.write(self.master, b'\x020\x03\x00')
        self.assertEqual(self.lib.get_response(self.slave, self.buffer), -1)

    def test_missing_response(self):
        self.assertEqual(self.lib.get_response(self.slave, self.buffer), -1)

    def test_exclusive_driver_lock(self):
        path = os.ttyname(self.slave).encode()
        first = self.lib.open_port(path)
        self.assertGreaterEqual(first, 0)
        try:
            second = self.lib.open_port(path)
            if second >= 0:
                os.close(second)
            self.assertEqual(second, -1)
        finally:
            os.close(first)


if __name__ == '__main__':
    unittest.main()
