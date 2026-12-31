import argparse
import unittest
from unittest.mock import patch
import imu_ble


class TestReceiver(unittest.TestCase):
    def setUp(self):
        parser = argparse.ArgumentParser()
        imu_ble.options(parser)
        self.r = imu_ble.Receiver(parser.parse_args([]))

    # Simular um pacote com o formato da placa para testar o recetor sem Bluetooth.
    def send(self, seq, p=3000, y=-4500, flags=1):
        self.r.receive(None, imu_ble.FRAME.pack(1,flags,seq,100,p,y))
        return self.r.read()[:2]

    def test_wire(self):
        self.r.receive(None, bytes.fromhex("01 01 fe ff 64 00 00 00 b8 0b 6c ee"))
        self.assertEqual(self.r.read()[:2],(.4,-.6))

    def test_control(self):
        self.assertEqual(self.send(1,-500,800),(0,0))
        self.assertEqual(self.send(2,1750,-2650),(.20,-.3))
        self.assertEqual(self.send(3,-6000,9100),(-.4,.6))
        self.r.args.invert_pitch = self.r.args.invert_yaw = True
        self.assertEqual(self.send(4),(-.4,.6))

    def test_invalid(self):
        for i, flags in enumerate((0,16,17)):
            self.assertEqual(self.send(i,flags=flags),(0,0))
        self.send(4)
        self.r.receive(None,b'')
        self.assertEqual(self.r.read()[:2],(0,0))

    def test_timeout(self):
        with patch('imu_ble.time.monotonic',return_value=10):
            self.send(1)
        with patch('imu_ble.time.monotonic',return_value=10.31):
            self.send(1)
            self.assertEqual(self.r.read()[:2],(0,0))

    def test_wrap(self):
        self.send(65535)
        self.assertEqual(self.send(0,0,0),(0,0))
        self.send(3)
        self.assertEqual(self.r.lost,2)


if __name__ == '__main__':
    unittest.main()
