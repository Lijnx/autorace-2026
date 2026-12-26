"""MAVLink 2 sample frames from pymavlink, matching the observed Rover mode."""
import unittest

from probe import heartbeats


class ProbeTest(unittest.TestCase):
    def test_fragment_and_multiple_frames(self):
        disarmed = bytes.fromhex('fd090000000101000000100000000a0341020395f8')
        armed = bytes.fromhex('fd090000000101000000100000000a03c10203fbd5')
        data = disarmed[7:] + disarmed + armed + armed[:-1]
        self.assertEqual(list(heartbeats(data)), [(16, False), (16, True)])

    def test_corrupt_or_other_protocol(self):
        bad_crc = bytes.fromhex('fd090000000101000000100000000a0341020395ff')
        self.assertEqual(list(heartbeats(bad_crc + b'\x7e' * 40)), [])


if __name__ == '__main__':
    unittest.main()
