import struct
import unittest
from state_bms import observe


def packet(low=True, soc=47, length=None):
    n = length or (820 if low else 1087)
    ip = bytearray(n+28)
    ip[0], ip[9] = 69, 17
    ip[12:16] = bytes([192,168,123,10 if low else 161])
    struct.pack_into('!H',ip,2,n+28)
    struct.pack_into('!HHH',ip,20,8007 if low else 8082,8008,n+8)
    ip[28:31] = bytes([254,239,255 if low else 238])
    cells = [110,111,112,113,114,115,0,0,0,0]
    struct.pack_into('<4BiH4b'+('10B' if low else '10H'),ip,28+(715 if low else 835),
                     1,2,3,soc,-1234,88,-1,22,23,24,
                     *(cells if low else [v*32 for v in cells]))
    return ip


class StateBMS(unittest.TestCase):
    def test_wire_and_expanded(self):
        for low,n in [(True,820),(True,807),(False,1087)]:
            data = observe(packet(low,length=n))
            self.assertEqual(data['soc'],47)
            self.assertEqual(data['current_ma'],-1234)
            self.assertEqual(data['cycles'],88)
            self.assertEqual(data['bq_c'],[-1,22])
            self.assertEqual(data['mcu_c'],[23,24])
            self.assertEqual(data['cell_mv'],[3520,3552,3584,3616,3648,3680])
            self.assertEqual(data['sum_mv'],21600)
        self.assertEqual(observe(packet(soc=0))['soc'],0)

    def test_reject(self):
        for i in [0,2,6,9,15,20,25,28,30]:
            bad = packet()
            bad[i] ^= 1
            self.assertIsNone(observe(bad))
        for bad in [packet()[:-1],bytes(28+614),bytes(28+129),b'']:
            self.assertIsNone(observe(bad))
        self.assertEqual(observe(packet(soc=255))['error'],'invalid SOC')
        bad = packet()
        bad[28+729] = 0
        self.assertIsNone(observe(bad)['sum_mv'])

    def test_documented_high_state_flag(self):
        data = packet(False)
        expected = observe(data)
        data[30] = 0
        self.assertEqual(observe(data), expected)
        for flag in (1, 0xf0, 0xff):
            data[30] = flag
            self.assertIsNone(observe(data))
