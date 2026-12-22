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

    def test_live_tick_wrap_and_expiry(self):
        from state_bms import LivePack
        pack = LivePack()
        ip = packet(soc=0)
        for t,tick in enumerate([0xfffffffe,0xffffffff,0]):
            struct.pack_into('<I',ip,28+755,tick)
            pack.accept(ip,observe(ip),t*.1)
            self.assertEqual(pack.display(t*.1)['battery_pct'],0 if t==2 else None)
        pack.accept(ip,observe(ip),.8)
        self.assertIsNone(pack.display(1)['battery_pct'])
        struct.pack_into('<I',ip,28+755,4)
        pack.accept(ip,observe(ip),1.1)
        self.assertIsNone(pack.display(1.1)['battery_pct'])

    def test_live_bad_cells_and_tick_reset(self):
        from state_bms import LivePack
        pack = LivePack()
        ip = packet()
        for i,tick in enumerate([4,5,6,1,2,3,4]):
            struct.pack_into('<I',ip,28+755,tick)
            if i==6:
                ip[28+729] = 0
            pack.accept(ip,observe(ip),i*.1)
            self.assertEqual(pack.display(i*.1)['battery_pct'],47 if i in (2,5) else None)

    def test_application_feed(self):
        from state_bms import LivePack
        ip = packet(False,soc=23)
        ip[16:20] = ip[12:16]
        struct.pack_into('!HH',ip,20,8010,8084)
        self.assertEqual(observe(ip)['source'],'AppState')
        self.assertEqual(observe(ip)['soc'],23)
        for index in (12,16,20,22):
            wrong = ip.copy()
            wrong[index] ^= 1
            self.assertIsNone(observe(wrong))
        pack = LivePack()
        for i in range(3):
            ip[28+22] = i
            pack.accept(ip,observe(ip),i/10)
        shown = pack.display(.3)
        self.assertIsNone(shown['battery_pct'])
        self.assertEqual(shown['unverified_pct'],{'AppState':23})
        pack.accept(ip,observe(ip),.7)
        self.assertNotIn('unverified_pct',pack.display(.8))
        ip[28+838] = 101
        pack.accept(ip,observe(ip),.9)
        self.assertFalse(pack.forwarded)

    def test_expanded_lcm_is_forwarded_only(self):
        from state_bms import LivePack
        for low in (True,False):
            channel = b'LCM_Low_State' if low else b'LCM_High_State'
            state = packet(False,soc=36)[28:]
            if low:
                state = state[:937]
                state[2] = 255
            ip = packet(False)[:28]+b'LC02'+bytes(4)+channel+b'\0'+state
            ip[16:20] = bytes([239,255,76,67])
            struct.pack_into('!H',ip,2,len(ip))
            struct.pack_into('!HHH',ip,20,40121,7667,len(ip)-20)
            pack = LivePack()
            for i in range(3):
                ip[35] = i
                pack.accept(ip,observe(ip),i/100)
            self.assertNotIn('unverified_pct',pack.display(.1))
            for i in (1,2):
                struct.pack_into('<I',ip,len(ip)-len(state)+(885 if low else 22),i)
                pack.accept(ip,observe(ip),i/10)
            shown = pack.display(.3)
            self.assertIsNone(shown['battery_pct'])
            self.assertEqual(shown['unverified_pct'],{channel.decode():36})
            self.assertNotIn('unverified_pct',pack.display(1.0))
            for offset in (15,16,22,28,36,37+len(channel),39+len(channel)):
                bad = ip.copy()
                bad[offset] ^= 1
                self.assertIsNone(observe(bad))


class UsageTests(unittest.TestCase):
    def test_signed_energy(self):
        from state_bms import Usage
        meter = Usage()
        self.assertIsNone(meter.report(0)['power_w'])
        meter.sample(0,24000,-2000)
        self.assertIsNone(meter.report(0)['net_wh'])
        meter.sample(.5,22000,-1000)
        meter.sample(1,22000,1000)
        data = meter.report(1)
        self.assertEqual(data['power_w'],-22)
        self.assertEqual(data['peak_w'],48)
        self.assertAlmostEqual(data['mean_w'],17.5)
        self.assertAlmostEqual(data['net_wh'],17.5/3600)
        self.assertAlmostEqual(data['net_mah'],750/3600)
        self.assertIsNone(meter.report(2)['power_w'])

    def test_gaps_duplicates_resets_and_bad_cells(self):
        from state_bms import LivePack
        pack = LivePack()
        for stamp,tick in [(0,1),(.1,2),(.3,2),(.4,1),(.5,2),(.6,3),(.7,4),(2,5)]:
            ip = packet()
            struct.pack_into('<I',ip,28+755,tick)
            if tick==3:
                ip[28+729] = 0
            pack.accept(ip,observe(ip),stamp)
        data = pack.display(2)['usage']
        self.assertAlmostEqual(data['covered_s'],.2)
        self.assertAlmostEqual(data['net_wh'],21.6*1.234*.2/3600)

    def test_forwarded_power_is_separate(self):
        from state_bms import LivePack
        pack = LivePack()
        ip = packet(False)
        for t in (0,.25,.5):
            ip[50] = int(t>0)
            pack.accept(ip,observe(ip),t)
        data = pack.display(.5)
        self.assertIsNone(data['usage']['net_wh'])
        self.assertEqual(data['unverified_usage']['HighState']['covered_s'],.25)
