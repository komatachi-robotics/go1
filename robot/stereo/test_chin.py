import unittest
from chin_measure import AUTO, GAIN, EXPOSURE, fixed_light


class Stub:
    def __init__(self, fail=None):
        self.values = {AUTO:3, GAIN:100, EXPOSURE:156}
        self.fail = fail

    def get(self, key):
        return self.values[key]

    def set(self, key, value):
        if self.fail == (key,value):
            raise OSError('control failed')
        self.values[key] = value


class Chin(unittest.TestCase):
    def test_exception_restores_camera(self):
        for failure in (None,(GAIN,255),(EXPOSURE,7200)):
            c = Stub(failure)
            before = dict(c.values)
            with self.assertRaises(OSError):
                with fixed_light(c):
                    self.assertEqual(c.values,{AUTO:1,GAIN:255,EXPOSURE:7200})
                    raise OSError('capture failed')
            self.assertEqual(c.values,before)

    def test_restore_even_when_gain_fails(self):
        c = Stub((GAIN,100))
        with self.assertRaises(OSError):
            with fixed_light(c):
                pass
        self.assertEqual((c.get(AUTO),c.get(EXPOSURE)),(3,156))

    def test_refuse_nonstandard_mode(self):
        c = Stub()
        c.set(AUTO,1)
        with self.assertRaises(RuntimeError):
            with fixed_light(c):
                self.fail('unexpected capture')

    def test_measurement_report(self):
        from io import StringIO
        from report_chin import summarize
        first = 'sequence,capture_us,ready_us,compute_us,valid_pixels\n1,1000,2000,500,23200\n'
        stats = summarize(StringIO(first+'3,81000,82000,600,23200\n'))
        self.assertEqual(stats['missing_between'],1)
        self.assertEqual(stats['steady_fps'],12.5)
        self.assertEqual(stats['median_coverage_pct'],50)
        for row in ('1,81000,82000,500,0','2,1000,3000,500,0','2,3000,154000,500,0',
                    '2,3000,3100,500,0','2,3000,4000,500,46401'):
            with self.assertRaises(ValueError):
                summarize(StringIO(first+row))
