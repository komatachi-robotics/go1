import copy
import struct
import unittest

import profiles


def fixture():
    cal = dict(PositonNumber=2, Translation=[[25],[0],[0]])
    for side in ('Left','Right'):
        cal[side+'IntrinsicMatrix'] = [[370,0,464],[0,380,400],[0,0,1]]
        cal[side+'DistortionCoefficients'] = [[0,0,0,0]]
        cal[side+'Xi'] = 1.
        cal[side+'Rotation'] = [[1,0,0],[0,1,0],[0,0,1]]
    return dict(host='nano13',device='/dev/video0',calibration=cal,
                settings={'FrameSize':[[928,400]]})


class Profiles(unittest.TestCase):
    def test_profile(self):
        blob = profiles.profile(2,fixture())
        self.assertEqual(len(blob),8+4*4*232*200)
        self.assertEqual(struct.unpack_from('<4sf',blob),(b'K232',25.0))

    def test_bad_metadata(self):
        original = fixture()
        for key,value in [('host','nano15'),('device','/dev/video1'),
                          ('settings',{'FrameSize':[[1856,800]]})]:
            with self.assertRaises(ValueError):
                profiles.profile(2,dict(original,**{key:value}))
        for key,value in [('PositonNumber',1),('Translation',[[50],[0],[0]]),
                          ('LeftXi',float('nan')),('RightRotation',[[0]*3]*3)]:
            data = copy.deepcopy(original)
            data['calibration'][key] = value
            with self.assertRaises(ValueError):
                profiles.profile(2,data)

    def test_native_pair(self):
        import check_native
        import cv2
        from unittest.mock import Mock
        original = profiles.profile(2,fixture())
        raw = check_native.fixture(original)
        pair = Mock()
        pair.read_bytes.return_value = cv2.imencode('.jpg',raw)[1].tobytes()
        fitted = profiles.profile(2,fixture(),pair)
        self.assertEqual(len(fitted),len(original))
        self.assertEqual(fitted[:8],original[:8])
        for bad in (b'',b'bad',cv2.imencode('.jpg',raw[:200])[1].tobytes()):
            pair.read_bytes.return_value = bad
            with self.assertRaisesRegex(ValueError,'invalid calibration pair'):
                profiles.profile(2,fixture(),pair)
