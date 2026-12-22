"""Build private, camera-specific stereo maps from a verified cameras.json."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys

import cv2 as cv
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
from stereo_replay import fit_vertical, rectifier, rectify_map, tracks

# The catalog's device names are those observed when the profiles were created.
# The reader uses physical ports at runtime instead of these enumeration numbers.
ARCHIVE = {1:(13,1),2:(13,0),3:(14,1),4:(14,0),5:(15,0)}


def profile(index, record, fit=None):
    host, device = ARCHIVE[index]
    cal = record['calibration']
    if (record['host'] != 'nano%d' % host or record['device'] != '/dev/video%d' % device
            or record['settings']['FrameSize'] != [[928,400]]
            or cal['PositonNumber'] != index):
        raise ValueError('camera identity or geometry mismatch')
    translation = np.asarray(cal['Translation'],float)
    baseline = np.linalg.norm(translation)
    if translation.shape != (3,1) or not 20 <= baseline <= 30 or translation[0,0] < 20:
        raise ValueError('invalid stereo baseline')
    parts = [struct.pack('<4sf',b'K23'+str(index).encode(),baseline)]
    eyes = []
    for side in ('Left','Right'):
        k,d,xi,r = [np.asarray(cal[side+name],float) for name in
                    ('IntrinsicMatrix','DistortionCoefficients','Xi','Rotation')]
        if (k.shape != (3,3) or d.size != 4 or xi.size != 1 or r.shape != (3,3)
                or not all(np.isfinite(a).all() for a in (k,d,xi,r))
                or min(k[0,0],k[1,1]) <= 0 or not 0 < xi.item() <= 2
                or not np.allclose(r.T@r,np.eye(3),atol=.001) or np.linalg.det(r)<.999):
            raise ValueError('invalid optics')
        eyes.append((k,d.ravel(),xi.item(),r))
    correction = None
    if fit is not None:
        jpeg = np.frombuffer(fit.read_bytes(),dtype=np.uint8)
        raw = cv.imdecode(jpeg,cv.IMREAD_GRAYSCALE) if jpeg.size else None
        if raw is None or raw.shape not in ((400,928),(800,1856)):
            raise ValueError('invalid calibration pair')
        # Fit at the output resolution when the input is a native V4L2
        # sample. rectify_map expresses the vertical shift at focal 200.
        w,h,f,scale = (232,200,110,2) if raw.shape==(400,928) else (464,400,200,1)
        q,delta = tracks(*rectifier(eyes,w,h,f,scale=scale)(jpeg))
        correction = fit_vertical((q-[(w-1)/2,(h-1)/2])/f,delta[:,1]*(200./f))
    for eye,shift in zip(eyes,(correction,None)):
        planes = rectify_map(eye,232,200,110,2,shift)
        for plane,limit in zip(planes,(464,400)):
            if not ((plane>=0)&(plane<limit)).all():
                raise ValueError('invalid pixel coordinates')
            parts.append(plane.astype('<f4').tobytes())
    return b''.join(parts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('catalog',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--fit',type=Path,required=True,
                        help='directory with camera1.jpg and optional camera2.jpg through camera5.jpg')
    args = parser.parse_args()
    records = json.loads(args.catalog.read_text())
    blobs = {}
    for i in ARCHIVE:
        fit = args.fit/('camera%d.jpg'%i)
        if i==1 and not fit.is_file():
            raise ValueError('front fit pair required')
        if not fit.is_file():
            print('camera %d uses factory geometry only'%i,file=sys.stderr)
        blobs[i] = profile(i,records[str(i)],fit if fit.is_file() else None)
    args.output.mkdir(mode=0o700)
    for i,blob in blobs.items():
        name = 'camera%d.map'%i
        (args.output/name).write_bytes(blob)
        print(hashlib.sha256(blob).hexdigest(),name,sep='  ')


if __name__ == '__main__':
    main()
