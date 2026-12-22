"""Generate and score synthetic stereo fixtures for the standalone reader."""
import argparse
from pathlib import Path
import struct
import cv2 as cv
import numpy as np


def project(pixels, maps):
    # Splat a rectified texture into raw sensor coordinates. Only score
    # the central region where both eyes have overlapping samples.
    u,v = maps
    x,y = np.floor(u).astype(int),np.floor(v).astype(int)
    weights = np.zeros((400,464))
    image = np.zeros_like(weights)
    for dx in (0,1):
        for dy in (0,1):
            w = (1-abs(u-x-dx))*(1-abs(v-y-dy))
            np.add.at(weights,(y+dy,x+dx),w)
            np.add.at(image,(y+dy,x+dx),w*pixels)
    return np.rint(image/np.maximum(weights,1e-10)).astype('uint8')


def fixture(profile):
    maps = np.frombuffer(profile,'<f4',offset=8).reshape(2,2,200,232)
    left = np.random.default_rng(42).integers(0,256,(200,232),dtype='uint8')
    right = np.roll(left,-8,axis=1)
    return np.hstack([project(right,maps[0]),project(left,maps[1])])


def score(profile, data):
    expected = struct.unpack_from('<f',profile,4)[0]*110/8
    z = np.frombuffer(data,'<u2').reshape(200,232)[20:-20,32:-32]
    good = np.mean(abs(z.astype(float)-expected)<=10)
    if good < .90:
        raise ValueError('only %.1f%% of pixels within 10 mm of synthetic plane'%(good*100))
    return 'synthetic %.1f mm, median %.1f mm, %.1f%% within 10 mm'%(expected,np.median(z),good*100)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile',type=Path)
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument('--generate',type=Path)
    target.add_argument('--score',type=Path)
    args = parser.parse_args()
    profile = args.profile.read_bytes()
    if args.generate:
        if not cv.imwrite(str(args.generate),fixture(profile)):
            raise OSError('JPEG write failed')
    else:
        print(score(profile,args.score.read_bytes()))
