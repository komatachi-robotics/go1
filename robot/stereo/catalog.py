"""Verify the offline deduplicated archive and materialize camera data."""
import csv
import hashlib
import json
from pathlib import Path
import re
import sys
import math

root = Path(sys.argv[1])
hosts = ('pi', 'nano13', 'nano14', 'nano15')
manifests = {h: json.loads((root/(h+'.json')).read_text()) for h in hosts + tuple(h+"_extra" for h in hosts)}
objects = {}
for host, manifest in manifests.items():
    for name, (digest, size) in manifest.items():
        p = root/host/name
        if p.is_file():
            if (not p.resolve().is_relative_to(root.resolve()) or
                    p.stat().st_size != size or hashlib.sha256(p.read_bytes()).hexdigest() != digest):
                raise ValueError("Invalid archive object: " + str(p))
            objects[digest] = p.relative_to(root)

for manifest in manifests.values():
    for digest, size in manifest.values():
        if digest not in objects or (root/objects[digest]).stat().st_size != size:
            raise ValueError("Missing or inconsistent archive object: " + digest)

with (root/'files.csv').open('w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['host','original_path','bytes','sha256','local_copy'])
    for host, manifest in manifests.items():
        for name,(digest,size) in manifest.items():
            writer.writerow([host,name,size,digest,objects[digest]])


def text(host, path):
    return (root/objects[manifests[host][path][0]]).read_text()


def matrices(src):
    result = {}
    for key, rows, cols, content in re.findall(
            r'(?m)^(\w+): !!opencv-matrix\s+rows: (\d+)\s+cols: (\d+)\s+dt: \w+\s+data: \[([^\]]+)\]', src):
        vals = [float(x) for x in content.split(',')]
        r,c = int(rows), int(cols)
        assert len(vals)==r*c and all(map(math.isfinite,vals))
        result[key] = vals[0] if r*c == 1 else [vals[i:i+c] for i in range(0,len(vals),c)]
    return result


cams = {}
base = 'autostart/camerarosnode/cameraRosNode/'
for host in hosts[1:]:
    for row in text(host,base+'patch').splitlines():
        device,cam = row.split()
        settings = base+'src/unitree_camera/config/stereo_camera_config'+('1' if device=='1' else '')+'.yaml'
        calibration = 'autostart/imageai/mLComSystemFrame/config/cam'+cam+'_calibFile.yaml'
        values = matrices(text(host,calibration))
        config = matrices(text(host,settings))
        assert values['PositonNumber']==int(cam) and config['DeviceNode']==int(device)
        source = text(host, base+"src/unitree_camera/src/point_cloud_node.cc")
        block = source.split("case "+cam+":{")[-1].split("}break;")[0]
        t = re.search(r"translationCamToBody = .*?<< ([^;]+)", block).group(1).rstrip(')')
        translation = [float(v) for v in t.split(',')]
        rotation = re.search(r"rotationCamToBody = ([^;]+)",block).group(1)
        length = math.sqrt(sum(x[0]**2 for x in values['Translation']))
        cams[cam] = dict(host=host, device='/dev/video'+device, calibration=values,
                         settings=config, translation_norm=length,
                         translation_to_body_m=translation, rotation_expression=rotation)
        print(cam,host,device,round(length,3))
assert set(cams)==set('12345')
(root/'cameras.json').write_text(json.dumps(cams,indent=2,sort_keys=True))
print('Verified',len(objects),'unique files and',sum(map(len,manifests.values())),'paths')
