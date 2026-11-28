"""Validate timestamps, columns and PNGs in an exported EuRoC-style sequence."""
import argparse,csv,json,math,struct
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__);p.add_argument('sequence',type=Path);args=p.parse_args()
r=args.sequence
m=json.loads((r/'manifest.json').read_text())
if m['status']!='complete':raise ValueError('Sequence is incomplete: '+m['status'])
def rows(file):
 with file.open(newline='',encoding='utf-8') as f:return list(csv.reader(f))[1:]
im=rows(r/'mav0/imu0/data.csv');gt=rows(r/'mav0/state_groundtruth_estimate0/data.csv')
assert len(im)==len(gt)==m['imu_samples']
ts=[int(x[0]) for x in im]
config=json.loads((r/'capture_config_used.json').read_text());step=1000000000//config['imu']['rate_hz']
assert all(b-a==step for a,b in zip(ts,ts[1:])), 'IMU timestamp spacing'
assert [int(x[0]) for x in gt]==ts
assert all(len(x)==7 and all(math.isfinite(float(v)) for v in x[1:]) for x in im)
assert all(len(x)==17 and all(math.isfinite(float(v)) for v in x[1:]) for x in gt)
assert all(abs(sum(float(v)**2 for v in x[4:8])-1)<1e-6 for x in gt)
expected=ts[::config['imu']['rate_hz']//config['camera']['rate_hz']]
for i in range(m['camera_count']):
 data=rows(r/f'mav0/cam{i}/data.csv');assert [int(x[0]) for x in data]==expected
 assert len(data)==m['camera_frames_expected_per_camera']
 assert len(list((r/f'mav0/cam{i}/data').glob('*.png')))==len(data)
 for timestamp,name in data:
  assert name==timestamp+'.png'
  with (r/f'mav0/cam{i}/data'/name).open('rb') as f:b=f.read(26)
  assert b[:8]==b'\x89PNG\r\n\x1a\n'
  assert list(struct.unpack('>II',b[16:24]))==config['camera']['resolution_wh']
  assert b[24]==8 and b[25]==0,'Images must be 8-bit grayscale PNG'
 for file in [r/f'mav0/cam{i}/sensor.yaml',r/'mav0/imu0/sensor.yaml']:assert file.is_file()
assert all(x['render_camera_position_error_m']<1e-4 for x in m['render_pose_checks'])
assert all(x['render_camera_rotation_matrix_error']<1e-4 for x in m['render_pose_checks'])
print('PASS:',len(expected),'frames per camera;',m['camera_count'],'cameras;',len(im),'IMU/GT rows; exact integer timestamp spacing and grayscale PNGs.')

