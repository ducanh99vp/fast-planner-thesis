#!/usr/bin/env python3
"""[Luan van - M7b 07/12] Sinh ban do KHE HEP cho kich ban doi hinh 3 UAV (thoang -> hep -> thoang).

Bai trong 40 x 20 m (cung kich thuoc ban do OUT), MOT buc tuong chan ngang o giua (x trong [-L/2, L/2]),
chi chua mot khe rong W o y = 0. Tuong DAC (lap day tung o 0,1 m, nhu cot random_forest) de ESDF ben trong
tuong dung, cao H. Tuong dung cach bien ban do theo y 0,3 m: bien sdf_map loai diem nam tren bien
(xem ghi chu M3 "map_size lon hon phong"), va 0,3 m nho hon be rong UAV sau khi phinh (0,2 m) nen
khong co duong vong qua mep ban do. Khong co san, tran (giong OUT: san ao virtual_floor).

Dung: python3 sinh_khe_hep.py [W=1.6] [L=3.0] [H=3.5] [ra=<repo>/uav_simulator/map_generator/maps/KHE<W*10>.pcd]
"""
import sys, os
import numpy as np

W = float(sys.argv[1]) if len(sys.argv) > 1 else 1.6     # be rong khe (m)
L = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0     # do dai khe theo huong bay x (m)
H = float(sys.argv[3]) if len(sys.argv) > 3 else 3.5     # chieu cao tuong (m), duoi bien z cua sdf_map
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../..'))
RA = sys.argv[4] if len(sys.argv) > 4 else os.path.join(REPO, 'uav_simulator/map_generator/maps/KHE%d.pcd' % round(W * 10))
RES, Y_BIEN = 0.1, 10.0 - 0.3

def khoi(x0, x1, y0, y1, z0, z1):
    ax = np.arange(x0, x1 + 1e-6, RES); ay = np.arange(y0, y1 + 1e-6, RES); az = np.arange(z0, z1 + 1e-6, RES)
    g = np.stack(np.meshgrid(ax, ay, az, indexing='ij'), axis=-1).reshape(-1, 3)
    return g

pts = np.vstack([khoi(-L / 2, L / 2, W / 2, Y_BIEN, 0.0, H),       # tuong phia +y
                 khoi(-L / 2, L / 2, -Y_BIEN, -W / 2, 0.0, H)])    # tuong phia -y
pts = np.round(pts, 4)
assert np.all(np.abs(pts[:, 1]) >= W / 2 - 1e-6), 'co diem lot vao khe'
os.makedirs(os.path.dirname(RA), exist_ok=True)
with open(RA, 'w') as f:
    f.write('# .PCD v0.7 - KHE HEP W=%.2f L=%.2f H=%.2f (sinh_khe_hep.py)\n' % (W, L, H))
    f.write('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n')
    f.write('WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA ascii\n' % (len(pts), len(pts)))
    np.savetxt(f, pts, fmt='%.3f')
print('da ghi %s: %d diem, khe y trong (%.2f; %.2f), tuong x trong [%.2f; %.2f], cao %.2f m'
      % (RA, len(pts), -W / 2, W / 2, -L / 2, L / 2, H))
