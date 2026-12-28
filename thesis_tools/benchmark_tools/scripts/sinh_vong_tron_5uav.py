#!/usr/bin/env python3
"""[Luan van - M7 28/12] Sinh ban do OUT5 cho kich ban DOI DAU 5 UAV (kich_ban_doi_dau_5uav.launch).

5 UAV dat deu tren vong tron ban kinh 7 m (cach nhau 72 do), moi UAV bay toi diem doi xung qua tam, nhu kich ban 3 UAV.
Tren ban do OUT (seed 20260908) khong co vong tron nao de ca 5 duong thang cung thoang (tot nhat cach cot 0,2 m), nen
ban do OUT5 = ban do OUT BO nhung cum cot / vanh cach duong thang < 0,84 m hoac cach diem dau / cuoi < 1,24 m
(hai nguong cua kich ban 3 UAV). Phan con lai cua rung giu nguyen.

Dung: python3 sinh_vong_tron_5uav.py <ban_do_out.npy (N x 3, tu /map_generator/global_cloud)> [ra.pcd]
"""
import os, sys
import numpy as np
from scipy.ndimage import label
from scipy.spatial import cKDTree

TAM, R, GOC, N, D_DUONG, D_DAU = np.array([-0.6, -0.2]), 7.0, 9.0, 5, 0.84, 1.24
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../..'))
RA = sys.argv[2] if len(sys.argv) > 2 else os.path.join(REPO, 'uav_simulator/map_generator/maps/OUT5.pcd')
P = np.load(sys.argv[1])[:, :3]
a = np.radians(GOC) + 2 * np.pi * np.arange(N) / N
D = np.stack([np.cos(a), np.sin(a)], 1)
S, G = np.round(TAM + R * D, 2), np.round(TAM - R * D, 2)
ij = np.floor((P[:, :2] + [22, 12]) / 0.1).astype(int)
O = np.zeros((450, 250), bool); O[ij[:, 0], ij[:, 1]] = True
L, nc = label(O, np.ones((3, 3))); nhan = L[ij[:, 0], ij[:, 1]]
duong = np.concatenate([s + (g - s) * np.linspace(0, 1, 281)[:, None] for s, g in zip(S, G)])
d1 = cKDTree(duong).query(P[:, :2])[0]; d2 = cKDTree(np.vstack([S, G])).query(P[:, :2])[0]
bo = np.unique(nhan[(d1 < D_DUONG) | (d2 < D_DAU)]); Q = P[~np.isin(nhan, bo)]
print('bo %d / %d cum, tam:' % (len(bo), nc), [tuple(np.round(P[nhan == b, :2].mean(0), 2)) for b in bo], '| diem', len(P), '->', len(Q))
K = cKDTree(Q[:, :2]); d = K.query(duong)[0].reshape(N, -1)
print('duong thang cach vat can:', np.round(d.min(1), 2), '| diem dau', np.round(K.query(S)[0], 2), 'cuoi', np.round(K.query(G)[0], 2), '| xa vat can nhat tren duong %.2f m' % d.max())
for i in range(N): print('uav%d: (%.2f; %.2f) -> (%.2f; %.2f), dai %.2f' % (i, *S[i], *G[i], np.linalg.norm(S[i] - G[i])))
with open(RA, 'w') as f:
    f.write('# .PCD v0.7 - OUT5 (sinh_vong_tron_5uav.py)\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n')
    f.write('WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA ascii\n' % (len(Q), len(Q))); np.savetxt(f, Q, fmt='%.3f')
print('da ghi', RA, '%.1f MB' % (os.path.getsize(RA) / 1e6))
