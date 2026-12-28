# Evaluation Summary

| voxel_size (m) | Matched Poses | ATE RMSE (m) | ATE Mean (m) | ATE Max (m) | RPE 10 m RMSE (m) | RPE 10 m (%) | KITTI RPE 1-100 m (%) | Runtime (s) |
|---|---|---|---|---|---|---|---|---|
| 0.5 | 3966 | 0.1848 | 0.1727 | 0.4093 | 0.1437 | 1.44% | 2.57% | 193.17 |
| 1.0 | 3966 | 0.1850 | 0.1712 | 0.5431 | 0.1710 | 1.71% | 3.29% | 130.22 |
| 2.0 | 3966 | 0.2847 | 0.2366 | 0.8228 | 0.2105 | 2.10% | 3.74% | 38.35 |

Reference from RKO-LIO paper (arXiv:2509.06593v2, Table III, p. 6): ATE `0.23 m`, RPE `1.80 %` (KITTI average over 1, 2, 5, 10, 20, 50, 100 m).
