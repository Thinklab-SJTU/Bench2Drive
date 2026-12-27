**Bench2Drive Benchmark**

The [updated validation set](../leaderboard/data/bench2drive_0.0.4_val.xml) contains 220 routes, with 5 routes for each of the 44 scenario types. All six models used Traffic Manager seed 0.

| Method | Driving Score | Success Rate | Efficiency | Comfort | Overtaking | Merging | Emergency_Brake | Give_Way | Traffic_Signs | Mean |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PDM-Lite | **93.19** | **85.45** | 241.69 | 27.16 | **95.56** | **76.25** | **96.67** | **60.00** | **91.58** | **84.01** |
| SimLingo | 85.98 | 68.64 | **244.04** | 31.62 | 64.44 | 58.75 | 83.33 | 50.00 | 88.42 | 68.99 |
| TCP | 56.09 | 30.00 | 90.02 | 22.40 | 20.00 | 16.88 | 56.67 | 40.00 | 63.16 | 39.34 |
| UniAD | 39.82 | 17.73 | 128.73 | 57.65 | 15.56 | 10.39 | 31.67 | 30.00 | 20.00 | 21.52 |
| VAD | 39.28 | 14.55 | 170.15 | **62.54** | 11.11 | 10.26 | 23.33 | 30.00 | 15.79 | 18.10 |
| ADMLP | 46.43 | 5.91 | 66.93 | 16.01 | 0.00 | 4.00 | 6.67 | 0.00 | 60.00 | 14.13 |

**Bold** marks the best score in each column. Success Rate, Comfort, and the five driving ability scores are percentages. Mean is the arithmetic mean of the five unrounded ability scores.

We recalculated the scores from saved route results and frame data using the 0.0.4 scripts for [Driving Score and Success Rate](../tools/merge_route_json.py), [Efficiency and Comfort](../tools/efficiency_smoothness_benchmark.py), and [driving abilities](../tools/ability_benchmark.py).

**Bench2Drive Data Collection**

1. We released a new training set collected by Think2Drive, containing 44 scenarios * 25 routes = 1100 routes. Please visit https://huggingface.co/datasets/rethinklab/Bench2Drive-V0.0.4 for more details. In the new dataset:
2. Depth is no longer stored as `.png` files, but as `.npz` files to avoid precision loss.
   The dataset is available at https://huggingface.co/datasets/rethinklab/Bench2Drive-V0.0.4-depth
   Related issue: https://github.com/Thinklab-SJTU/Bench2Drive/issues/21
3. We introduced a new modality: **3D occupancy (3D occ)**.
4. We fixed the bug in the Radar sensor position.
5. We fixed the skeleton collection bug.
   Related issue: https://huggingface.co/datasets/rethinklab/Bench2Drive-Map-V0.0.4
6. When vehicles in the scene disappear due to CARLA scenario or Traffic Manager issues, they will now be annotated.

**Visualizer**

1. We open-sourced a data visualizer under `B2DVisualize`, feel free to try it out.

**Bench2Drive Data Fixes**

1. We fixed duplicated lane points in the Map GT: https://github.com/Thinklab-SJTU/Bench2Drive/issues/149. The updated map is available at https://huggingface.co/datasets/rethinklab/Bench2Drive-Map-V0.0.4

**Bench2Drive Zoo**

1. Reduced memory usage in data preprocessing and loading during training.
   (https://github.com/Thinklab-SJTU/Bench2DriveZoo/issues/92 https://github.com/Thinklab-SJTU/Bench2DriveZoo/issues/28)
2. Fixed `ego_lcf_feat` in VAD.
   (https://github.com/Thinklab-SJTU/Bench2DriveZoo/issues/46)
3. Fixed ego pose calculation during closed-loop inference.
   (https://github.com/Thinklab-SJTU/Bench2DriveZoo/pull/102)
4. Fixed `OccHead` in UniAD.
   (https://github.com/Thinklab-SJTU/Bench2DriveZoo/issues/113)
5. Fixed duplicate `NameMapping` entries in configs.
   (https://github.com/Thinklab-SJTU/Bench2DriveZoo/issues/57)
6. Improved readability of some code.

