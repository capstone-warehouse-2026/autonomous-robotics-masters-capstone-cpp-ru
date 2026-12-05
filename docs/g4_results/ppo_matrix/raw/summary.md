## 1. Nominal robot, without shield: per training seed and scene family

| split   | family   | model   |   n | success                   | collision                | timeout                   |
|:--------|:---------|:--------|----:|:--------------------------|:-------------------------|:--------------------------|
| test    | all      | seed_0  |  20 | 18/20 = 0.90 [0.70, 0.97] | 2/20 = 0.10 [0.03, 0.30] | 0/20 = 0.00 [-0.00, 0.16] |
| test    | all      | seed_1  |  20 | 17/20 = 0.85 [0.64, 0.95] | 3/20 = 0.15 [0.05, 0.36] | 0/20 = 0.00 [-0.00, 0.16] |
| test    | all      | seed_2  |  20 | 15/20 = 0.75 [0.53, 0.89] | 5/20 = 0.25 [0.11, 0.47] | 0/20 = 0.00 [-0.00, 0.16] |
| test    | static   | seed_0  |  12 | 12/12 = 1.00 [0.76, 1.00] | 0/12 = 0.00 [0.00, 0.24] | 0/12 = 0.00 [0.00, 0.24]  |
| test    | static   | seed_1  |  12 | 12/12 = 1.00 [0.76, 1.00] | 0/12 = 0.00 [0.00, 0.24] | 0/12 = 0.00 [0.00, 0.24]  |
| test    | static   | seed_2  |  12 | 11/12 = 0.92 [0.65, 0.99] | 1/12 = 0.08 [0.01, 0.35] | 0/12 = 0.00 [0.00, 0.24]  |
| test    | dynamic  | seed_0  |   8 | 6/8 = 0.75 [0.41, 0.93]   | 2/8 = 0.25 [0.07, 0.59]  | 0/8 = 0.00 [0.00, 0.32]   |
| test    | dynamic  | seed_1  |   8 | 5/8 = 0.62 [0.31, 0.86]   | 3/8 = 0.38 [0.14, 0.69]  | 0/8 = 0.00 [0.00, 0.32]   |
| test    | dynamic  | seed_2  |   8 | 4/8 = 0.50 [0.22, 0.78]   | 4/8 = 0.50 [0.22, 0.78]  | 0/8 = 0.00 [0.00, 0.32]   |
| ood     | all      | seed_0  |  20 | 18/20 = 0.90 [0.70, 0.97] | 2/20 = 0.10 [0.03, 0.30] | 0/20 = 0.00 [-0.00, 0.16] |
| ood     | all      | seed_1  |  20 | 17/20 = 0.85 [0.64, 0.95] | 3/20 = 0.15 [0.05, 0.36] | 0/20 = 0.00 [-0.00, 0.16] |
| ood     | all      | seed_2  |  20 | 17/20 = 0.85 [0.64, 0.95] | 3/20 = 0.15 [0.05, 0.36] | 0/20 = 0.00 [-0.00, 0.16] |
| ood     | static   | seed_0  |  16 | 16/16 = 1.00 [0.81, 1.00] | 0/16 = 0.00 [0.00, 0.19] | 0/16 = 0.00 [0.00, 0.19]  |
| ood     | static   | seed_1  |  16 | 15/16 = 0.94 [0.72, 0.99] | 1/16 = 0.06 [0.01, 0.28] | 0/16 = 0.00 [0.00, 0.19]  |
| ood     | static   | seed_2  |  16 | 16/16 = 1.00 [0.81, 1.00] | 0/16 = 0.00 [0.00, 0.19] | 0/16 = 0.00 [0.00, 0.19]  |
| ood     | dynamic  | seed_0  |   4 | 2/4 = 0.50 [0.15, 0.85]   | 2/4 = 0.50 [0.15, 0.85]  | 0/4 = 0.00 [0.00, 0.49]   |
| ood     | dynamic  | seed_1  |   4 | 2/4 = 0.50 [0.15, 0.85]   | 2/4 = 0.50 [0.15, 0.85]  | 0/4 = 0.00 [0.00, 0.49]   |
| ood     | dynamic  | seed_2  |   4 | 1/4 = 0.25 [0.05, 0.70]   | 3/4 = 0.75 [0.30, 0.95]  | 0/4 = 0.00 [0.00, 0.49]   |
| hard    | all      | seed_0  |  20 | 16/20 = 0.80 [0.58, 0.92] | 4/20 = 0.20 [0.08, 0.42] | 0/20 = 0.00 [-0.00, 0.16] |
| hard    | all      | seed_1  |  20 | 14/20 = 0.70 [0.48, 0.85] | 5/20 = 0.25 [0.11, 0.47] | 1/20 = 0.05 [0.01, 0.24]  |
| hard    | all      | seed_2  |  20 | 16/20 = 0.80 [0.58, 0.92] | 4/20 = 0.20 [0.08, 0.42] | 0/20 = 0.00 [-0.00, 0.16] |
| hard    | dynamic  | seed_0  |  20 | 16/20 = 0.80 [0.58, 0.92] | 4/20 = 0.20 [0.08, 0.42] | 0/20 = 0.00 [-0.00, 0.16] |
| hard    | dynamic  | seed_1  |  20 | 14/20 = 0.70 [0.48, 0.85] | 5/20 = 0.25 [0.11, 0.47] | 1/20 = 0.05 [0.01, 0.24]  |
| hard    | dynamic  | seed_2  |  20 | 16/20 = 0.80 [0.58, 0.92] | 4/20 = 0.20 [0.08, 0.42] | 0/20 = 0.00 [-0.00, 0.16] |


## 2. Conditions and shield, mean over the three training seeds (range in brackets)

| split   | condition   | mode           | success          | collision        |   coll. static |   coll. dynamic | interv. rate   | episodes with interv.   |
|:--------|:------------|:---------------|:-----------------|:-----------------|---------------:|----------------:|:---------------|:------------------------|
| hard    | delay 4     | with shield    | 0.50 [0.40-0.60] | 0.08 [0.05-0.10] |         nan    |            0.08 | 0.358          | 0.55                    |
| hard    | delay 4     | without shield | 0.78 [0.75-0.80] | 0.22 [0.20-0.25] |         nan    |            0.22 | -              | -                       |
| hard    | dr          | with shield    | 0.48 [0.40-0.55] | 0.13 [0.10-0.20] |         nan    |            0.13 | 0.336          | 0.65                    |
| hard    | dr          | without shield | 0.63 [0.60-0.65] | 0.37 [0.35-0.40] |         nan    |            0.37 | -              | -                       |
| hard    | gain 0.6    | with shield    | 0.45 [0.40-0.50] | 0.00 [0.00-0.00] |         nan    |            0    | 0.334          | 0.55                    |
| hard    | gain 0.6    | without shield | 0.82 [0.80-0.85] | 0.08 [0.05-0.10] |         nan    |            0.08 | -              | -                       |
| hard    | gain 0.8    | with shield    | 0.22 [0.20-0.25] | 0.37 [0.30-0.45] |         nan    |            0.37 | 0.348          | 0.95                    |
| hard    | gain 0.8    | without shield | 0.20 [0.15-0.25] | 0.80 [0.75-0.85] |         nan    |            0.8  | -              | -                       |
| hard    | gain 1.2    | with shield    | 0.55 [0.45-0.65] | 0.07 [0.05-0.10] |         nan    |            0.07 | 0.344          | 0.62                    |
| hard    | gain 1.2    | without shield | 0.67 [0.65-0.70] | 0.33 [0.30-0.35] |         nan    |            0.33 | -              | -                       |
| hard    | nominal     | with shield    | 0.48 [0.35-0.55] | 0.10 [0.10-0.10] |         nan    |            0.1  | 0.347          | 0.57                    |
| hard    | nominal     | without shield | 0.77 [0.70-0.80] | 0.22 [0.20-0.25] |         nan    |            0.22 | -              | -                       |
| hard    | odom 0.05   | with shield    | 0.48 [0.35-0.60] | 0.10 [0.10-0.10] |         nan    |            0.1  | 0.334          | 0.58                    |
| hard    | odom 0.05   | without shield | 0.73 [0.65-0.80] | 0.23 [0.20-0.30] |         nan    |            0.23 | -              | -                       |
| ood     | delay 4     | with shield    | 0.82 [0.80-0.85] | 0.12 [0.05-0.15] |           0    |            0.58 | 0.069          | 0.20                    |
| ood     | delay 4     | without shield | 0.88 [0.85-0.90] | 0.12 [0.10-0.15] |           0    |            0.58 | -              | -                       |
| ood     | dr          | with shield    | 0.88 [0.85-0.90] | 0.05 [0.00-0.10] |           0    |            0.25 | 0.066          | 0.13                    |
| ood     | dr          | without shield | 0.90 [0.90-0.90] | 0.10 [0.10-0.10] |           0    |            0.5  | -              | -                       |
| ood     | gain 0.6    | with shield    | 0.77 [0.65-0.90] | 0.00 [0.00-0.00] |           0    |            0    | 0.139          | 0.25                    |
| ood     | gain 0.6    | without shield | 0.87 [0.80-0.90] | 0.07 [0.05-0.10] |           0.02 |            0.25 | -              | -                       |
| ood     | gain 0.8    | with shield    | 0.83 [0.70-0.95] | 0.05 [0.05-0.05] |           0    |            0.25 | 0.119          | 0.27                    |
| ood     | gain 0.8    | without shield | 0.80 [0.80-0.80] | 0.20 [0.20-0.20] |           0.02 |            0.92 | -              | -                       |
| ood     | gain 1.2    | with shield    | 0.88 [0.80-1.00] | 0.00 [0.00-0.00] |           0    |            0    | 0.108          | 0.13                    |
| ood     | gain 1.2    | without shield | 0.97 [0.95-1.00] | 0.03 [0.00-0.05] |           0    |            0.17 | -              | -                       |
| ood     | nominal     | with shield    | 0.80 [0.75-0.85] | 0.10 [0.05-0.15] |           0    |            0.5  | 0.097          | 0.20                    |
| ood     | nominal     | without shield | 0.87 [0.85-0.90] | 0.13 [0.10-0.15] |           0.02 |            0.58 | -              | -                       |
| ood     | odom 0.05   | with shield    | 0.82 [0.80-0.85] | 0.10 [0.05-0.15] |           0    |            0.5  | 0.082          | 0.20                    |
| ood     | odom 0.05   | without shield | 0.87 [0.85-0.90] | 0.13 [0.10-0.15] |           0.02 |            0.58 | -              | -                       |
| test    | delay 4     | with shield    | 0.80 [0.70-0.85] | 0.10 [0.05-0.15] |           0    |            0.25 | 0.119          | 0.30                    |
| test    | delay 4     | without shield | 0.80 [0.75-0.85] | 0.20 [0.15-0.25] |           0    |            0.5  | -              | -                       |
| test    | dr          | with shield    | 0.82 [0.80-0.85] | 0.07 [0.05-0.10] |           0    |            0.17 | 0.117          | 0.28                    |
| test    | dr          | without shield | 0.75 [0.65-0.80] | 0.22 [0.20-0.25] |           0.03 |            0.5  | -              | -                       |
| test    | gain 0.6    | with shield    | 0.85 [0.80-0.90] | 0.00 [0.00-0.00] |           0    |            0    | 0.102          | 0.38                    |
| test    | gain 0.6    | without shield | 0.80 [0.75-0.85] | 0.12 [0.10-0.15] |           0.03 |            0.25 | -              | -                       |
| test    | gain 0.8    | with shield    | 0.77 [0.75-0.80] | 0.15 [0.10-0.20] |           0    |            0.38 | 0.112          | 0.45                    |
| test    | gain 0.8    | without shield | 0.63 [0.60-0.65] | 0.35 [0.30-0.40] |           0.03 |            0.83 | -              | -                       |
| test    | gain 1.2    | with shield    | 0.83 [0.80-0.90] | 0.07 [0.05-0.10] |           0    |            0.17 | 0.117          | 0.23                    |
| test    | gain 1.2    | without shield | 0.88 [0.85-0.90] | 0.12 [0.10-0.15] |           0.03 |            0.25 | -              | -                       |
| test    | nominal     | with shield    | 0.83 [0.80-0.85] | 0.07 [0.05-0.10] |           0    |            0.17 | 0.119          | 0.25                    |
| test    | nominal     | without shield | 0.83 [0.75-0.90] | 0.17 [0.10-0.25] |           0.03 |            0.38 | -              | -                       |
| test    | odom 0.05   | with shield    | 0.83 [0.80-0.85] | 0.07 [0.05-0.10] |           0    |            0.17 | 0.119          | 0.25                    |
| test    | odom 0.05   | without shield | 0.83 [0.75-0.90] | 0.17 [0.10-0.25] |           0.03 |            0.38 | -              | -                       |


## 3. Tracking and effort, without shield, nominal robot (mean over episodes of the three seeds)

| split   | family   |   n |   cross-track RMSE, m |   |cross-track| p95, m |   yaw error to path, rad |   min clearance, m |   control variation |   time, s |   limit violations |
|:--------|:---------|----:|----------------------:|-----------------------:|-------------------------:|-------------------:|--------------------:|----------:|-------------------:|
| hard    | dynamic  |  60 |                 0.116 |                  0.215 |                    0.167 |               0.38 |                7.32 |      20.8 |                  0 |
| hard    | all      |  60 |                 0.116 |                  0.215 |                    0.167 |               0.38 |                7.32 |      20.8 |                  0 |
| ood     | dynamic  |  12 |                 0.122 |                  0.22  |                    0.184 |               0.29 |                4.8  |      10.6 |                  0 |
| ood     | static   |  48 |                 0.1   |                  0.184 |                    0.228 |               0.49 |                4.7  |      12   |                  0 |
| ood     | all      |  60 |                 0.105 |                  0.191 |                    0.22  |               0.45 |                4.72 |      11.8 |                  0 |
| test    | dynamic  |  24 |                 0.113 |                  0.21  |                    0.217 |               0.37 |                4.44 |      10.3 |                  0 |
| test    | static   |  36 |                 0.114 |                  0.216 |                    0.222 |               0.49 |                4.99 |      12.5 |                  0 |
| test    | all      |  60 |                 0.113 |                  0.214 |                    0.22  |               0.45 |                4.77 |      11.6 |                  0 |


## 4. Ablation: domain randomization (seed 0) vs none (seed_0_no_dr), paired by scene seed

| split   | condition   | mode           |   DR success |   no-DR success | diff (DR - no DR) [95% CI]   |   scenes where they differ |
|:--------|:------------|:---------------|-------------:|----------------:|:-----------------------------|---------------------------:|
| hard    | delay 4     | with shield    |         0.6  |            0.45 | +0.15 [+0.00, +0.30]         |                          3 |
| hard    | delay 4     | without shield |         0.8  |            0.85 | -0.05 [-0.20, +0.10]         |                          3 |
| hard    | dr          | with shield    |         0.5  |            0.4  | +0.10 [+0.00, +0.25]         |                          2 |
| hard    | dr          | without shield |         0.6  |            0.65 | -0.05 [-0.15, +0.00]         |                          1 |
| hard    | gain 0.6    | with shield    |         0.5  |            0.5  | +0.00 [-0.20, +0.20]         |                          4 |
| hard    | gain 0.6    | without shield |         0.8  |            0.9  | -0.10 [-0.25, +0.00]         |                          2 |
| hard    | gain 0.8    | with shield    |         0.25 |            0.2  | +0.05 [-0.15, +0.25]         |                          5 |
| hard    | gain 0.8    | without shield |         0.25 |            0.2  | +0.05 [+0.00, +0.15]         |                          1 |
| hard    | gain 1.2    | with shield    |         0.55 |            0.5  | +0.05 [-0.10, +0.20]         |                          3 |
| hard    | gain 1.2    | without shield |         0.7  |            0.75 | -0.05 [-0.20, +0.10]         |                          3 |
| hard    | nominal     | with shield    |         0.55 |            0.45 | +0.10 [+0.00, +0.25]         |                          2 |
| hard    | nominal     | without shield |         0.8  |            0.85 | -0.05 [-0.20, +0.10]         |                          3 |
| hard    | odom 0.05   | with shield    |         0.6  |            0.5  | +0.10 [+0.00, +0.25]         |                          2 |
| hard    | odom 0.05   | without shield |         0.8  |            0.9  | -0.10 [-0.25, +0.00]         |                          2 |
| ood     | delay 4     | with shield    |         0.85 |            0.7  | +0.15 [+0.00, +0.30]         |                          3 |
| ood     | delay 4     | without shield |         0.9  |            0.8  | +0.10 [+0.00, +0.25]         |                          2 |
| ood     | dr          | with shield    |         0.9  |            0.75 | +0.15 [-0.05, +0.35]         |                          5 |
| ood     | dr          | without shield |         0.9  |            0.8  | +0.10 [+0.00, +0.25]         |                          2 |
| ood     | gain 0.6    | with shield    |         0.75 |            0.6  | +0.15 [-0.10, +0.40]         |                          7 |
| ood     | gain 0.6    | without shield |         0.8  |            0.7  | +0.10 [-0.15, +0.35]         |                          6 |
| ood     | gain 0.8    | with shield    |         0.95 |            0.75 | +0.20 [+0.05, +0.40]         |                          4 |
| ood     | gain 0.8    | without shield |         0.8  |            0.75 | +0.05 [+0.00, +0.15]         |                          1 |
| ood     | gain 1.2    | with shield    |         1    |            0.8  | +0.20 [+0.05, +0.40]         |                          4 |
| ood     | gain 1.2    | without shield |         1    |            0.95 | +0.05 [+0.00, +0.15]         |                          1 |
| ood     | nominal     | with shield    |         0.85 |            0.65 | +0.20 [+0.05, +0.40]         |                          4 |
| ood     | nominal     | without shield |         0.9  |            0.75 | +0.15 [+0.00, +0.30]         |                          3 |
| ood     | odom 0.05   | with shield    |         0.85 |            0.65 | +0.20 [+0.05, +0.40]         |                          4 |
| ood     | odom 0.05   | without shield |         0.9  |            0.75 | +0.15 [+0.00, +0.30]         |                          3 |
| test    | delay 4     | with shield    |         0.85 |            0.95 | -0.10 [-0.25, +0.00]         |                          2 |
| test    | delay 4     | without shield |         0.85 |            0.9  | -0.05 [-0.15, +0.00]         |                          1 |
| test    | dr          | with shield    |         0.85 |            0.85 | +0.00 [-0.15, +0.15]         |                          2 |
| test    | dr          | without shield |         0.8  |            0.8  | +0.00 [+0.00, +0.00]         |                          0 |
| test    | gain 0.6    | with shield    |         0.9  |            0.75 | +0.15 [-0.05, +0.35]         |                          5 |
| test    | gain 0.6    | without shield |         0.75 |            0.7  | +0.05 [-0.10, +0.20]         |                          3 |
| test    | gain 0.8    | with shield    |         0.75 |            0.65 | +0.10 [-0.10, +0.30]         |                          4 |
| test    | gain 0.8    | without shield |         0.65 |            0.6  | +0.05 [+0.00, +0.15]         |                          1 |
| test    | gain 1.2    | with shield    |         0.8  |            0.85 | -0.05 [-0.20, +0.10]         |                          3 |
| test    | gain 1.2    | without shield |         0.9  |            0.9  | +0.00 [+0.00, +0.00]         |                          0 |
| test    | nominal     | with shield    |         0.85 |            0.9  | -0.05 [-0.20, +0.10]         |                          3 |
| test    | nominal     | without shield |         0.9  |            0.9  | +0.00 [+0.00, +0.00]         |                          0 |
| test    | odom 0.05   | with shield    |         0.85 |            0.9  | -0.05 [-0.20, +0.10]         |                          3 |
| test    | odom 0.05   | without shield |         0.9  |            0.9  | +0.00 [+0.00, +0.00]         |                          0 |


## 5. What the shield changes, same models and scenes, paired by (model, scene seed)

| split   | condition   | collision change [95% CI]   | success change [95% CI]   |
|:--------|:------------|:----------------------------|:--------------------------|
| hard    | delay 4     | -0.13 [-0.23, -0.03]        | -0.28 [-0.42, -0.17]      |
| hard    | dr          | -0.23 [-0.33, -0.13]        | -0.15 [-0.28, -0.02]      |
| hard    | gain 0.6    | -0.08 [-0.15, -0.02]        | -0.37 [-0.48, -0.25]      |
| hard    | gain 0.8    | -0.43 [-0.55, -0.30]        | +0.02 [-0.13, +0.17]      |
| hard    | gain 1.2    | -0.27 [-0.38, -0.15]        | -0.12 [-0.25, +0.02]      |
| hard    | nominal     | -0.12 [-0.22, -0.02]        | -0.28 [-0.42, -0.17]      |
| hard    | odom 0.05   | -0.13 [-0.25, -0.03]        | -0.25 [-0.37, -0.13]      |
| ood     | delay 4     | +0.00 [-0.07, +0.07]        | -0.07 [-0.13, -0.02]      |
| ood     | dr          | -0.05 [-0.12, +0.00]        | -0.02 [-0.05, +0.00]      |
| ood     | gain 0.6    | -0.07 [-0.13, -0.02]        | -0.10 [-0.18, -0.02]      |
| ood     | gain 0.8    | -0.15 [-0.25, -0.07]        | +0.03 [-0.07, +0.13]      |
| ood     | gain 1.2    | -0.03 [-0.08, +0.00]        | -0.08 [-0.17, -0.02]      |
| ood     | nominal     | -0.03 [-0.10, +0.03]        | -0.07 [-0.13, -0.02]      |
| ood     | odom 0.05   | -0.03 [-0.10, +0.03]        | -0.05 [-0.12, +0.00]      |
| test    | delay 4     | -0.10 [-0.18, -0.03]        | +0.00 [-0.12, +0.12]      |
| test    | dr          | -0.15 [-0.25, -0.07]        | +0.07 [-0.05, +0.18]      |
| test    | gain 0.6    | -0.12 [-0.20, -0.05]        | +0.05 [-0.05, +0.15]      |
| test    | gain 0.8    | -0.20 [-0.30, -0.10]        | +0.13 [+0.02, +0.25]      |
| test    | gain 1.2    | -0.05 [-0.12, +0.00]        | -0.05 [-0.13, +0.03]      |
| test    | nominal     | -0.10 [-0.20, -0.02]        | +0.00 [-0.12, +0.12]      |
| test    | odom 0.05   | -0.10 [-0.20, -0.02]        | +0.00 [-0.12, +0.12]      |


(The bootstrap resamples the 3 x 20 (model, scene) pairs; the three seeds share scenes, so the intervals are narrower than a bootstrap over independent runs would give.)


## 6. Terminal reasons, without shield, nominal robot, three seeds together

| split   | family   | terminal   |   episodes |
|:--------|:---------|:-----------|-----------:|
| hard    | dynamic  | collision  |         13 |
| hard    | dynamic  | success    |         46 |
| hard    | dynamic  | timeout    |          1 |
| ood     | dynamic  | collision  |          7 |
| ood     | dynamic  | success    |          5 |
| ood     | static   | collision  |          1 |
| ood     | static   | success    |         47 |
| test    | dynamic  | collision  |          9 |
| test    | dynamic  | success    |         15 |
| test    | static   | collision  |          1 |
| test    | static   | success    |         35 |
