# Running the simulations

**You need** MATLAB R2026a with the products listed in the [README](../README.md#how-matlab-and-simulink-were-used), a C compiler supported by Simulink, and Git. It has been developed and run on Windows 11. The Agentic Toolkit is optional: setup warns and continues without it.

```matlab
setupProject                  % every session: paths and interface dictionary
fetchUnitreeDescriptions      % once: robot meshes, about 250 MB
setupProject                  % once more after the download, to add the meshes
runTests                      % unit, interface, smoke and plant tests, about 50 min
```

The first simulation compiles the models and takes several extra minutes. On our 8-core laptop a 10 s flight takes about 3 minutes. The mission up to the end of the descent takes almost half an hour, and longer with table tennis.

| To see | Run | Then |
|---|---|---|
| Full mission on estimated state | `missionRun(0, 'StateSource', 'EKF')` | `replayRun('mission')` |
| Climb with the cup, randomised seed 3 | `stairCupRun('up', 3)` | `replayRun('S17_up')` |
| Backward descent with the cup | `stairCupRun('downback', 3)` | `replayRun('S17_downback')` |
| The same climb on estimated state | `stairCupRun('up', 3, 'StateSource', 'EKF')` | `plotRun('S17_up')` |
| Keep-up | `keepUpRun(20)` | `plotRun('keepup')` |
| Returning ten launched balls | `returnRun(10, 'Seed', 1, 'StateSource', 'EKF')` | `replayRun('returns')` |

Each run is saved in `results/runs`. `replayRun` makes a 3-D video, `plotRun` plots the signals, and `openRun('list')` lists the saved runs.
