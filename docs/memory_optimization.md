# Memory optimization: 3 robots and 2 arms on a 6 GB, CPU-only laptop

## Problem
The overlapped 3-robot run used about 5.06 GB of 5.66 GB RAM and filled
the 2 GB swap. A robot's Nav2 stopped responding during the run.

## What I did
- **CycloneDDS** instead of the default Fast DDS.
- **Slimmer Nav2** per robot: map resolution 0.03 m to 0.09 m, costmaps at
  0.1 m, AMCL limited to 300-800 particles, and route, docking, waypoint
  follower and smoother servers removed.
- **Lighter Gazebo world:** shadows off, non-directional lights removed.
- **Less on screen:** no RViz, MoveIt and Nav2 in the background,
  browsers closed.
- **Tried ogre1** instead of ogre2, then reverted: colours looked wrong,
  and a robot hit a shelf while the lidar was rendered with ogre1.

## Result
A full run (3 deliveries, overlapped, 728 s) used about **2.85 GB**, down
from about 5 GB (roughly 43% less).

## Startup readings along the way
| Setup | RAM used | Swap used | Real-time factor |
|---|---|---|---|
| Fast DDS, ogre2, full Nav2 | 3.7 GB | 794 MB | 0.47 |
| Fast DDS, ogre1, lighter world, browsers closed | 3.3 GB | ~0 | 0.71 |
| CycloneDDS, ogre1 lidar, ogre2 window | 3.1 GB | ~1 MB | 0.62 |

## Limits of these numbers
They are single observations, and several changes overlap, so the saving
of each change on its own was not measured.

## Peak RAM during delivery runs
| Setup | Peak RAM |
|---|---|
| Fast DDS, full Nav2 | ~5.06 GB (2 GB swap full) |
| CycloneDDS, full Nav2 | ~5 GB |
| CycloneDDS, slim Nav2 | ~2.85 GB |

The largest drop came after slimming Nav2.
