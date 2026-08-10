# Third-Party Notices

This repository contains third-party and derived components that are not
covered by the root BSD 3-Clause License.

## AAMED

- Location: `cuadc_vision/include/AAMED/`
- Upstream: https://github.com/Li-Zhaoxi/AAMED
- License: GNU General Public License v2.0

The bundled ellipse detector retains its upstream GPL-2.0 license. A copy is
stored at `cuadc_vision/include/AAMED/LICENSE`.

## Occupancy grid mapping

- Location: `occupancy_grid_map/`
- Upstream lineage: https://github.com/ZJU-FAST-Lab/ego-planner
- License: GNU General Public License v3.0

The occupancy mapping implementation follows the EGO-Planner / Fast-Planner
mapping lineage and is distributed under GPL-3.0. A copy is stored at
`occupancy_grid_map/LICENSE`.

## GCOPTER BandedSystem

- Location: `cuadc/include/cuadc/bandedsystem.hpp`
- Upstream: https://github.com/ZJU-FAST-Lab/GCOPTER
- License: MIT

The banded linear system utility used by the polynomial trajectory code is
derived from GCOPTER. Its MIT license is stored at
`cuadc/include/cuadc/GCOPTER-LICENSE`.

## External GNSS driver

The original workspace contained a `qfrtk_t3` receiver driver without a
verifiable open-source license. It is intentionally excluded from this public
repository. The remaining system consumes standard ROS GNSS messages and can
be connected to a separately licensed driver through topic remapping.
