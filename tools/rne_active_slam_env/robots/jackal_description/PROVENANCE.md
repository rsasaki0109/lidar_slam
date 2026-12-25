# Clearpath Jackal model

- Source: `jackal/jackal` (GitHub), branch `noetic-devel`, commit `4ddf9b578bb7abce1115c8dc59d8b7f86aa9268c`.
- Upstream path: `jackal_description`.
- License: BSD-3-Clause, Copyright 2021 Clearpath Robotics Inc.; see `LICENSE`.

The three meshes in `meshes/` are vendored unchanged: `jackal-base.stl`, `jackal-fender.stl`
and `jackal-wheel.stl`.

`jackal_mid360.urdf` is written by hand for this repository, not by xacro. Its links, joints
and visual origins use the values from upstream `urdf/jackal.urdf.xacro`: wheelbase 0.262,
track 0.37559, wheel offset 0.0345, footprint offset -0.0655, chassis height 0.184. Accessories
are left out. It adds a Livox Mid-360 (65 mm, primitives) on a post from Jackal's mid mount. The
post puts the sensor 0.5 m above the floor, the height used by the simulator.
