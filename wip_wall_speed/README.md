Temporary, not for a pull request: scripts to run RKO-LIO on GEODE's Urban_Tunnel bags.
Written for a scratch folder: adjust the paths. `build_all.sh` needs the headers of Eigen, Sophus,
robin-map and nlohmann-json in `inc`, and the `rko_lio/` folder of the version to test beside it.
`grabg.py <drive id> <folder> 0` streams a bag; `gjobs.py <folder> | P=2 pjobs.sh <folder> 0 400 5` runs
the variants (at most 2 at once, memory); `gscore.py <folder> x_*.tum` scores them against `<folder>/gt.tum`.
