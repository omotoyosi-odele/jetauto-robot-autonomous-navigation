# LiDAR mapping experiments

I tested GMapping and Cartographer on a JetAuto robot and monitored the occupancy grid in RViz. The six saved grids use 0.025 metres per cell. This is the grid resolution, not a measurement of localization accuracy.

Each PGM contains the occupancy grid. Its matching YAML supplies the image filename, origin, scale and occupancy thresholds. Keep the two files together when loading a map in ROS.

## Reading the maps

Black cells mark obstacles, white cells indicate free space and grey cells show unexplored space. Compare the long wall edges across runs. In zone 04 the corridor has a clear outline, while zone 05 shows additional rays of free space beyond the corridor. The images alone cannot establish whether those rays represent openings or sensor artefacts.

The GMapping launch appears in the original recording. The exported files do not identify the algorithm used for each run, so the gallery labels maps by filename. The comparison is qualitative.

## Saved grids

| Preview | Grid | Metadata |
|---|---|---|
| <img src="../assets/map_01.png" width="260" alt="map_01 occupancy grid"> | [map_01.pgm](map_01.pgm) | [map_01.yaml](map_01.yaml) |
| <img src="../assets/zone_map_01.png" width="260" alt="zone_map_01 occupancy grid"> | [zone_map_01.pgm](zone_map_01.pgm) | [zone_map_01.yaml](zone_map_01.yaml) |
| <img src="../assets/zone_map_02.png" width="260" alt="zone_map_02 occupancy grid"> | [zone_map_02.pgm](zone_map_02.pgm) | [zone_map_02.yaml](zone_map_02.yaml) |
| <img src="../assets/zone_map_03.png" width="260" alt="zone_map_03 occupancy grid"> | [zone_map_03.pgm](zone_map_03.pgm) | [zone_map_03.yaml](zone_map_03.yaml) |
| <img src="../assets/zone_map_04.png" width="260" alt="zone_map_04 occupancy grid"> | [zone_map_04.pgm](zone_map_04.pgm) | [zone_map_04.yaml](zone_map_04.yaml) |
| <img src="../assets/zone_map_05.png" width="260" alt="zone_map_05 occupancy grid"> | [zone_map_05.pgm](zone_map_05.pgm) | [zone_map_05.yaml](zone_map_05.yaml) |
