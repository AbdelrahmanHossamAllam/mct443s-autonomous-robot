# Results

All driving results here come from the Gazebo simulation. Each folder has one file per run and a `summary.csv`.

| Folder | Robot version | Speed |
|---|---|---|
| `final_camera_values/` | **Final:** one ultrasonic, measured camera position, 0.42 m lanes | 0.80, 0.66 and 0.50 m/s |
| `one_ultrasonic_task1/`, `one_ultrasonic_task2/` | One ultrasonic, first camera position | 0.80 m/s |
| `task1_lane_following/`, `task2_lane_change/` | First version, three ultrasonics | 0.80 m/s |
| `task2_harsh_conditions/` | First version with worse sensors, see its `settings_used.yaml` | 0.80 m/s |

## Columns of `summary.csv`

| Column | Meaning |
|---|---|
| `start_offset_mm`, `start_angle_deg`, `light` | Start conditions of the run |
| `time_s` | From the first movement until the rear axle reaches 10 m |
| `mean_error_mm`, `max_error_mm` | Distance from the lane centre |
| `tape_touches` | A rear wheel overlaps a tape, without the planned crossing of the middle tape |
| `nearest_box_mm` | Smallest distance between the robot and a box |
| `stopped_at_m` | Where the robot stopped |

## Pictures

| Folder | Content |
|---|---|
| `report_figures/` | Robot, track, node graphs and driven paths of the final version |
| `robot_layout/`, `track_worlds/`, `lane_detection/`, `sensors/`, `rviz_view/` | Pictures made during development |
