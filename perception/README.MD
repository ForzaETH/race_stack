# Opponent perception and detection

The perception package handles detection of static and dynamic obstacles (opponent cars). Detection and tracking are split, with the ROS and logic components split. The detected obstacles and opponents are then used by the local overtaking planners to avoid collisions and perform overtakes.

Perception is tuned to minimize false positives even at the cost of a few percentage points of detection rate (mostly for static obstacles); this is critical as a falsely detected obstacle causes the car to avoid something that is not there.

When available, we use the experimental `rclpy` `EventExecutor` as this executor significantly reduces CPU usage when the callback rates are high, and the work per callback not so much. This is particularly relevent for the tracker. 

```mermaid
flowchart LR
    scan["/scan"] --> D
    tb["/trackbounds"] --> D
    wp["/global_waypoints"] --> D
    wp --> T
    odom["/car_state/frenet/odom"] --> T

    subgraph D["obstacle_detection (per scan)"]
        direction TB
        d1["valid beams + beam times"] --> d2["adaptive segmentation"] --> d3["per-beam projection to map"]
        d3 --> d4["track filter"] --> d5["grouping"] --> d6["heading fit"] --> d7["seen outline"]
    end

    D -- "/perception/detections" --> T

    subgraph T["opponent_tracking (per detection message)"]
        direction TB
        t1["association + Kalman filter on the rear"] --> t2["unknown / static / moving"]
        t2 --> t3["car: centre + size from the rules<br/>static object: learned footprint"]
    end

    T -- "/perception/obstacles" --> P["planners"]
```


## Detection

The detection reads the trackbounds (`/trackbounds`), the global waypoints (`/global_waypoints`) and the LiDAR scan (`/scan`) and outputs perceived obstacles (`/perception/detections`). Importantly, the quality of service for the `/scan` topic must only keep the latest scan; always react to the latest scan and do not work through a backlog, especially if the CPU is under heavy load. 

The detection pipeline can be broken down into a few concrete steps:

1. First, the invalid LiDAR beams (`NaN`, `inf`, or outside [`range_min`, `range_max`]) are filtered out. Then every **individual** beam is timestamped from the timestamp of the first beam (`t0`) of the `LaserScan` message (`t0 + idx * time_inc`). Individual time stamps are important, as the car can move or turn significantly between when the first beam is measured and the last. 
![Per-beam timing](misc/per_beam_timing.png)

2. Then, the scan is broken up into segments wherever the jump between two neighbouring points is larger than a threshold. This threshold is adaptive: as the beams fan out, neighbouring points are farther apart the farther away the surface is and the more it is seen at a grazing angle. For every pair of neighbouring beams, the threshold is set to be the largest gap two points could have on a surface seen at the flattest acceptable angle (`lambda_deg`), plus a margin for the range noise (`sigma`). See _Line extraction in 2D range images for mobile robotics_ (Borges & Aldon).
3. Next the beams are projected from the laser frame to the map frame, using their respective timestamps from step 1. 

4. A segment is kept only if **all** of its points are inside the track and their distance to the wall is above a threshold (`m0 + k_range * range`). This is deliberately strict, in order to minimize false positives. 

5. Segments are then grouped, if the smallest distance between their points is below `max_gap`. A bounding box is then computed for each group, and groups with too few points or groups that are much too large (likely walls) are dropped.  

6. For plausible groups, a heading is fitted around the angle of the raceline at the location of the obstacle. This is done by trying different candidate headings (within $\pm$ `heading_search_deg`). For each candidate heading, we rotate the points into the axes defined by the heading and fit the smallest box around the points. Then we compute the distance of each point to the closest edge of the box. Then we score the fit, weighing points closer to the edges higher. When the heading is correct, the points lie on the edges of the box (the L shape). When only one edge is visible (poorly determined heading) we prioritise the heading closest to the raceline. See _Efficient L-shape fitting for vehicle detection using laser scanners_ (Zhang et al., 2017).

7. Finally, we fit an outline on the observed obstacle, i.e. asking ourselves which of the obstacle's edges we actually saw (rear, side, front). Which face we see depends on where the ego LiDAR is relative to the obstacle. Detection only reports what it actually saw and makes no assumption about the obstacle's size; determining the size of a potential opponent car is left to tracking.
![Track filter (step 4) and seen outline (step 7)](misc/detection_steps.png)

8. Lastly the observed edges are published to `/perception/detections` (in Frenet frame), stamped with the time of the scan. Each `Detection` holds the observed edges (`s_rear`, `s_front`, `d_left`, `d_right`, `NaN` if not seen), the fitted heading, and the bounding box of all its points. 


## Tracking

Tracking follows each object over time, such that each partial scan of an object becomes a stable object with position (and speed, if it's an opponent car). One Kalman filter is created per object in Frenet coordinates. The rear centre of the obstacle is tracked, not the centre; this is because the rear is the most visible while following, and we do not know the opponent's car length in advance. 

The tracking takes as input the detections (`/perception/detections`), the global waypoints (`/global_waypoints`) and the ego car position (`/car_state/frenet/odom`), and outputs the perceived obstacles (`/perception/obstacles`). The pipeline can be explained as follows:

1. Every track is moved forward to the time of the new scan, assuming it keeps its current speed (constant velocity). Tracks without a detection in this scan are only predicted. Tracks never seen moving stay in place instead, unless they are ahead of us: when we pass a static object we see different sides of it, which looks like motion, but a young track ahead may be a car that has not been classified as moving yet.

2. Each detection is used as a measurement of the rear centre, as this is what is tracked. Along the track, the rear face is used directly if it was seen; otherwise uncertainty is high and only a rough guess is possible. The filter then only moves a little along the track. Across the track, the middle of the left and right edge is used if both are seen; if only one is seen, we go half the learned face width inward from it. Each track learns its face width from the scans where both the right and left edges are seen. This way the object gives a consistent rear centre, no matter which of its faces happen to be visible. 

3. Detections are matched to tracks if they are close enough to a track's prediction. On top of that, a detection must be physically near the prediction (`gate_max_ds`, `gate_max_dd`): a car can't jump, and a track that has not been detected for a while becomes so uncertain that it would otherwise grab a piece of wall far away. A new track is confirmed once it has been detected in 3 out of the last 4 scans, which is once again to guard against false positives. A confirmed track that is not detected keeps advancing its prediction (`is_visible=False`) for at most `coast_max`, after which it is deleted. Two tracks inside one car footprint are merged, keeping the older one, and detections that match no track start a new one. 

4. Each track is then classified as unknown, static or moving. A track becomes moving when it drives forward along the track faster than `moving_min_speed` while ahead of us, and stops being moving below `moving_stop_speed`. A track is confirmed static once it has stayed still for `static_min_time`, or for the shorter `static_fast_time` if it is close ahead (`fast_range`) and in our path, for quick reaction to newly seen obstacles. The full static obstacle is gradually built up as we see more of it: its footprint is taken from the boxes of many scans, ignoring the rare bad ones (`footprint_quantile`). A track that starts moving again loses its static status. 

5. The tracks are finally published to `/perception/obstacles`. A track is published as a car only if its learned face is car-sized (minimum width is set to the Roboracer LiDAR box minimum size (`min_face_width`), maximum to the Traxxas Slash +-10% (`car_width_range`)). Its centre is placed half a car length ahead of the rear along the car's heading, and its size comes from the car size rules (`car_length_range`, `car_width_range`). Confirmed static obstacles are published with their learned footprint.
![Tracked opponent over one run](misc/tracking_gt.png)

## Parameters

All parameters, with their defaults and descriptions, are in `config/obstacle_detection_parameters.yaml` and `config/opponent_tracking_parameters.yaml`. Per-car overrides are in `stack_master/config/perception_params.yaml` (and `stack_master/config/SIM/perception_params.yaml` for the simulator).

