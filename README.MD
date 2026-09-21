# VCC
## VCC: Vertical Feature and Circle Combined Descriptor for 3-D Place Recognition

## Introduction
**VCC** is a novel global and local combined descriptor for 3D place recognition. We combined the vertical feature and circle descriptor, which fuses the vertical features (extracted form LiDAR points cloud) and circle construction for 3D place recognition. Additionally, a image based silent feature extraction is employed to extract vertical features. The image based feature extraction method proposed in the paper is beneficial for the current system and may offer an intuitive solution for infrastructure monitoring and urban digital twin applications. To ensure the uniqueness of the descriptor's shape representation and rotational invariance, we first extract vertical features from LiDAR points cloud and organize them into triplets to form circle.
<div align="center">
    <img src="figs/fig01.png" width="95%">
    <font color="#a0a0a0" size="2">System overview of the vertical feature and circle combined (VCC) descriptor for place recognition in a SLAM system.</font>
</div>

### Developers:
[Wenguang Li](https://github.com/liwenguang211/VCC)




## Parameters Explanation

### Binary Descriptor Parameters
- `useful_corner_num`: Maximum number of useful corners.
- `plane_detection_thre`: Threshold for plane detection.
- `plane_merge_normal_thre`: Normal threshold for plane merging.
- `plane_merge_dis_thre`: Distance threshold for plane merging.
- `voxel_size`: Size of each voxel.
- `voxel_init_num`: Minimum number of points in a voxel for extraction.
- `proj_plane_num`: Number of projection planes.
- `proj_image_resolution`: Resolution of the projected image in meters.
- `proj_image_high_inc`: Height increment for the projected image in meters.
- `proj_dis_min`: Minimum distance to the projection plane.
- `proj_dis_max`: Maximum distance to the projection plane.
- `summary_min_thre`: Minimum number of points in one image grid.
- `line_filter_enable`: Enable line point filtering; turn off in environments lacking features (indoor and outdoor), otherwise enable to reduce computation

### Stable Circle Descriptor Parameters
- `descriptor_near_num`: Number of neighboring points to save for each point when generating triangles.
- `descriptor_min_len`: Minimum edge length.
- `descriptor_max_len`: Maximum edge length.
- `max_constrait_dis`: Neighborhood range for non-maximum suppression.
- `radius_resolution`: radius length amplification coefficient.

### Candidate Search Parameters
- `skip_near_num`: Number of frames to skip.
- `candidate_num`: Maximum number of reference frames.
- `similarity_threshold`: VCC similarity coefficient.
- `rough_dis_threshold`: Threshold coefficient for VCC edge length distance.
- `normal_threshold`: Normal Threshold for plane-to-plane validation.
- `dis_threshold`: Distance threshold for plane-to-plane validation.
- `icp_threshold`: Threshold for plane-to-plane ICP to triggle loop.

## Example

### Place Recognition
To perform place recognition using the VCC descriptor, you need to prepare the data and then launch the ROS node with the following command:
To do some test, you can get several datasets form the following download link.
����: https://pan.baidu.com/s/1U3Tk52qi7wSZmDuQgXvNXQ?pwd=wash ��ȡ��: wash 

1. **Data Preparation**:
   - Prepare the submap LiDAR point cloud directories containing the point cloud files in either `.bin` or `.pcd` format.
   - set the parameter "read_bin" as false if the cloud file is pcd.
   - File naming format should follow this convention:
     - For PCD files: `000000.pcd`, `000001.pcd`, ..., up to your maximum submap count.
     - For BIN files: similarly named as `000000.bin`, `000001.bin`, etc.
   - Prepare a `pose.txt` file with the following format:
     ```
     Submap_id pos_x pos_y pos_z quat_x quat_y quat_z quat_w
     ```
     where:
     - `Submap_id` is the identifier for the submap.
     - `pos_x`, `pos_y`, `pos_z` are the coordinates of the submap's position.
     - `quat_x`, `quat_y`, `quat_z`, `quat_w` are the quaternion components representing the orientation.

2. **Launch the Node**:
   Run the following command to start the place recognition process:
  
   ```bash
   roslaunch VCC_desc place_recognition.launch
   ```
    
## 特别感谢
1. [BTC_Descriptor](https://github.com/ChongjianYUAN)
2. [FASTLIO](https://github.com/hku-mars/FAST_LIO)
3. [FASTLIO-LC](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)
# Selectable loop descriptor

When `draw_circle_pair` is `false`, set `descriptor_type` to select the loop
descriptor: `scan_context` (default), `ringplusplus`, `vcc`, or `logg3d`. The place-recognition executable
uses the selected descriptor on the loaded keyframe clouds. Scan Context is
generated in the local LiDAR frame; no `ring` field is needed,
so PCD keyframes recorded by a Livox Mid-360 are supported. VCC retains the
original VCC descriptor and geometric verification path. LoGG3D is connected
through an adapter: the official LoGG3D/PyTorch inference code must first
export one normalized descriptor vector per keyframe as a whitespace-separated
text file (`000000.txt`, `000001.txt`, ...).

The detector excludes recent keyframes, retrieves candidates using the ring
key, and evaluates cyclic sector shifts using cosine distance. A candidate is
retrieved when its Scan Context distance is below
`scan_context_distance_threshold`. Because that distance is a pure appearance
similarity (no geometric check), it alone accepts too many false matches in
structurally repetitive scenes (e.g. bridge piers, guardrails). Every
retrieved candidate is therefore additionally verified with ICP against the
candidate's reconstructed keyframe cloud, using a centroid-alignment initial
guess to absorb accumulated pose drift between the query and candidate
keyframes before ICP's correspondence search runs. The candidate is dropped
(treated as "no loop detected") unless ICP converges with fitness score
(mean squared correspondence distance, m^2) at or below
`loop_icp_fitness_thr`. LoGG3D
candidates go through the same ICP gate. The existing global-cloud overlap
test is then used only to label the geometrically-verified pair as a true or
false loop and to report precision. Scan Context/LoGG3D still do not estimate
their own 6-DoF transform from the descriptor match itself, so the pose
correction applied afterwards is the ICP result from this verification step.

Parameters in `launch/place_recognition.launch`:

- `scan_context_num_rings`: radial bins, default `20`.
- `scan_context_num_sectors`: angular bins, default `60`.
- `scan_context_max_radius`: descriptor radius in metres, default `80.0`.
- `scan_context_lidar_height`: height offset in metres, default `2.0`.
- `scan_context_candidate_num`: ring-key candidates, default `10`.
- `scan_context_exclude_recent`: temporal exclusion window, default `100`.
- `scan_context_distance_threshold`: loop threshold, default `0.15`.
- `loop_icp_fitness_thr`: ICP geometric verification gate for scan_context/logg3d candidates (fitness score, m^2), default `1.0`.
- `loop_icp_max_corr_dist`: ICP correspondence search radius in metres for that gate, default `15.0`.
- `loop_icp_max_iterations`: ICP max iterations for that gate, default `50`.
- `cloud_overlap_thr`: overlap threshold used to label a detection as correct.
- `descriptor_type`: `scan_context`, `vcc`, or `logg3d`.
- `descriptor_type`: `scan_context`, `ringplusplus`, `vcc`, or `logg3d`.
- `ringplusplus_num_rings`: radial bins for Ring++, default `40`.
- `ringplusplus_max_radius`: descriptor radius in metres, default `80.0`.
- `ringplusplus_candidate_num`: Ring++ candidates, default `10`.
- `ringplusplus_exclude_recent`: temporal exclusion window, default `100`.
- `ringplusplus_distance_threshold`: Ring++ L2 distance threshold, default `0.25`.
- `descriptor_output_dir`: Ring++ descriptor output directory; empty writes to `descriptors` beside the pose file.

When `draw_circle_pair=true` and `descriptor_type=ringplusplus` (or `ring++`),
the current and historical Ring++ radial profiles are published for RViz on
`ringplusplus_descriptor_current` and `ringplusplus_descriptor_history`.
- `logg3d_descriptor_dir`: directory containing exported LoGG3D vectors.
- `logg3d_descriptor_dim`: vector dimension; `0` accepts the dimension in each file.
- `logg3d_candidate_num`: number of LoGG3D candidates, default `10`.
- `logg3d_exclude_recent`: temporal exclusion window, default `100`.
- `logg3d_distance_threshold`: cosine distance threshold, default `0.35`.

Run with:

```bash
roslaunch vcc_desc place_recognition.launch
```

The terminal reports each candidate's frame IDs, similarity, distance and yaw
shift, followed by `Scan Context loop precision (overlap >= threshold)`.
For LoGG3D, the terminal reports the cosine distance and the same TP/FP
overlap verification. The ROS node does not include LoGG3D model weights;
the official LoGG3D implementation and its trained checkpoint are required.
