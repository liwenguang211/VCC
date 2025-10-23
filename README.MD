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
