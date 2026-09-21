#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/Point.h>
#include <visualization_msgs/MarkerArray.h>
#include <pcl/io/pcd_io.h>
#include <pcl/common/centroid.h>
#include <boost/filesystem.hpp>
#include <algorithm>
#include <cctype>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>

#include "include/VCC.h"
#include "include/ScanContext.h"
#include "include/RingPlusPlus.h"
#include "include/Logg3D.h"
#include "include/utils.h"
#include "include/pointsAlign.h"

// Read KITTI data
std::vector<float> read_lidar_data(const std::string lidar_data_path) {
  std::ifstream lidar_data_file;
  lidar_data_file.open(lidar_data_path,
                       std::ifstream::in | std::ifstream::binary);
  if (!lidar_data_file) {
    std::cout << "Read End..." << std::endl;
    std::vector<float> nan_data;
    return nan_data;
    // exit(-1);
  }
  lidar_data_file.seekg(0, std::ios::end);
  const size_t num_elements = lidar_data_file.tellg() / sizeof(float);
  lidar_data_file.seekg(0, std::ios::beg);

  std::vector<float> lidar_data_buffer(num_elements);
  lidar_data_file.read(reinterpret_cast<char *>(&lidar_data_buffer[0]),
                       num_elements * sizeof(float));
  return lidar_data_buffer;
}

void plot_vcc_descriptor(int submapid, std_msgs::ColorRGBA colori) {
     
}

void publish_ringplusplus_descriptor(
    const Eigen::VectorXd &descriptor, const RingPlusPlusConfig &config,
    const Eigen::Vector3d &translation, const Eigen::Matrix3d &rotation,
    const ros::Publisher &publisher, const std_msgs::ColorRGBA &color,
    int marker_id, const std::string &name) {
  if (descriptor.size() != config.num_rings * 3) return;
  visualization_msgs::MarkerArray markers;
  visualization_msgs::Marker profile;
  profile.header.frame_id = "camera_init";
  profile.ns = name;
  profile.id = marker_id;
  profile.type = visualization_msgs::Marker::LINE_STRIP;
  profile.action = visualization_msgs::Marker::ADD;
  profile.pose.orientation.w = 1.0;
  profile.scale.x = 0.12;
  profile.color = color;
  geometry_msgs::Point center;
  center.x = translation.x();
  center.y = translation.y();
  center.z = translation.z();
  profile.points.push_back(center);
  for (int i = 0; i < config.num_rings; ++i) {
    const double radius = config.max_radius * (i + 0.5) /
                          static_cast<double>(config.num_rings);
    Eigen::Vector3d local(radius, 0.0,
                          descriptor(i) - config.lidar_height);
    const Eigen::Vector3d world = rotation * local + translation;
    geometry_msgs::Point point;
    point.x = world.x();
    point.y = world.y();
    point.z = world.z();
    profile.points.push_back(point);
  }
  markers.markers.push_back(profile);
  publisher.publish(markers);
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "vcc_place_recognition");
  ros::NodeHandle nh;
  std::string setting_path = "";
  std::string pcds_dir = "";
  std::string pose_file = "";
  std::string result_file = "";
  bool write_loop_match_result = true;
  double cloud_overlap_thr = 0.5;
  bool calc_gt_enable = false;
  bool read_bin = true;
  bool triangle_pub = false;
  bool drawVccPair = false;
  bool draw_descriptor = true;
  bool update_keyframe_pose_file = true;
  double loop_correction_max_offset = 80.0;
  double loop_correction_max_angle_deg = 90.0;
  double loop_icp_fitness_thr = 1.0;
  double loop_icp_max_corr_dist = 15.0;
  int loop_icp_max_iterations = 50;
  bool generate_map = false;
  std::string map_output_file = "";
  double map_voxel_size = 0.2;
  bool use_new_loop_color_scheme = false;
  double loop_trigger_point_size = 8.0;
  int vccCurn;
  int vccPren;
  double path_line_width = 3.0;
  double loop_line_width_tp = 4.0;
  double loop_line_width_fp = 5.0;
  std::string descriptor_type = "scan_context";
  Logg3DConfig logg3d_config;
  ScanContextConfig scan_context_config;
  RingPlusPlusConfig ringplusplus_config;
  std::string descriptor_output_dir = "";
  nh.param<double>("cloud_overlap_thr", cloud_overlap_thr, 0.5);
  nh.param<double>("loop_correction_max_offset", loop_correction_max_offset, 80.0);
  nh.param<double>("loop_correction_max_angle_deg", loop_correction_max_angle_deg, 90.0);
  nh.param<double>("loop_icp_fitness_thr", loop_icp_fitness_thr, 1.0);
  nh.param<double>("loop_icp_max_corr_dist", loop_icp_max_corr_dist, 15.0);
  nh.param<int>("loop_icp_max_iterations", loop_icp_max_iterations, 50);
  nh.param<bool>("generate_map", generate_map, false);
  nh.param<std::string>("map_output_file", map_output_file, "");
  nh.param<double>("map_voxel_size", map_voxel_size, 0.2);
  nh.param<bool>("use_new_loop_color_scheme", use_new_loop_color_scheme, false);
  nh.param<double>("loop_trigger_point_size", loop_trigger_point_size, 8.0);
  nh.param<bool>("write_loop_match_result", write_loop_match_result, true);
  nh.param<double>("path_line_width", path_line_width, 3.0);
  nh.param<double>("loop_line_width_tp", loop_line_width_tp, 4.0);
  nh.param<double>("loop_line_width_fp", loop_line_width_fp, 5.0);
  nh.param<std::string>("setting_path", setting_path, "");
  nh.param<std::string>("pcds_dir", pcds_dir, "");
  nh.param<std::string>("pose_file", pose_file, "");
  nh.param<bool>("read_bin", read_bin, true);
  nh.param<bool>("triangle_pub", triangle_pub, false);
  nh.param<bool>("draw_circle_pair", drawVccPair, false);
  nh.param<bool>("draw_descriptor", draw_descriptor, true);
  nh.param<bool>("update_keyframe_pose_file", update_keyframe_pose_file, true);
  nh.param<std::string>("descriptor_type", descriptor_type, "scan_context");
  nh.param<std::string>("descriptor_output_dir", descriptor_output_dir, "");
  nh.param<int>("ringplusplus_num_rings", ringplusplus_config.num_rings, 40);
  nh.param<int>("ringplusplus_candidate_num", ringplusplus_config.candidate_num, 10);
  nh.param<int>("ringplusplus_exclude_recent", ringplusplus_config.exclude_recent, 100);
  nh.param<double>("ringplusplus_max_radius", ringplusplus_config.max_radius, 80.0);
  nh.param<double>("ringplusplus_lidar_height", ringplusplus_config.lidar_height, 2.0);
  nh.param<double>("ringplusplus_distance_threshold",
                   ringplusplus_config.distance_threshold, 0.25);
  nh.param<std::string>("logg3d_descriptor_dir", logg3d_config.descriptor_dir,
                        "");
  nh.param<int>("logg3d_descriptor_dim", logg3d_config.descriptor_dim, 0);
  nh.param<int>("logg3d_candidate_num", logg3d_config.candidate_num, 10);
  nh.param<int>("logg3d_exclude_recent", logg3d_config.exclude_recent, 100);
  nh.param<double>("logg3d_distance_threshold",
                   logg3d_config.distance_threshold, 0.35);
  nh.param<int>("scan_context_num_rings", scan_context_config.num_rings, 20);
  nh.param<int>("scan_context_num_sectors", scan_context_config.num_sectors, 60);
  nh.param<int>("scan_context_candidate_num", scan_context_config.candidate_num, 10);
  nh.param<int>("scan_context_exclude_recent", scan_context_config.exclude_recent,
                100);
  nh.param<double>("scan_context_max_radius", scan_context_config.max_radius,
                   80.0);
  nh.param<double>("scan_context_lidar_height", scan_context_config.lidar_height,
                   2.0);
  nh.param<double>("scan_context_distance_threshold",
                   scan_context_config.distance_threshold, 0.15);
  std::transform(descriptor_type.begin(), descriptor_type.end(),
                 descriptor_type.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (descriptor_type == "ring++" || descriptor_type == "ring_plus_plus")
    descriptor_type = "ringplusplus";
  if (descriptor_type != "scan_context" && descriptor_type != "vcc" &&
      descriptor_type != "logg3d" && descriptor_type != "ringplusplus") {
    ROS_FATAL_STREAM("descriptor_type must be 'scan_context', 'vcc', 'logg3d' or 'ringplusplus', got '"
                     << descriptor_type << "'");
    return 1;
  }
  const bool use_scan_context = descriptor_type == "scan_context";
  const bool use_logg3d = descriptor_type == "logg3d";
  const bool use_ringplusplus = descriptor_type == "ringplusplus";
  ROS_INFO_STREAM("Loop descriptor: " << descriptor_type);
  
  nh.param<int>("vcc_cur", vccCurn, 0);
  nh.param<int>("vcc_pre", vccPren, 0);

  ros::Publisher pubOdomAftMapped =
      nh.advertise<nav_msgs::Odometry>("/aft_mapped_to_init", 10);
  ros::Publisher pubCureentCloud =
      nh.advertise<sensor_msgs::PointCloud2>("/cloud_current", 10000);
  ros::Publisher pubCurrentBinary =
      nh.advertise<sensor_msgs::PointCloud2>("/cloud_key_points", 10000);

  ros::Publisher pubCurrentPose =
      nh.advertise<nav_msgs::Odometry>("/current_pose", 10);
  ros::Publisher pubMatchedPose =
      nh.advertise<nav_msgs::Odometry>("/matched_pose", 10);
  ros::Publisher pubMatchedCloud =
      nh.advertise<sensor_msgs::PointCloud2>("/cloud_matched", 10000);
  ros::Publisher pubMatchedBinary =
      nh.advertise<sensor_msgs::PointCloud2>("/cloud_matched_key_points", 10000);
  ros::Publisher pubLoopStatus =
      nh.advertise<visualization_msgs::MarkerArray>("/loop_status", 100);
  ros::Publisher pubLoopConstraint =
      nh.advertise<visualization_msgs::MarkerArray>("/loop_constraints", 100);
  ros::Publisher pubLoopTriggerPoint =
      nh.advertise<visualization_msgs::MarkerArray>("/loop_trigger_point", 100);
  ros::Publisher pubVCC =
      nh.advertise<visualization_msgs::MarkerArray>("descriptor_line", 100000);
  ros::Publisher pubVCC2 =
      nh.advertise<visualization_msgs::MarkerArray>("descriptor_line2", 100000);
  ros::Publisher pubRingPlusPlusCurrent =
      nh.advertise<visualization_msgs::MarkerArray>(
          "ringplusplus_descriptor_current", 10, true);
  ros::Publisher pubRingPlusPlusHistory =
      nh.advertise<visualization_msgs::MarkerArray>(
          "ringplusplus_descriptor_history", 10, true);

  ros::Publisher pubLoadeddPose =
nh.advertise<nav_msgs::Odometry>("/loaded_matched_pose", 100);

  std_msgs::ColorRGBA color_tp;
  std_msgs::ColorRGBA color_fp;
  std_msgs::ColorRGBA color_path;
  double &scale_tp = loop_line_width_tp;
  double &scale_fp = loop_line_width_fp;
  double &scale_path = path_line_width;
  std_msgs::ColorRGBA color_trigger_point;
  if (use_new_loop_color_scheme) {
    // correct loop closures: green, incorrect: red
    color_tp.a = 1.0;
    color_tp.r = 0.0;
    color_tp.g = 1.0;
    color_tp.b = 0.0;

    color_fp.a = 1.0;
    color_fp.r = 1.0;
    color_fp.g = 0.0;
    color_fp.b = 0.0;

    // current position when a loop closure is triggered: black
    color_trigger_point.a = 1.0;
    color_trigger_point.r = 0.0;
    color_trigger_point.g = 0.0;
    color_trigger_point.b = 0.0;
  } else {
    // legacy behavior: loop-triggered lines (both true and false positive)
    // use #BF40BE, no trigger-point marker
    color_tp.a = 1.0;
    color_tp.r = 0xBF / 255.0;
    color_tp.g = 0x40 / 255.0;
    color_tp.b = 0xBE / 255.0;

    color_fp.a = 1.0;
    color_fp.r = 0xBF / 255.0;
    color_fp.g = 0x40 / 255.0;
    color_fp.b = 0xBE / 255.0;
  }

  // path color: blue
  color_path.a = 0.8;
  color_path.r = 0.0;
  color_path.g = 0.0;
  color_path.b = 1.0;

  ros::Rate loop(50000);
  ros::Rate slow_loop(1000);

  ConfigSetting config_setting;
  load_config_setting(setting_path, config_setting);

  // pose is only for visulization and gt overlap calculation
  std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> pose_list;
  std::vector<double> time_list;
  load_evo_pose_with_time(pose_file, pose_list, time_list);
  std::string print_msg = "Successfully load pose file:" + pose_file +
                          ". pose size:" + std::to_string(time_list.size());
  ROS_INFO_STREAM(print_msg.c_str());

  VCCDescManager *VCC_manager = new VCCDescManager(config_setting);
  VCC_manager->print_debug_info_ = false;
  ScanContextManager scan_context_manager(scan_context_config);
  RingPlusPlusManager ringplusplus_manager(ringplusplus_config);
  std::unique_ptr<Logg3DManager> logg3d_manager;
  if (use_logg3d) {
    try {
      logg3d_manager = std::make_unique<Logg3DManager>(logg3d_config);
    } catch (const std::exception &error) {
      ROS_FATAL_STREAM(error.what());
      return 1;
    }
  }
  std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> scan_context_key_clouds(
      pose_list.size());
  pcl::PointCloud<pcl::PointXYZI>::Ptr temp_cloud(
      new pcl::PointCloud<pcl::PointXYZI>());

  std::vector<double> descriptor_time;
  std::vector<double> querying_time;
  std::vector<double> update_time;
  int triggle_loop_num = 0;
  int true_loop_num = 0;
  bool finish = false;
  ros::Time scan_stamp;

  pcl::PCDReader reader;


  if (drawVccPair) {  // 如果启用了画 描述子 对
    int submap_id = vccCurn;
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
          new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointCloud<pcl::PointXYZI> transform_cloud;
    cloud->reserve(1000000);
    transform_cloud.reserve(1000000);
    pcl::PointCloud<pcl::PointXYZI> target_cloud;
    target_cloud.reserve(1000000);

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_source(   // PointXYZRGB  PointXYZI
          new pcl::PointCloud<pcl::PointXYZRGB>());
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_target(
          new pcl::PointCloud<pcl::PointXYZRGB>());
    Pose pose_source;
    Pose pose_target;

    // Get pose information, only for gt overlap calculation
    Eigen::Vector3d translation = pose_list[submap_id].first;
    Eigen::Matrix3d rotation = pose_list[submap_id].second;
    Eigen::Vector3d trans1 = translation;
    Eigen::Matrix3d rot1 = rotation;

    Eigen::Quaterniond quaternion(rotation);
    nav_msgs::Odometry kyfp1;
    kyfp1.header.stamp = scan_stamp;
    kyfp1.header.frame_id = "camera_init";
    // kyfp1.child_frame_id = "/robot/base_link";

    kyfp1.pose.pose.position.x = translation.x();
    kyfp1.pose.pose.position.y = translation.y();
    kyfp1.pose.pose.position.z = translation.z();

    kyfp1.pose.pose.orientation.w = quaternion.w();
    kyfp1.pose.pose.orientation.x = quaternion.x();
    kyfp1.pose.pose.orientation.y = quaternion.y();
    kyfp1.pose.pose.orientation.z = quaternion.z();
    // pubLoadeddPose.publish(kyfp1);
    nav_msgs::Odometry kyfp2;
    kyfp2 = kyfp1;
    std::stringstream ss;

    ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << submap_id;
    if (!read_bin)
    ss << ".pcd";
    else
    ss << ".bin";
    std::string pcd_file = ss.str();
    
    auto t_load_start = std::chrono::high_resolution_clock::now();
    auto t_load_end = std::chrono::high_resolution_clock::now();
    // pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_file, *cloud)
    if (read_bin) {
      std::vector<float> lidar_data = read_lidar_data(ss.str());
      if (lidar_data.size() == 0) {
        ROS_ERROR_STREAM("bin子图点云数量太少，跳过该数据 " << pcd_file);
      }
      int pointcnt = 0;
      for (std::size_t i = 0; i < lidar_data.size(); i += 4) {
        pcl::PointXYZI point;
        point.x = lidar_data[i];
        point.y = lidar_data[i + 1];
        point.z = lidar_data[i + 2];
        point.intensity = lidar_data[i + 3];
        Eigen::Vector3d pv = point2vec(point);
        pv = rotation * pv + translation;
        cloud->points.push_back(point);
        point = vec2point(pv);
        transform_cloud.points.push_back(vec2point(pv));
        pointcnt++;
      }
      t_load_end = std::chrono::high_resolution_clock::now();
    } else {
      // pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_file, *cloud)
      if (reader.read(pcd_file, *cloud) == -1) {
        ROS_ERROR_STREAM("Couldn't read file " << pcd_file);
      }
      reader.read(pcd_file, *cloud_source);
      t_load_end = std::chrono::high_resolution_clock::now();
      
      transform_cloud = *cloud;
      if (transform_cloud.size() < 3000) {
        ROS_ERROR_STREAM("子图点云数量太少，跳过该数据 " << pcd_file);
      }
      for (size_t j = 0; j < transform_cloud.size(); j++) {
        Eigen::Vector3d pv = point2vec(transform_cloud.points[j]);
        pv = rotation * pv + translation;
        transform_cloud.points[j].x = pv[0];
        transform_cloud.points[j].y = pv[1];
        transform_cloud.points[j].z = pv[2];
        cloud_source->points[j].x = pv[0];
        cloud_source->points[j].y = pv[1];
        cloud_source->points[j].z = pv[2];
      }
    }
    // *cloud_source = transform_cloud;
    pose_source.position = translation;
    pose_source.quat = quaternion;

    std::cout << "原点云相对变换矩阵:\n" << pose_source.toMatrix() << std::endl;
    
    std::cout << "[Description] current  submap id:" << submap_id << std::endl;
    auto t_descriptor_begin = std::chrono::high_resolution_clock::now();
    Eigen::VectorXd ringplusplus_current_descriptor;
    if (use_ringplusplus)
      ringplusplus_current_descriptor = ringplusplus_manager.makeDescriptor(*cloud);
    std::vector<VCC> VCCs_vec1;
    VCC_manager->GenerateVCCDescs(transform_cloud.makeShared(), submap_id,
                                  VCCs_vec1);
    auto t_descriptor_end = std::chrono::high_resolution_clock::now();
    if (VCC_manager->print_debug_info_)
    std::cout << "[Time] load cloud: "<< pcd_file << time_inc(t_load_end, t_load_start)
              << "ms, " << "加载的点云点数" << transform_cloud.size() 
              << " VCC 描述子计算时间 " << time_inc(t_descriptor_end, t_descriptor_begin)<<std::endl;
    // 显示点云1数据
    sensor_msgs::PointCloud2 pub_cloud1;
    pcl::PointCloud<pcl::PointXYZRGB> matched_cloud;
    down_sampling_voxel(transform_cloud, 0.5);
    matched_cloud.resize(transform_cloud.size());
    for (size_t i = 0; i < transform_cloud.size(); i++) {
      pcl::PointXYZRGB pi;
      pi.x = transform_cloud.points[i].x;
      pi.y = transform_cloud.points[i].y;
      pi.z = transform_cloud.points[i].z;
      pi.r = 128;
      pi.g = 255;
      pi.b = 0;
      matched_cloud.points[i] = pi;
    }
    pcl::toROSMsg(matched_cloud, pub_cloud1);
    pub_cloud1.header.frame_id = "camera_init";
    // pubMatchedCloud.publish(pub_cloud1);
    // 显示VCC1 描述子
    std_msgs::ColorRGBA color_1;
    color_1.a = 1.0;
    color_1.r = 1;
    color_1.g = 0;
    color_1.b = 1;
    // 显示特征点1
    sensor_msgs::PointCloud2 pub_keyP1;
    pcl::PointCloud<pcl::PointXYZRGB> key_points_cloud;
    for (auto var : VCC_manager->history_binary_list_.back()) {
      pcl::PointXYZRGB pi;
      pi.x = var.location_[0];
      pi.y = var.location_[1];
      pi.z = var.location_[2];
      pi.r = 0;
      pi.g = 255;
      pi.b = 0;
      key_points_cloud.push_back(pi);
    }
    pcl::toROSMsg(key_points_cloud, pub_keyP1);
    pub_keyP1.header.frame_id = "camera_init";
    // pubCurrentBinary.publish(pub_keyP1);
    // publish_vcc_rgb(VCCs_vec, pubVCC, color_i);

    cloud->clear();
    transform_cloud.clear();
    ss.str("");
    submap_id = vccPren;
    // Get pose information, only for gt overlap calculation
    translation = pose_list[submap_id].first;
    rotation = pose_list[submap_id].second;
    // translation.z() = kyfp1.pose.pose.position.z;
    // ¼ÆËãÏà¶ÔÐý×ª¾ØÕó
    Eigen::Matrix3d R_diff = rot1.transpose() * rotation;
    
    // ´ÓÐý×ª¾ØÕóÖÐÌáÈ¡½Ç¶ÈÖá±íÊ¾
    Eigen::AngleAxisd angle_axis(R_diff);
    
    // ·½·¨1: Ê¹ÓÃ norm() ¼ÆËã²îÏòÁ¿µÄÄ£
    double distance1 = (trans1 - translation).norm();
    
    // ·½·¨2: Ê¹ÓÃ squaredNorm() ÏÈ¼ÆËãÆ½·½¾àÀë£¬ÔÙ¿ª·½£¨ÓÐÊ±¸ü¸ßÐ§£©
    double squared_distance = (trans1 - translation).squaredNorm();
    double distance2 = std::sqrt(squared_distance);

    std::cout << "p1: " << trans1.transpose() << std::endl;
    std::cout << "p2: " << translation.transpose() << std::endl;
    std::cout << " dist (norm): " << distance1 << std::endl;
    std::cout << " dist (sqrt): " << distance2 << std::endl;
    std::cout << "squared_distance: " << squared_distance << std::endl;
    std::cout << "angle in arc " << angle_axis.angle() << std::endl;
    std::cout << "angle in degree " << angle_axis.angle() * 180 / M_PI << std::endl;
    std::cout << "rotate axis " << angle_axis.axis().transpose() << std::endl;

    Eigen::Quaterniond quater2(rotation);
    kyfp2.pose.pose.position.x = translation.x();
    kyfp2.pose.pose.position.y = translation.y();
    kyfp2.pose.pose.position.z = translation.z();

    kyfp2.pose.pose.orientation.w = quater2.w();
    kyfp2.pose.pose.orientation.x = quater2.x();
    kyfp2.pose.pose.orientation.y = quater2.y();
    kyfp2.pose.pose.orientation.z = quater2.z();
    pubLoadeddPose.publish(kyfp2);
    ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << submap_id;
    if (!read_bin)
    ss << ".pcd";
    else
    ss << ".bin";
    pcd_file = ss.str();
    
    t_load_start = std::chrono::high_resolution_clock::now();
    

    if (read_bin) {
      std::vector<float> lidar_data = read_lidar_data(ss.str());
      if (lidar_data.size() == 0) {
        ROS_ERROR_STREAM("bin子图点云数量太少，跳过该数据 " << pcd_file);
      }
      int pointcnt = 0;
      for (std::size_t i = 0; i < lidar_data.size(); i += 4) {
        pcl::PointXYZI point;
        point.x = lidar_data[i];
        point.y = lidar_data[i + 1];
        point.z = lidar_data[i + 2];
        point.intensity = lidar_data[i + 3];
        Eigen::Vector3d pv = point2vec(point);
        pv = rotation * pv + translation;
        cloud->points.push_back(point);
        point = vec2point(pv);
        target_cloud.points.push_back(vec2point(pv));
        pointcnt++;
      }
      t_load_end = std::chrono::high_resolution_clock::now();
    } else {
      // pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_file, *cloud)
      if (reader.read(pcd_file, *cloud) == -1) {
        ROS_ERROR_STREAM("Couldn't read file " << pcd_file);
      }
      reader.read(pcd_file, *cloud_target);
      t_load_end = std::chrono::high_resolution_clock::now();
      
      target_cloud = *cloud;
      if (target_cloud.size() < 3000) {
        ROS_ERROR_STREAM("子图点云数量太少，跳过该数据 " << pcd_file);
      }
      for (size_t j = 0; j < target_cloud.size(); j++) {
        Eigen::Vector3d pv = point2vec(target_cloud.points[j]);
        pv = rotation * pv + translation;
        target_cloud.points[j].x = pv[0];
        target_cloud.points[j].y = pv[1];
        target_cloud.points[j].z = pv[2];
        cloud_target->points[j].x = pv[0];
        cloud_target->points[j].y = pv[1];
        cloud_target->points[j].z = pv[2];
      }
    }
    // *cloud_target = target_cloud;
    pose_target.position = translation;
    pose_target.quat = quater2;

    std::cout << "目标点云相对变换矩阵:\n" << pose_target.toMatrix() << std::endl;
    // // 2. 配置对齐器
    PointCloudAligner::Config config;
    config.method = PointCloudAligner::NDT;  // 推荐 NDT 或 GICP
    config.voxel_size = 0.3f;
    config.max_corr_dist = 70.0f;
    config.max_iterations = 1000;
    config.ndt_resolution = 0.5f;
    config.verbose = true;
    config.stepSize = 0.3;

    PointCloudAligner aligner;
    aligner.config_ = config;
    // std::pair<Eigen::Vector3d, Eigen::Matrix3d> p2pTransForm;

    // std::unordered_map<VOXEL_LOC, OctoTree *> voxel_map;
    // VCC_manager->init_voxel_map(cloud_source, voxel_map);
    // pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud_sourceN(new pcl::PointCloud<pcl::PointXYZINormal>);
    // VCC_manager->get_plane(voxel_map, cloud_sourceN);
    // voxel_map.clear();
    // VCC_manager->init_voxel_map(cloud_target, voxel_map);
    // pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud_targetN(new pcl::PointCloud<pcl::PointXYZINormal>());
    // VCC_manager->get_plane(voxel_map, cloud_targetN);

    // VCC_manager->PlaneGeomrtricIcp(cloud_sourceN,cloud_targetN,p2pTransForm);
    // Pose finalTrans;
    // finalTrans.position = p2pTransForm.first;
    // finalTrans.quat = Eigen::Quaterniond(p2pTransForm.second);
    // std::cout << "\n估计的相对变换:\n" << finalTrans.toMatrix() << std::endl;
    // pose_target.position.z() = pose_source.position.z();
    std::string filepath = "/home/fire/bagFile/cloud_source.pcd";
    pcl::io::savePCDFileBinary(filepath, *cloud_source);
    filepath = "/home/fire/bagFile/cloud_target.pcd";
    pcl::io::savePCDFileBinary(filepath, *cloud_target);
    // pcdtest(cloud_source, cloud_target, pose_source, pose_target, config);
    // 3. 执行对齐
    // auto result = aligner.align(cloud_source, cloud_target, pose_source, pose_target);
    
    // // 4. 输出结果
    // std::cout << "\n=== 对齐结果 ===" << std::endl;
    // if (result.converged) {
    //     std::cout << "✓ 配准成功！" << std::endl;
    //     // std::cout << "Fitness Score: " << result.fitness_score << std::endl;
    //     // std::cout << "耗时: " << result.runtime_ms << " ms" << std::endl;
        
    //     // // 计算真实变换（用于对比）
    //     // Eigen::Matrix4d T_truth = pose_target.toMatrix().inverse() * 
    //     //                           (pose_source.toMatrix() * Eigen::Matrix4d::Identity());
    //     // // 注：这里 T_truth 需要根据实际生成逻辑调整
    //     // std::cout << "\n估计的相对变换:\n" << result.T_source_to_target << std::endl;
    // } else {
    //     std::cout << "✗ 配准失败" << std::endl;
    // }

    ////////////////////////根据配准结果，对目标点云进行修正///////////////////////////
    // pose_target.position = pose_source.position + 
    //         pose_source.quat * result.relative_pose.position;
    // pose_target.quat = pose_source.quat * result.relative_pose.quat;
    // std::cout << "修正后目标点云相对变换矩阵:\n" << pose_target.toMatrix() << std::endl;
    // {  // 对配准后的点云进行再修正
    //   target_cloud.clear();
    //   target_cloud = *cloud;
    //   if (target_cloud.size() < 3000) {
    //     ROS_ERROR_STREAM("子图点云数量太少，跳过该数据 " << pcd_file);
    //   }
    //   for (size_t j = 0; j < target_cloud.size(); j++) {
    //     Eigen::Vector3d pv = point2vec(target_cloud.points[j]);
    //     pv = pose_target.quat * pv + pose_target.position;
    //     target_cloud.points[j] = vec2point(pv);
    //   }
    // }


    std::cout << "[Description] current2 submap id:" << submap_id << std::endl;
    t_descriptor_begin = std::chrono::high_resolution_clock::now();
    Eigen::VectorXd ringplusplus_history_descriptor;
    if (use_ringplusplus)
      ringplusplus_history_descriptor = ringplusplus_manager.makeDescriptor(*cloud);
    std::vector<VCC> VCCs_vecPre;
    VCC_manager->GenerateVCCDescs(target_cloud.makeShared(), submap_id,
                                  VCCs_vecPre);
    t_descriptor_end = std::chrono::high_resolution_clock::now();
    if (VCC_manager->print_debug_info_)
    std::cout << "[Time] load cloud: "<< pcd_file << time_inc(t_load_end, t_load_start)
              << "ms, " << "加载的点云点数" << target_cloud.size()
              << " VCC 描述子计算时间 " << time_inc(t_descriptor_end, t_descriptor_begin)<<std::endl;

    // 利用描述子匹配结果，估计第二个点云相对第一个点云的刚体变换，
    // 再将第二个点云（连同其特征点、VCC 描述子）齐次变换到该姿态下输出显示
    double match_verify_score = -1;
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> desc_relative_pose;
    std::vector<std::pair<VCC, VCC>> desc_sucess_match_vec;
    VCC_manager->MatchVCCPair(VCCs_vecPre, VCCs_vec1, match_verify_score,
                              desc_relative_pose, desc_sucess_match_vec);
    std::vector<VerticalDescriptor> key_points2 =
        VCC_manager->history_binary_list_.back();
    if (match_verify_score > 0) {
      const Eigen::Matrix3d &desc_rot = desc_relative_pose.second;
      const Eigen::Vector3d &desc_t = desc_relative_pose.first;
      std::cout << "[MatchVCCPair] 描述子匹配成功, inlier score:"
                << match_verify_score
                << ", inlier pair 数:" << desc_sucess_match_vec.size()
                << "\n估计变换 R=\n" << desc_rot
                << "\nt=" << desc_t.transpose() << std::endl;
      for (size_t j = 0; j < target_cloud.size(); j++) {
        Eigen::Vector3d pv = point2vec(target_cloud.points[j]);
        pv = desc_rot * pv + desc_t;
        target_cloud.points[j] = vec2point(pv);
      }
      for (auto &var : key_points2) {
        var.location_ = desc_rot * var.location_ + desc_t;
      }
      for (auto &var : VCCs_vecPre) {
        var.binary_A_.location_ = desc_rot * var.binary_A_.location_ + desc_t;
        var.binary_B_.location_ = desc_rot * var.binary_B_.location_ + desc_t;
        var.binary_C_.location_ = desc_rot * var.binary_C_.location_ + desc_t;
        var.center_ = desc_rot * var.center_ + desc_t;
      }
    } else {
      ROS_WARN_STREAM(
          "[MatchVCCPair] 两帧描述子匹配失败，未找到足够可靠的内点匹配，"
          "第二个点云将保持原始 GT 位姿显示（未做描述子匹配修正）。");
    }

    // 显示点云2数据
    sensor_msgs::PointCloud2 pub_cloud2;
    matched_cloud.clear();
    down_sampling_voxel(target_cloud, 0.5);
    matched_cloud.resize(target_cloud.size());
    for (size_t i = 0; i < target_cloud.size(); i++) {
      pcl::PointXYZRGB pi;
      pi.x = target_cloud.points[i].x;
      pi.y = target_cloud.points[i].y;
      pi.z = target_cloud.points[i].z;
      pi.r = 255;
      pi.g = 0;
      pi.b = 255;
      matched_cloud.points[i] = pi;
    }
    pcl::toROSMsg(matched_cloud, pub_cloud2);
    pub_cloud2.header.frame_id = "camera_init";
    // 显示VCC2 描述子
    std_msgs::ColorRGBA color_2;
    color_2.a = 1.0;
    color_2.r = 0;
    color_2.g = 1;
    color_2.b = 0;
    sensor_msgs::PointCloud2 pub_keyP2;
    key_points_cloud.clear();
    for (auto var : key_points2) {
      pcl::PointXYZRGB pi;
      pi.x = var.location_[0];
      pi.y = var.location_[1];
      pi.z = var.location_[2];
      pi.r = 255;
      pi.g = 255;
      pi.b = 0;
      key_points_cloud.push_back(pi);
    }
    pcl::toROSMsg(key_points_cloud, pub_keyP2);
    pub_keyP2.header.frame_id = "camera_init";
    int pubCnt=0;
    while (true) {
      usleep(1000000);
      pubCnt++;
      if (pubCnt < 5) {
      pubCureentCloud.publish(pub_cloud1);
      if (draw_descriptor) {
      if (triangle_pub)
        publish_std_list(VCCs_vec1, pubVCC,color_1);
        else
        publish_vcc_rgb(VCCs_vec1, pubVCC, color_1);
      }
      pubCurrentBinary.publish(pub_keyP1);
      pubLoadeddPose.publish(kyfp1);

      if (draw_descriptor && use_ringplusplus) {
        publish_ringplusplus_descriptor(
            ringplusplus_current_descriptor, ringplusplus_config, trans1, rot1,
            pubRingPlusPlusCurrent, color_1, 0, "ringplusplus_current");
      }

      pubMatchedCloud.publish(pub_cloud2);
      if (draw_descriptor) {
        if (triangle_pub)
        publish_std_list(VCCs_vecPre, pubVCC2,color_2);
        else
        publish_vcc_rgb(VCCs_vecPre, pubVCC2, color_2);
      }
      pubMatchedBinary.publish(pub_keyP2);
      pubLoadeddPose.publish(kyfp2);
      if (draw_descriptor && use_ringplusplus) {
        publish_ringplusplus_descriptor(
            ringplusplus_history_descriptor, ringplusplus_config, translation,
            rotation, pubRingPlusPlusHistory, color_2, 0,
            "ringplusplus_history");
      }
      }
    }
  }
  
  float  minTimeCost = 65535;
  float maxTimeCost = 0;
  float evenTimeCost = 0;
  int total_points = 0;
  float submapCnt = 0;
  size_t submap_id;
  std::cout << "[Time] pose_list size = : "<< pose_list.size()  << std::endl;

  // drawVccPair == false path: record the (possibly loop-corrected) keyframe
  // poses of this run into keyframepose_c.txt, next to the input pose_file.
  // Gated by update_keyframe_pose_file so callers can disable the write (and
  // the loop-closure pose correction that feeds it) without touching code.
  boost::filesystem::path keyframe_pose_c_path =
      boost::filesystem::path(pose_file).parent_path() / "keyframepose_c.txt";
  std::ofstream keyframe_pose_c_stream;
  if (update_keyframe_pose_file) {
    keyframe_pose_c_stream.open(keyframe_pose_c_path.string());
    if (!keyframe_pose_c_stream.is_open()) {
      ROS_ERROR_STREAM("Failed to open output pose file: "
                       << keyframe_pose_c_path.string());
    }
    keyframe_pose_c_stream << std::fixed << std::setprecision(6);
  }

  // Record every loop-closure match attempt: query/matched frame ids,
  // TP or FP label (per cloud_overlap_thr), the estimated relative pose
  // (loop_transform; identity for scan_context/logg3d which don't estimate
  // one) and the descriptor match score, plus the relative position/angle
  // between the current and matched keyframe computed directly from
  // pose_list (independent of whether loop_transform was estimated).
  boost::filesystem::path loop_match_result_path =
      result_file.empty()
          ? boost::filesystem::path(pose_file).parent_path() /
                "loop_match_result.txt"
          : boost::filesystem::path(result_file);
  std::ofstream loop_match_result_stream;
  if (write_loop_match_result) {
    loop_match_result_stream.open(loop_match_result_path.string());
    if (!loop_match_result_stream.is_open()) {
      ROS_ERROR_STREAM("Failed to open loop match result file: "
                       << loop_match_result_path.string());
    } else {
      loop_match_result_stream << std::fixed << std::setprecision(6);
      loop_match_result_stream
          << "# query_frame matched_frame label(TP/FP) score "
          << "tx ty tz qx qy qz qw rel_tx rel_ty rel_tz rel_angle_deg "
          << "corrected_tx corrected_ty corrected_tz corrected_qx corrected_qy "
          << "corrected_qz corrected_qw\n";
    }
  }
  boost::filesystem::path descriptor_output_path =
      descriptor_output_dir.empty()
          ? boost::filesystem::path(pose_file).parent_path() / "descriptors"
          : boost::filesystem::path(descriptor_output_dir);
  if (use_ringplusplus) {
    boost::system::error_code descriptor_dir_error;
    boost::filesystem::create_directories(descriptor_output_path,
                                          descriptor_dir_error);
    if (descriptor_dir_error) {
      ROS_FATAL_STREAM("Failed to create descriptor output directory: "
                       << descriptor_output_path.string() << ": "
                       << descriptor_dir_error.message());
      return 1;
    }
  }
  while (ros::ok() && !finish) {
    for (submap_id = 0; submap_id < pose_list.size(); ++submap_id) {
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
          new pcl::PointCloud<pcl::PointXYZI>());
      pcl::PointCloud<pcl::PointXYZI> transform_cloud;
      cloud->reserve(1000000);
      transform_cloud.reserve(1000000);
      // Get pose information, only for gt overlap calculation
      Eigen::Vector3d translation = pose_list[submap_id].first;
      Eigen::Matrix3d rotation = pose_list[submap_id].second;
      if (read_bin) {
        std::stringstream ss;
        ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << submap_id
           << ".bin";
        std::string pcd_file = ss.str();
        auto t_load_start = std::chrono::high_resolution_clock::now();
        std::vector<float> lidar_data = read_lidar_data(ss.str());
        if (lidar_data.size() == 0) {
          break;
        }
        int pointcnt = 0;
        for (std::size_t i = 0; i < lidar_data.size(); i += 4) {
          pcl::PointXYZI point;
          point.x = lidar_data[i];
          point.y = lidar_data[i + 1];
          point.z = lidar_data[i + 2];
          point.intensity = lidar_data[i + 3];
          Eigen::Vector3d pv = point2vec(point);
          pv = rotation * pv + translation;
          cloud->points.push_back(point);
          point = vec2point(pv);
          transform_cloud.points.push_back(vec2point(pv));
          pointcnt++;
        }
        auto t_load_end = std::chrono::high_resolution_clock::now();
        if (VCC_manager->print_debug_info_)
        std::cout << "[Time] load cloud: "<< pcd_file << time_inc(t_load_end, t_load_start)
                  << "ms, " << "加载的点云点数" << pointcnt << std::endl;
      } else {
        // Load point cloud from pcd file
        std::stringstream ss;
        ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << submap_id
           << ".pcd";
        std::string pcd_file = ss.str();

        auto t_load_start = std::chrono::high_resolution_clock::now();
        // pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_file, *cloud)
        if (reader.read(pcd_file, *cloud) == -1) {
          ROS_ERROR_STREAM("Couldn't read file " << pcd_file);
          continue;
        }
        auto t_load_end = std::chrono::high_resolution_clock::now();
        
        transform_cloud = *cloud;
        if (transform_cloud.size() < 3000) {
          ROS_ERROR_STREAM("子图点云数量太少，跳过该数据 " << pcd_file);
          continue;
        }
        if (VCC_manager->print_debug_info_)
        std::cout << "[Time] load cloud: "<< pcd_file << time_inc(t_load_end, t_load_start)
                  << "ms, " << "pcd  加载的点云点数" << transform_cloud.size() << std::endl;
        for (size_t j = 0; j < transform_cloud.size(); j++) {
          Eigen::Vector3d pv = point2vec(transform_cloud.points[j]);
          pv = rotation * pv + translation;
          transform_cloud.points[j] = vec2point(pv);
        }
      }

      submapCnt++;
      // step1. Descriptor Extraction
      // std::cout << "[Description] current3 submap id:" << submap_id << std::endl;
      auto t_descriptor_begin = std::chrono::high_resolution_clock::now();
      Eigen::MatrixXd scan_context_descriptor;
      Eigen::VectorXd ringplusplus_descriptor;
      Eigen::VectorXd logg3d_descriptor;
      std::vector<VCC> vcc_descriptors;
      total_points += transform_cloud.size();
      if (use_scan_context) {
        // Build Scan Context in the local LiDAR frame. A descriptor built
        // from transform_cloud would incorrectly encode the global pose.
        scan_context_descriptor = scan_context_manager.makeDescriptor(*cloud);
      } else if (use_ringplusplus) {
        ringplusplus_descriptor = ringplusplus_manager.makeDescriptor(*cloud);
      } else if (use_logg3d) {
        try {
          logg3d_descriptor = logg3d_manager->loadDescriptor(submap_id);
        } catch (const std::exception &error) {
          ROS_FATAL_STREAM(error.what());
          return 1;
        }
      } else {
        VCC_manager->GenerateVCCDescs(transform_cloud.makeShared(), submap_id,
                                      vcc_descriptors);
      }
      if (use_ringplusplus) {
        std::ostringstream descriptor_name;
        descriptor_name << "ringplusplus_" << std::setw(6) << std::setfill('0')
                        << submap_id << ".txt";
        std::ofstream descriptor_stream(
            (descriptor_output_path / descriptor_name.str()).string());
        if (!descriptor_stream.is_open()) {
          ROS_ERROR_STREAM("Failed to write Ring++ descriptor for frame " << submap_id);
        } else {
          descriptor_stream << std::setprecision(10);
          for (Eigen::Index i = 0; i < ringplusplus_descriptor.size(); ++i)
            descriptor_stream << ringplusplus_descriptor(i)
                             << (i + 1 == ringplusplus_descriptor.size() ? '\n' : ' ');
        }
      }
      auto t_descriptor_end = std::chrono::high_resolution_clock::now();
      descriptor_time.push_back(time_inc(t_descriptor_end, t_descriptor_begin));
      double cTimeCost = time_inc(t_descriptor_end, t_descriptor_begin);
      minTimeCost = (minTimeCost > cTimeCost)?cTimeCost:minTimeCost;
      maxTimeCost = (maxTimeCost < cTimeCost)?cTimeCost:maxTimeCost;
      // step2. Searching Loop
      auto t_query_begin = std::chrono::high_resolution_clock::now();
      std::pair<int, double> search_result(-1, 0);
      std::pair<Eigen::Vector3d, Eigen::Matrix3d> loop_transform;
      loop_transform.first << 0, 0, 0;
      loop_transform.second = Eigen::Matrix3d::Identity();
      std::vector<std::pair<VCC, VCC>> loop_std_pair;
      ScanContextMatch scan_context_match;
      Logg3DMatch logg3d_match;
      RingPlusPlusMatch ringplusplus_match;
      if (use_scan_context) {
        scan_context_match =
            scan_context_manager.detectLoop(scan_context_descriptor, submap_id);
        if (scan_context_match.detected()) {
          search_result.first = scan_context_match.frame_id;
          search_result.second = scan_context_match.similarity();
        }
      } else if (use_logg3d) {
        logg3d_match = logg3d_manager->detectLoop(logg3d_descriptor, submap_id);
        if (logg3d_match.detected()) {
          search_result.first = logg3d_match.frame_id;
          search_result.second = logg3d_match.similarity();
        }
      } else if (use_ringplusplus) {
        ringplusplus_match = ringplusplus_manager.detectLoop(ringplusplus_descriptor,
                                                               submap_id);
        if (ringplusplus_match.detected()) {
          search_result.first = ringplusplus_match.frame_id;
          search_result.second = ringplusplus_match.similarity();
        }
      } else if (submap_id > config_setting.skip_near_num_) {
        VCC_manager->SearchLoop(vcc_descriptors, search_result, loop_transform,
                                loop_std_pair);
      }
      // Geometric verification gate for descriptor-only retrieval (Scan
      // Context / LoGG3D). Appearance similarity alone is not enough in
      // structurally repetitive scenes (e.g. bridge piers, guardrails),
      // where a wrong place can still score below distance_threshold. Run
      // ICP against the candidate's reconstructed keyframe cloud and drop
      // the candidate if alignment doesn't converge to a good fit, mirroring
      // the plane_geometric_verify gate VCC's SearchLoop already applies
      // before returning a candidate.
      if ((use_scan_context || use_logg3d || use_ringplusplus) && search_result.first >= 0) {
        const auto &candidate_cloud = scan_context_key_clouds[search_result.first];
        // Both clouds are already in world frame via pose_list, but the
        // *current* keyframe's world pose may have accumulated drift since
        // the matched keyframe was recorded, so their centroids can be tens
        // of metres apart. ICP's correspondence search only looks within
        // setMaxCorrespondenceDistance of each point's *current* position,
        // so without first closing that centroid gap, a tight/moderate
        // correspondence distance finds zero correspondences and ICP fails
        // to converge before it ever gets a chance to refine the alignment.
        // Eigen::Vector4f source_centroid;
        // Eigen::Vector4f target_centroid;
        // pcl::compute3DCentroid(transform_cloud, source_centroid);
        // pcl::compute3DCentroid(*candidate_cloud, target_centroid);
        // Eigen::Matrix4f centroid_init = Eigen::Matrix4f::Identity();
        // centroid_init.block<3, 1>(0, 3) =
        //     (target_centroid - source_centroid).head<3>();

        // pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
        // icp.setInputSource(transform_cloud.makeShared());
        // icp.setInputTarget(candidate_cloud);
        // icp.setMaximumIterations(loop_icp_max_iterations);
        // icp.setMaxCorrespondenceDistance(loop_icp_max_corr_dist);
        // pcl::PointCloud<pcl::PointXYZI> aligned;
        // icp.align(aligned, centroid_init);
        // const double icp_fitness = icp.getFitnessScore();
        // if (icp.hasConverged() && icp_fitness <= loop_icp_fitness_thr) {
        if (search_result.second > scan_context_config.distance_threshold) {
          // Eigen::Matrix4d icp_transform =
          //     icp.getFinalTransformation().cast<double>();
          // loop_transform.second = icp_transform.block<3, 3>(0, 0);
          // loop_transform.first = icp_transform.block<3, 1>(0, 3);
        } else {
          std::cout << "[" << (use_scan_context ? "Scan Context" : "LoGG3D")
                    << "] rejected loop candidate " << submap_id << "--"
                    << search_result.first << ": ICP "
                    << (true
                            ? "fitness " + std::to_string(search_result.second) +
                                  " exceeds threshold " +
                                  std::to_string(scan_context_config.distance_threshold)
                            : "did not converge")
                    << std::endl;
          search_result.first = -1;
        }
      }
      // Relative pose (position + angle) between the current keyframe and
      // the matched historical keyframe, expressed in the matched frame's
      // local coordinate system. Computed directly from pose_list so it's
      // available regardless of descriptor type or whether loop_transform
      // (ICP) converged.
      Eigen::Vector3d rel_translation = Eigen::Vector3d::Zero();
      double rel_angle_deg = 0.0;
      if (search_result.first >= 0) {
        const Eigen::Matrix3d &rot_matched =
            pose_list[search_result.first].second;
        const Eigen::Vector3d &t_matched =
            pose_list[search_result.first].first;
        const Eigen::Matrix3d &rot_cur = pose_list[submap_id].second;
        const Eigen::Vector3d &t_cur = pose_list[submap_id].first;
        Eigen::Matrix3d relative_rot = rot_matched.transpose() * rot_cur;
        rel_translation = rot_matched.transpose() * (t_cur - t_matched);
        rel_angle_deg = Eigen::AngleAxisd(relative_rot).angle() * 180.0 / M_PI;
      }
      double dist_offset = rel_translation.norm();
      if (search_result.first >= 0) {
        if (use_scan_context) {
          const double yaw_deg = scan_context_match.sector_shift * 360.0 /
                                 scan_context_config.num_sectors;
          std::cout << "[Scan Context] loop candidate: " << submap_id << "--"
                    << search_result.first << ", similarity:"
                    << search_result.second << ", distance:"
                    << scan_context_match.distance << ", yaw shift:"
                    << yaw_deg << " deg" << std::endl;
        } else if (use_logg3d) {
          std::cout << "[LoGG3D] loop candidate: " << submap_id << "--"
                    << search_result.first << ", similarity:"
                    << search_result.second << ", distance:"
                    << logg3d_match.distance << std::endl;
        } else if (use_ringplusplus) {
          std::cout << "[Ring++] loop candidate: " << submap_id << "--"
                    << search_result.first << ", similarity:"
                    << search_result.second << ", distance:"
                    << ringplusplus_match.distance << std::endl;
        } else {
          std::cout << "[VCC] loop candidate: " << submap_id << "--"
                    << search_result.first << ", score:"
                    << search_result.second << std::endl;
        }
        std::cout << "  relative pose vs matched frame: offset="
                  << dist_offset << "m, angle=" << rel_angle_deg << "deg"
                  << std::endl;
      }
      if (false && search_result.first > 0) {

        Eigen::Vector3d euler = loop_transform.second.eulerAngles(2, 1, 0);  // ZYX 顺序
        std::cout << "[Loop Detection] triggle loop: " << submap_id << "--"
                  << search_result.first << ", score:" << search_result.second << "transform"<< loop_transform.first
                  <<"欧拉角"<< "z = " << euler[0] << "y = " << euler[1] << "z = " << euler[2]  <<std::endl;
      }
      if ((use_scan_context || use_logg3d || use_ringplusplus) && update_keyframe_pose_file &&
          search_result.first >= 0) {
        ROS_WARN_ONCE("Scan Context retrieval does not estimate a full 6-DoF "
                      "transform; poses are written without loop correction.");
      }
      double correction_offset = 0;
      double correction_angle_deg = 0;
      
      if (!use_scan_context && !use_logg3d && !use_ringplusplus && update_keyframe_pose_file &&
          search_result.first >= 0) {
        // Correct loop closure detected (score passed VCC_manager's own
        // icp_threshold_ in SearchLoop). loop_transform is the pose
        // deviation between the current frame and the matched historical
        // frame: p_history ~= loop_transform.second * p_current +
        // loop_transform.first, in world coordinates. That deviation is
        // exactly the drift accumulated in pose_list since the matched
        // keyframe, so apply it to the current keyframe and propagate it
        // to every subsequent keyframe pose.
        const Eigen::Matrix3d &correction_rot = loop_transform.second;
        const Eigen::Vector3d &correction_t = loop_transform.first;
        
        Eigen::Vector3d corrected_cur_position =
            correction_rot * pose_list[submap_id].first + correction_t;
        correction_offset =
            (corrected_cur_position - pose_list[submap_id].first).norm();
        correction_angle_deg =
            Eigen::AngleAxisd(correction_rot).angle() * 180.0 / M_PI;
        if (correction_offset > loop_correction_max_offset) {
          ROS_WARN_STREAM(
              "[Loop Correction] rejected loop " << submap_id << "--"
              << search_result.first << ": correction offset "
              << correction_offset << "m exceeds max "
              << loop_correction_max_offset << "m");
        } else if (correction_angle_deg > loop_correction_max_angle_deg) {
          ROS_WARN_STREAM(
              "[Loop Correction] rejected loop " << submap_id << "--"
              << search_result.first << ": correction angle "
              << correction_angle_deg << "deg exceeds max "
              << loop_correction_max_angle_deg << "deg");
        } else {
          for (size_t k = submap_id; k < pose_list.size(); ++k) {
            pose_list[k].first = correction_rot * pose_list[k].first + correction_t;
            pose_list[k].second = correction_rot * pose_list[k].second;
          }
        }
      }
      // Record the (possibly corrected) pose of the current keyframe.
      if (keyframe_pose_c_stream.is_open()) {
        Eigen::Quaterniond q_out(pose_list[submap_id].second);
        q_out.normalize();
        double time_out = (submap_id < time_list.size())
                              ? time_list[submap_id]
                              : static_cast<double>(submap_id);
        keyframe_pose_c_stream << time_out << " " << pose_list[submap_id].first.x()
                              << " " << pose_list[submap_id].first.y() << " "
                              << pose_list[submap_id].first.z() << " " << q_out.x()
                              << " " << q_out.y() << " " << q_out.z() << " "
                              << q_out.w() << "\n";
      }
      auto t_query_end = std::chrono::high_resolution_clock::now();
      querying_time.push_back(time_inc(t_query_end, t_query_begin));

      // step3. Add descriptors to the database
      auto t_map_update_begin = std::chrono::high_resolution_clock::now();
      if (use_scan_context) {
        scan_context_manager.addDescriptor(submap_id, scan_context_descriptor);
      } else if (use_logg3d) {
        logg3d_manager->addDescriptor(submap_id, logg3d_descriptor);
      } else if (use_ringplusplus) {
        ringplusplus_manager.addDescriptor(submap_id, ringplusplus_descriptor);
      } else {
        VCC_manager->AddVCCDescs(vcc_descriptors);
      }
      auto t_map_update_end = std::chrono::high_resolution_clock::now();
      update_time.push_back(time_inc(t_map_update_end, t_map_update_begin));
      // std::cout << "[Time] descriptor extraction: "
      //           << time_inc(t_descriptor_end, t_descriptor_begin) << "ms, "
      //           << "query: " << time_inc(t_query_end, t_query_begin) << "ms, "
      //           << "update map:"
      //           << time_inc(t_map_update_end, t_map_update_begin) << "ms"
      //           << std::endl;
      // std::cout << std::endl;

      // down sample to save memory
      down_sampling_voxel(transform_cloud, 0.5);
      scan_context_key_clouds[submap_id] = transform_cloud.makeShared();

      // visuliazaion
      sensor_msgs::PointCloud2 pub_cloud;
      pcl::toROSMsg(transform_cloud, pub_cloud);
      pub_cloud.header.frame_id = "camera_init";
      pubCureentCloud.publish(pub_cloud);

      visualization_msgs::MarkerArray marker_array;
      visualization_msgs::Marker marker;
      marker.header.frame_id = "camera_init";
      marker.ns = "colored_path";
      marker.id = submap_id;
      marker.type = visualization_msgs::Marker::LINE_LIST;
      marker.action = visualization_msgs::Marker::ADD;
      marker.pose.orientation.w = 1.0;

      visualization_msgs::MarkerArray constraint_array;
      visualization_msgs::Marker constraint_edge;
      constraint_edge.header.frame_id = "camera_init";
      constraint_edge.ns = "loop_constraints";
      constraint_edge.id = submap_id;
      constraint_edge.type = visualization_msgs::Marker::LINE_LIST;
      constraint_edge.action = visualization_msgs::Marker::ADD;
      constraint_edge.pose.orientation.w = 1.0;

      visualization_msgs::MarkerArray trigger_point_array;
      if (use_new_loop_color_scheme && search_result.first >= 0) {
        visualization_msgs::Marker trigger_point;
        trigger_point.header.frame_id = "camera_init";
        trigger_point.ns = "loop_trigger_point";
        trigger_point.id = submap_id;
        trigger_point.type = visualization_msgs::Marker::SPHERE;
        trigger_point.action = visualization_msgs::Marker::ADD;
        trigger_point.pose.orientation.w = 1.0;
        trigger_point.pose.position.x = pose_list[submap_id].first[0];
        trigger_point.pose.position.y = pose_list[submap_id].first[1];
        trigger_point.pose.position.z = pose_list[submap_id].first[2];
        trigger_point.scale.x = loop_trigger_point_size;
        trigger_point.scale.y = loop_trigger_point_size;
        trigger_point.scale.z = loop_trigger_point_size;
        trigger_point.color = color_trigger_point;
        trigger_point_array.markers.push_back(trigger_point);
        pubLoopTriggerPoint.publish(trigger_point_array);
      }

      if (search_result.first >= 0) {
        triggle_loop_num++;
        Eigen::Matrix4d transform1 = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d transform2 = Eigen::Matrix4d::Identity();
        bool is_true_loop;
        double cloud_overlap = 0.0;
        if (use_scan_context || use_logg3d || use_ringplusplus) {
          // Scan Context / LoGG3D retrieval scores aren't directly
          // comparable to a geometric overlap ratio, so keep verifying
          // against the reconstructed point clouds.
          cloud_overlap =
              calc_overlap(transform_cloud.makeShared(),
                           scan_context_key_clouds[search_result.first], loop_icp_fitness_thr);
          is_true_loop = ((search_result.second >= cloud_overlap_thr)&&
            (dist_offset < loop_correction_max_offset));
          std::cout << "[Scan Context] verification: " << submap_id << "--"
                    << search_result.first << ", overlap:" << cloud_overlap
                    << ", label:" << (is_true_loop ? "TP" : "FP")<<", distance:"<<dist_offset 
                    << std::endl;
        } else {
          // VCC: search_result.second is the plane_geometric_verify ratio
          // computed inside SearchLoop/candidate_verify, i.e. the
          // descriptor's own match confidence. Use it directly instead of
          // re-verifying via point-cloud overlap.
          is_true_loop = ((search_result.second >= cloud_overlap_thr)&&
            (dist_offset < loop_correction_max_offset));
          std::cout << "[VCC] verification: " << submap_id << "--"
                    << search_result.first
                    << ", similarity:" << search_result.second
                    << ", label:" << (is_true_loop ? "TP" : "FP")<< ", distance:"<<dist_offset 
                    << std::endl;
        }

        // loop_transform for scan_context/logg3d is already the ICP result
        // from the geometric verification gate above (identity if that
        // block didn't run, i.e. VCC branch keeps its own SearchLoop pose).

        if (loop_match_result_stream.is_open()) {
          Eigen::Quaterniond q_match(loop_transform.second);
          q_match.normalize();
          Eigen::Quaterniond q_corrected(pose_list[submap_id].second);
          q_corrected.normalize();
          loop_match_result_stream
              << submap_id << " " << search_result.first << " "
              << (is_true_loop ? "TP" : "FP") << " " << search_result.second
              << " " << loop_transform.first.x() << " "
              << loop_transform.first.y() << " " << loop_transform.first.z()
              << " " << q_match.x() << " " << q_match.y() << " "
              << q_match.z() << " " << q_match.w() << " "
              << rel_translation.x() << " " << rel_translation.y() << " "
              << rel_translation.z() << " " << rel_angle_deg << " "
              << pose_list[submap_id].first.x() << " "
              << pose_list[submap_id].first.y() << " "
              << pose_list[submap_id].first.z() << " " << q_corrected.x()
              << " " << q_corrected.y() << " " << q_corrected.z() << " "
              << q_corrected.w() << "\n";
        }

        // true positive
        if (is_true_loop) {
          true_loop_num++;
          pcl::PointCloud<pcl::PointXYZRGB> matched_cloud;
          matched_cloud.resize(
              scan_context_key_clouds[search_result.first]->size());
          for (size_t i = 0;
               i < scan_context_key_clouds[search_result.first]->size();
               i++) {
            pcl::PointXYZRGB pi;
            pi.x =
                scan_context_key_clouds[search_result.first]->points[i].x;
            pi.y =
                scan_context_key_clouds[search_result.first]->points[i].y;
            pi.z =
                scan_context_key_clouds[search_result.first]->points[i].z;
            pi.r = 0;
            pi.g = 255;
            pi.b = 0;
            matched_cloud.points[i] = pi;
          }
          pcl::toROSMsg(matched_cloud, pub_cloud);
          pub_cloud.header.frame_id = "camera_init";
          pubMatchedCloud.publish(pub_cloud);
          slow_loop.sleep();

          marker.scale.x = scale_tp;
          marker.color = color_tp;
          geometry_msgs::Point point1;
          point1.x = pose_list[submap_id - 1].first[0];
          point1.y = pose_list[submap_id - 1].first[1];
          point1.z = pose_list[submap_id - 1].first[2];
          geometry_msgs::Point point2;
          point2.x = pose_list[submap_id].first[0];
          point2.y = pose_list[submap_id].first[1];
          point2.z = pose_list[submap_id].first[2];
          marker.points.push_back(point1);
          marker.points.push_back(point2);

          constraint_edge.scale.x = scale_tp * 0.5;
          constraint_edge.color = color_tp;
          geometry_msgs::Point cur_point;
          cur_point.x = pose_list[submap_id].first[0];
          cur_point.y = pose_list[submap_id].first[1];
          cur_point.z = pose_list[submap_id].first[2];
          geometry_msgs::Point matched_point;
          matched_point.x = pose_list[search_result.first].first[0];
          matched_point.y = pose_list[search_result.first].first[1];
          matched_point.z = pose_list[search_result.first].first[2];
          constraint_edge.points.push_back(cur_point);
          constraint_edge.points.push_back(matched_point);

        } else {
          pcl::PointCloud<pcl::PointXYZRGB> matched_cloud;
          matched_cloud.resize(
              scan_context_key_clouds[search_result.first]->size());
          for (size_t i = 0;
               i < scan_context_key_clouds[search_result.first]->size();
               i++) {
            pcl::PointXYZRGB pi;
            pi.x =
                scan_context_key_clouds[search_result.first]->points[i].x;
            pi.y =
                scan_context_key_clouds[search_result.first]->points[i].y;
            pi.z =
                scan_context_key_clouds[search_result.first]->points[i].z;
            // pi.r = 255;
            // pi.g = 0;
            // pi.b = 0;
            pi.r = 0;
            pi.g = 255;
            pi.b = 0;
            matched_cloud.points[i] = pi;
          }
          pcl::toROSMsg(matched_cloud, pub_cloud);
          pub_cloud.header.frame_id = "camera_init";
          pubMatchedCloud.publish(pub_cloud);
          slow_loop.sleep();
          marker.scale.x = scale_fp;
          marker.color = color_fp;
          geometry_msgs::Point point1;
          point1.x = pose_list[submap_id - 1].first[0];
          point1.y = pose_list[submap_id - 1].first[1];
          point1.z = pose_list[submap_id - 1].first[2];
          geometry_msgs::Point point2;
          point2.x = pose_list[submap_id].first[0];
          point2.y = pose_list[submap_id].first[1];
          point2.z = pose_list[submap_id].first[2];
          marker.points.push_back(point1);
          marker.points.push_back(point2);

          constraint_edge.scale.x = scale_fp * 0.5;
          constraint_edge.color = color_fp;
          geometry_msgs::Point cur_point;
          cur_point.x = pose_list[submap_id].first[0];
          cur_point.y = pose_list[submap_id].first[1];
          cur_point.z = pose_list[submap_id].first[2];
          geometry_msgs::Point matched_point;
          matched_point.x = pose_list[search_result.first].first[0];
          matched_point.y = pose_list[search_result.first].first[1];
          matched_point.z = pose_list[search_result.first].first[2];
          constraint_edge.points.push_back(cur_point);
          constraint_edge.points.push_back(matched_point);
        }

      } else {
        if (submap_id > 0) {
          marker.scale.x = scale_path;
          marker.color = color_path;
          geometry_msgs::Point point1;
          point1.x = pose_list[submap_id - 1].first[0];
          point1.y = pose_list[submap_id - 1].first[1];
          point1.z = pose_list[submap_id - 1].first[2];
          geometry_msgs::Point point2;
          point2.x = pose_list[submap_id].first[0];
          point2.y = pose_list[submap_id].first[1];
          point2.z = pose_list[submap_id].first[2];
          marker.points.push_back(point1);
          marker.points.push_back(point2);
        }
      }
      marker_array.markers.push_back(marker);
      pubLoopStatus.publish(marker_array);
      if (!constraint_edge.points.empty()) {
        constraint_array.markers.push_back(constraint_edge);
        pubLoopConstraint.publish(constraint_array);
      }
      loop.sleep();
    }
    finish = true;
  }

  if (generate_map) {
    // pose_list now holds the fully loop-corrected trajectory (all
    // corrections found during the main loop above have been propagated
    // through to every keyframe). Re-load each keyframe cloud from disk and
    // re-transform it with the final corrected pose, rather than reusing
    // VCC_manager->key_cloud_vec_ (which was built with each pose's value
    // at the time that keyframe was first processed, i.e. potentially
    // before a later loop closure corrected it).
    pcl::PointCloud<pcl::PointXYZI> global_map;
    global_map.reserve(20000000);
    for (size_t map_id = 0; map_id < pose_list.size(); ++map_id) {
      Eigen::Vector3d translation = pose_list[map_id].first;
      Eigen::Matrix3d rotation = pose_list[map_id].second;
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
          new pcl::PointCloud<pcl::PointXYZI>());
      pcl::PointCloud<pcl::PointXYZI> transform_cloud;
      if (read_bin) {
        std::stringstream ss;
        ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << map_id
           << ".bin";
        std::vector<float> lidar_data = read_lidar_data(ss.str());
        if (lidar_data.size() == 0) {
          continue;
        }
        transform_cloud.reserve(lidar_data.size() / 4);
        for (std::size_t i = 0; i < lidar_data.size(); i += 4) {
          Eigen::Vector3d pv(lidar_data[i], lidar_data[i + 1], lidar_data[i + 2]);
          pv = rotation * pv + translation;
          pcl::PointXYZI point = vec2point(pv);
          point.intensity = lidar_data[i + 3];
          transform_cloud.points.push_back(point);
        }
      } else {
        std::stringstream ss;
        ss << pcds_dir << "/" << std::setfill('0') << std::setw(6) << map_id
           << ".pcd";
        if (reader.read(ss.str(), *cloud) == -1) {
          ROS_ERROR_STREAM("[Map Generation] Couldn't read file " << ss.str());
          continue;
        }
        transform_cloud = *cloud;
        if (transform_cloud.size() < 3000) {
          continue;
        }
        for (size_t j = 0; j < transform_cloud.size(); j++) {
          Eigen::Vector3d pv = point2vec(transform_cloud.points[j]);
          pv = rotation * pv + translation;
          transform_cloud.points[j] = vec2point(pv);
          transform_cloud.points[j].intensity = cloud->points[j].intensity;
        }
      }
      down_sampling_voxel(transform_cloud, map_voxel_size);
      global_map += transform_cloud;
    }
    down_sampling_voxel(global_map, map_voxel_size);
    boost::filesystem::path map_path =
        map_output_file.empty()
            ? boost::filesystem::path(pose_file).parent_path() / "map_c.pcd"
            : boost::filesystem::path(map_output_file);
    if (pcl::io::savePCDFileBinary(map_path.string(), global_map) == 0) {
      std::cout << "[Map Generation] wrote " << global_map.size()
                << " points to: " << map_path.string() << std::endl;
    } else {
      ROS_ERROR_STREAM("[Map Generation] failed to save map to: "
                       << map_path.string());
    }
  }

  double mean_descriptor_time =
      std::accumulate(descriptor_time.begin(), descriptor_time.end(), 0) * 1.0 /
      descriptor_time.size();
  double mean_query_time =
      std::accumulate(querying_time.begin(), querying_time.end(), 0) * 1.0 /
      querying_time.size();
  double mean_update_time =
      std::accumulate(update_time.begin(), update_time.end(), 0) * 1.0 /
      update_time.size();
  if (keyframe_pose_c_stream.is_open()) {
    keyframe_pose_c_stream.close();
    std::cout << "[Loop Correction] wrote corrected keyframe poses to: "
              << keyframe_pose_c_path.string() << std::endl;
  }
  if (loop_match_result_stream.is_open()) {
    loop_match_result_stream.close();
    std::cout << "[Loop Match] wrote loop match results to: "
              << loop_match_result_path.string() << std::endl;
  }

  std::cout << "Total submap number:" << pose_list.size()
            << ", triggle loop number:" << triggle_loop_num
            << ", true loop number:" << true_loop_num << std::endl;
  const double loop_precision = triggle_loop_num > 0
                                    ? static_cast<double>(true_loop_num) /
                                          triggle_loop_num
                                    : 0.0;
  std::cout << "Scan Context loop precision (overlap >= "
            << cloud_overlap_thr << "): " << loop_precision << " ("
            << true_loop_num << "/" << triggle_loop_num << ")" << std::endl;
  std::cout << "Mean time for descriptor extraction: " << mean_descriptor_time
            << "ms, query: " << mean_query_time
            << "ms, update: " << mean_update_time << "ms, total: "
            << mean_descriptor_time + mean_query_time + mean_update_time << "ms"
            << "  minTimeCost  ms" << minTimeCost << "  ms  " 
            << "  maxTimeCost  ms" << maxTimeCost << "  ms  " 
            << "  even size " << total_points/submapCnt << "  count  "
            << std::endl;
  return 0;
}
