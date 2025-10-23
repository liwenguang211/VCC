#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <boost/filesystem.hpp>

#include "include/VCC.h"
#include "include/utils.h"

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

int main(int argc, char **argv) {
  ros::init(argc, argv, "VCC_place_recognition");
  ros::NodeHandle nh;
  std::string setting_path = "";
  std::string pcds_dir = "";
  std::string pose_file = "";
  std::string result_file = "";
  double cloud_overlap_thr = 0.5;
  bool calc_gt_enable = false;
  bool read_bin = true;
  bool drawVccPair = false;
  int vccCurn;
  int vccPren;
  nh.param<double>("cloud_overlap_thr", cloud_overlap_thr, 0.5);
  nh.param<std::string>("setting_path", setting_path, "");
  nh.param<std::string>("pcds_dir", pcds_dir, "");
  nh.param<std::string>("pose_file", pose_file, "");
  nh.param<bool>("read_bin", read_bin, true);
  nh.param<bool>("draw_circle_pair", drawVccPair, false);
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
  ros::Publisher pubVCC =
      nh.advertise<visualization_msgs::MarkerArray>("descriptor_line", 100000);
  ros::Publisher pubVCC2 =
      nh.advertise<visualization_msgs::MarkerArray>("descriptor_line2", 100000);

  ros::Publisher pubLoadeddPose =
nh.advertise<nav_msgs::Odometry>("/loaded_matched_pose", 100);

  std_msgs::ColorRGBA color_tp;
  std_msgs::ColorRGBA color_fp;
  std_msgs::ColorRGBA color_path;
  double scale_tp = 4.0;
  double scale_fp = 5.0;
  double scale_path = 3.0;
  color_tp.a = 1.0;
  color_tp.r = 0.0 / 255.0;
  color_tp.g = 255.0 / 255.0;
  color_tp.b = 0.0 / 255.0;

  color_fp.a = 1.0;
  color_fp.r = 1.0;
  color_fp.g = 0.0;
  color_fp.b = 0.0;

  color_path.a = 0.8;
  color_path.r = 255.0 / 255.0;
  color_path.g = 255.0 / 255.0;
  color_path.b = 255.0 / 255.0;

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
  VCC_manager->print_debug_info_ = true;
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
      t_load_end = std::chrono::high_resolution_clock::now();
      
      transform_cloud = *cloud;
      if (transform_cloud.size() < 3000) {
        ROS_ERROR_STREAM("子图点云数量太少，跳过该数据 " << pcd_file);
      }
      for (size_t j = 0; j < transform_cloud.size(); j++) {
        Eigen::Vector3d pv = point2vec(transform_cloud.points[j]);
        pv = rotation * pv + translation;
        transform_cloud.points[j] = vec2point(pv);
      }
    }
    std::cout << "[Description] current  submap id:" << submap_id << std::endl;
    auto t_descriptor_begin = std::chrono::high_resolution_clock::now();
    std::vector<VCC> VCCs_vec1;
    VCC_manager->GenerateVCCDescs(transform_cloud.makeShared(), submap_id,
                                  VCCs_vec1);
    auto t_descriptor_end = std::chrono::high_resolution_clock::now();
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
      pi.r = 0;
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
        transform_cloud.points.push_back(vec2point(pv));
        pointcnt++;
      }
      t_load_end = std::chrono::high_resolution_clock::now();
    } else {
      // pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_file, *cloud)
      if (reader.read(pcd_file, *cloud) == -1) {
        ROS_ERROR_STREAM("Couldn't read file " << pcd_file);
      }
      t_load_end = std::chrono::high_resolution_clock::now();
      
      transform_cloud = *cloud;
      if (transform_cloud.size() < 3000) {
        ROS_ERROR_STREAM("子图点云数量太少，跳过该数据 " << pcd_file);
      }
      for (size_t j = 0; j < transform_cloud.size(); j++) {
        Eigen::Vector3d pv = point2vec(transform_cloud.points[j]);
        pv = rotation * pv + translation;
        transform_cloud.points[j] = vec2point(pv);
      }
    }
    std::cout << "[Description] current2 submap id:" << submap_id << std::endl;
    t_descriptor_begin = std::chrono::high_resolution_clock::now();
    std::vector<VCC> VCCs_vecPre;
    VCC_manager->GenerateVCCDescs(transform_cloud.makeShared(), submap_id,
                                  VCCs_vecPre);
    t_descriptor_end = std::chrono::high_resolution_clock::now();
    std::cout << "[Time] load cloud: "<< pcd_file << time_inc(t_load_end, t_load_start)
              << "ms, " << "加载的点云点数" << transform_cloud.size() 
              << " VCC 描述子计算时间 " << time_inc(t_descriptor_end, t_descriptor_begin)<<std::endl;
    // 显示点云2数据
    sensor_msgs::PointCloud2 pub_cloud2;
    matched_cloud.clear();
    down_sampling_voxel(transform_cloud, 0.5);
    matched_cloud.resize(transform_cloud.size());
    for (size_t i = 0; i < transform_cloud.size(); i++) {
      pcl::PointXYZRGB pi;
      pi.x = transform_cloud.points[i].x;
      pi.y = transform_cloud.points[i].y;
      pi.z = transform_cloud.points[i].z;
      pi.r = 255;
      pi.g = 255;
      pi.b = 255;
      matched_cloud.points[i] = pi;
    }
    pcl::toROSMsg(matched_cloud, pub_cloud2);
    pub_cloud2.header.frame_id = "camera_init";
    // 显示VCC2 描述子
    std_msgs::ColorRGBA color_2;
    color_2.a = 1.0;
    color_2.r = 1;
    color_2.g = 1;
    color_2.b = 1;
    sensor_msgs::PointCloud2 pub_keyP2;
    key_points_cloud.clear();
    for (auto var : VCC_manager->history_binary_list_.back()) {
      pcl::PointXYZRGB pi;
      pi.x = var.location_[0];
      pi.y = var.location_[1];
      pi.z = var.location_[2];
      pi.r = 255;
      pi.g = 255;
      pi.b = 255;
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
      publish_vcc_rgb(VCCs_vec1, pubVCC, color_1);
      pubCurrentBinary.publish(pub_keyP1);
      pubLoadeddPose.publish(kyfp1);

      pubMatchedCloud.publish(pub_cloud2);
      publish_vcc_rgb(VCCs_vecPre, pubVCC2, color_2);
      pubMatchedBinary.publish(pub_keyP2);
      pubLoadeddPose.publish(kyfp2);
      }
    }
  }
  
  float  minTimeCost = 65535;
  float maxTimeCost = 0;
  float evenTimeCost = 0;
  int total_points = 0;
  float submapCnt = 0;
  size_t submap_id;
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
        // std::cout << "[Time] load cloud: "<< pcd_file << time_inc(t_load_end, t_load_start)
        //           << "ms, " << "加载的点云点数" << transform_cloud.size() << std::endl;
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
      std::vector<VCC> VCCs_vec;
      total_points += transform_cloud.size();
      VCC_manager->GenerateVCCDescs(transform_cloud.makeShared(), submap_id,
                                    VCCs_vec);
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
      if (submap_id > config_setting.skip_near_num_) {
        if (VCCs_vec.size() == 0) {
          // getchar();
        }
        VCC_manager->SearchLoop(VCCs_vec, search_result, loop_transform,
                                loop_std_pair);
      }
      if (search_result.first > 0) {
        std::cout << "[Loop Detection] triggle loop: " << submap_id << "--"
                  << search_result.first << ", score:" << search_result.second
                  << std::endl;
      }
      auto t_query_end = std::chrono::high_resolution_clock::now();
      querying_time.push_back(time_inc(t_query_end, t_query_begin));

      // step3. Add descriptors to the database
      auto t_map_update_begin = std::chrono::high_resolution_clock::now();
      VCC_manager->AddVCCDescs(VCCs_vec);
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
      VCC_manager->key_cloud_vec_.push_back(transform_cloud.makeShared());

      // visuliazaion
      sensor_msgs::PointCloud2 pub_cloud;
      pcl::toROSMsg(transform_cloud, pub_cloud);
      pub_cloud.header.frame_id = "camera_init";
      pubCureentCloud.publish(pub_cloud);

      pcl::PointCloud<pcl::PointXYZ> key_points_cloud;
      for (auto var : VCC_manager->history_binary_list_.back()) {
        pcl::PointXYZ pi;
        pi.x = var.location_[0];
        pi.y = var.location_[1];
        pi.z = var.location_[2];
        key_points_cloud.push_back(pi);
      }
      pcl::toROSMsg(key_points_cloud, pub_cloud);
      pub_cloud.header.frame_id = "camera_init";
      pubCurrentBinary.publish(pub_cloud);

      visualization_msgs::MarkerArray marker_array;
      visualization_msgs::Marker marker;
      marker.header.frame_id = "camera_init";
      marker.ns = "colored_path";
      marker.id = submap_id;
      marker.type = visualization_msgs::Marker::LINE_LIST;
      marker.action = visualization_msgs::Marker::ADD;
      marker.pose.orientation.w = 1.0;
      if (search_result.first >= 0) {
        triggle_loop_num++;
        Eigen::Matrix4d transform1 = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d transform2 = Eigen::Matrix4d::Identity();
        publish_vcc(loop_std_pair, transform1, transform2, pubVCC);
        slow_loop.sleep();
        double cloud_overlap =
            calc_overlap(transform_cloud.makeShared(),
                         VCC_manager->key_cloud_vec_[search_result.first], 0.5);
        pcl::PointCloud<pcl::PointXYZ> match_key_points_cloud;
        for (auto var :
             VCC_manager->history_binary_list_[search_result.first]) {
          pcl::PointXYZ pi;
          pi.x = var.location_[0];
          pi.y = var.location_[1];
          pi.z = var.location_[2];
          match_key_points_cloud.push_back(pi);
        }
        pcl::toROSMsg(match_key_points_cloud, pub_cloud);
        pub_cloud.header.frame_id = "camera_init";
        pubMatchedBinary.publish(pub_cloud);

        // true positive
        if (cloud_overlap >= cloud_overlap_thr) {
          true_loop_num++;
          pcl::PointCloud<pcl::PointXYZRGB> matched_cloud;
          matched_cloud.resize(
              VCC_manager->key_cloud_vec_[search_result.first]->size());
          for (size_t i = 0;
               i < VCC_manager->key_cloud_vec_[search_result.first]->size();
               i++) {
            pcl::PointXYZRGB pi;
            pi.x =
                VCC_manager->key_cloud_vec_[search_result.first]->points[i].x;
            pi.y =
                VCC_manager->key_cloud_vec_[search_result.first]->points[i].y;
            pi.z =
                VCC_manager->key_cloud_vec_[search_result.first]->points[i].z;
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

        } else {
          pcl::PointCloud<pcl::PointXYZRGB> matched_cloud;
          matched_cloud.resize(
              VCC_manager->key_cloud_vec_[search_result.first]->size());
          for (size_t i = 0;
               i < VCC_manager->key_cloud_vec_[search_result.first]->size();
               i++) {
            pcl::PointXYZRGB pi;
            pi.x =
                VCC_manager->key_cloud_vec_[search_result.first]->points[i].x;
            pi.y =
                VCC_manager->key_cloud_vec_[search_result.first]->points[i].y;
            pi.z =
                VCC_manager->key_cloud_vec_[search_result.first]->points[i].z;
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
          // marker.scale.x = scale_fp;
          // marker.color = color_fp;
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
      loop.sleep();
    }
    finish = true;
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
  std::cout << "Total submap number:" << pose_list.size()
            << ", triggle loop number:" << triggle_loop_num
            << ", true loop number:" << true_loop_num << std::endl;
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