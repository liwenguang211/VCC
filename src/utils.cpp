#include "include/utils.h"
#include <iostream>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <Eigen/Dense>

void load_pose_with_time(
    const std::string& pose_file,
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>>& pose_list,
    std::vector<double>& time_list) {
    
    // 清空输出向量
    time_list.clear();
    pose_list.clear();
    
    // 1. 打开文件并检查
    std::ifstream fin(pose_file);
    if (!fin.is_open()) {
        std::cerr << "Error: Cannot open pose file: " << pose_file << std::endl;
        return;  // 或者抛出异常 std::runtime_error
    }
    
    std::string line;
    Eigen::Matrix<double, 1, 7> temp_matrix;
    int line_number = 0;
    
    // 2. 逐行读取
    while (std::getline(fin, line)) {
        line_number++;
        
        // 跳过空行
        if (line.empty()) continue;
        
        std::istringstream sin(line);
        std::string token;
        int col_index = 0;  // 列索引: 0=时间, 1-3=位置, 4-7=四元数
        
        // 3. 以逗号分割
        while (std::getline(sin, token, ',')) {
            // 跳过空token
            if (token.empty()) {
                col_index++;
                continue;
            }
            
            try {
                double value = std::stod(token);
                
                if (col_index == 0) {
                    // 第一列是时间戳
                    time_list.push_back(value);
                } else if (col_index >= 1 && col_index <= 7) {
                    // 第2-8列是位姿数据
                    temp_matrix[col_index - 1] = value;
                    
                    // 当收集完7个位姿参数时
                    if (col_index == 7) {
                        // 提取位置 (前3个元素)
                        Eigen::Vector3d translation(
                            temp_matrix[0],  // x
                            temp_matrix[1],  // y
                            temp_matrix[2]   // z
                        );
                        
                        // 提取四元数 (后4个元素: w, x, y, z)
                        // 注意: 代码中四元数顺序是 w, x, y, z
                        Eigen::Quaterniond q(
                            temp_matrix[3],  // w
                            temp_matrix[4],  // x
                            temp_matrix[5],  // y
                            temp_matrix[6]   // z
                        );
                        
                        // 构建位姿对
                        pose_list.emplace_back(
                            translation,
                            q.normalized().toRotationMatrix()  // 归一化确保有效旋转矩阵
                        );
                    }
                } else {
                    // 多余列，忽略或警告
                    std::cerr << "Warning: Extra column at line " << line_number 
                              << ", column " << col_index << std::endl;
                }
                
            } catch (const std::exception& e) {
                std::cerr << "Error parsing value at line " << line_number 
                          << ", column " << col_index << ": " << token 
                          << " - " << e.what() << std::endl;
                // 可以选择跳过该行或直接返回
                continue;
            }
            
            col_index++;
        }
        
        // 4. 检查每行数据完整性
        if (col_index < 8) {
            std::cerr << "Warning: Incomplete data at line " << line_number 
                      << " (expected 8 columns, got " << col_index << ")" << std::endl;
        }
    }
    
    // 5. 后处理检查
    if (time_list.size() != pose_list.size()) {
        std::cerr << "Error: Mismatch between time count (" << time_list.size() 
                  << ") and pose count (" << pose_list.size() << ")" << std::endl;
        // 可以根据需要清空数据
        time_list.clear();
        pose_list.clear();
    }
}

void load_cu_pose_with_time(
    const std::string &pose_file,
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> &pose_list,
    std::vector<double> &time_list) {
  time_list.clear();
  pose_list.clear();
  std::ifstream fin(pose_file);
  std::string line;
  Eigen::Matrix<double, 1, 12> temp_matrix;
  while (getline(fin, line)) {
    std::istringstream sin(line);
    std::vector<std::string> Waypoints;
    std::string info;
    int number = 0;
    while (getline(sin, info, ',')) {
      if (number == 0) {
        double time;
        std::stringstream data;
        data << info;
        data >> time;
        time_list.push_back(time);
        number++;
      } else {
        double p;
        std::stringstream data;
        data << info;
        data >> p;
        temp_matrix[number - 1] = p;
        if (number == 12) {
          Eigen::Vector3d translation(temp_matrix[3], temp_matrix[7],
                                      temp_matrix[11]);
          Eigen::Matrix3d rotation;
          rotation << temp_matrix[0], temp_matrix[1], temp_matrix[2],
              temp_matrix[4], temp_matrix[5], temp_matrix[6], temp_matrix[8],
              temp_matrix[9], temp_matrix[10];
          std::pair<Eigen::Vector3d, Eigen::Matrix3d> single_pose;
          single_pose.first = translation;
          single_pose.second = rotation;
          pose_list.push_back(single_pose);
        }
        number++;
      }
    }
  }
}

void load_pose_with_frame(
    const std::string &pose_file,
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> &pose_list,
    std::vector<int> &frame_number_list) {
  frame_number_list.clear();
  pose_list.clear();
  std::ifstream fin(pose_file);
  std::string line;
  Eigen::Matrix<double, 1, 12> temp_matrix;
  while (getline(fin, line)) {
    std::istringstream sin(line);
    std::vector<std::string> Waypoints;
    std::string info;
    int number = 0;
    while (getline(sin, info, ' ')) {
      if (number == 0) {
        int frame_number;
        std::stringstream data;
        data << info;
        data >> frame_number;
        frame_number_list.push_back(frame_number);
        number++;
      } else {
        double p;
        std::stringstream data;
        data << info;
        data >> p;
        temp_matrix[number - 1] = p;
        if (number == 12) {
          Eigen::Vector3d translation(temp_matrix[3], temp_matrix[7],
                                      temp_matrix[11]);
          Eigen::Matrix3d rotation;
          rotation << temp_matrix[0], temp_matrix[1], temp_matrix[2],
              temp_matrix[4], temp_matrix[5], temp_matrix[6], temp_matrix[8],
              temp_matrix[9], temp_matrix[10];
          std::pair<Eigen::Vector3d, Eigen::Matrix3d> single_pose;
          single_pose.first = translation;
          single_pose.second = rotation;
          pose_list.push_back(single_pose);
        }
        number++;
      }
    }
  }
}


void load_evo_pose_with_time(
    const std::string& pose_file,
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>>& pose_list,
    std::vector<double>& time_list) {
    
    // 清空输出
    time_list.clear();
    pose_list.clear();
    
    // 1. 打开文件
    std::ifstream fin(pose_file);
    if (!fin.is_open()) {
        std::cerr << "Error: Cannot open pose file: " << pose_file << std::endl;
        return;
    }
    
    std::cout << "Loading pose file: " << pose_file << std::endl;
    
    std::string line;
    int line_number = 0;
    
    // 2. 逐行读取
    while (std::getline(fin, line)) {
        line_number++;
        
        // 跳过空行
        if (line.empty()) continue;
        
        std::istringstream sin(line);
        std::string token;
        std::vector<double> values;
        // std::cout << "第%d 行: " << line_number <<" contex = "<< line << std::endl;
        // 3. 以空格分割每个token
        while (std::getline(sin, token, ' ')) {
            // 跳过可能的多个空格
            if (token.empty()) continue;
            
            try {
                double value = std::stod(token);
                values.push_back(value);
            } catch (const std::exception& e) {
                std::cerr << "Error parsing value at line " << line_number 
                          << ": '" << token << "' - " << e.what() << std::endl;
                break;  // 跳出当前行处理
            }
        }
        
        // 4. 检查数据完整性
        if (values.size() != 8) {  // 应该是8个值：时间 + 位置(3) + 四元数(4)
            std::cerr << "Warning: Line " << line_number 
                      << " has " << values.size() 
                      << " values (expected 8). Skipping." << std::endl;
            continue;
        }
        
        // 5. 提取时间戳（假设是第一个值）
        time_list.push_back(values[0]);
        
        // 6. 提取位置 (假设是第2-4个值)
        Eigen::Vector3d translation(values[1], values[2], values[3]);
        
        // 7. 提取四元数
        // 根据您的原始代码，索引是 [6,3,4,5]，但通常顺序应该是 [4,5,6,7] 或 [7,4,5,6]
        // 这里采用常见顺序：w, x, y, z
        Eigen::Quaterniond q;
        
        // 假设数据格式是: time x y z qx qy qz qw
        q.x() = values[4];  // qx
        q.y() = values[5];  // qy
        q.z() = values[6];  // qz
        q.w() = values[7];  // qw
        
        // 或者，如果数据格式是: time x y z qw qx qy qz
        // q.w() = values[4];  // qw
        // q.x() = values[5];  // qx
        // q.y() = values[6];  // qy
        // q.z() = values[7];  // qz
        
        // 确保四元数是单位四元数
        q.normalize();
        
        // 8. 构建位姿
        pose_list.emplace_back(translation, q.toRotationMatrix());
        
        // 调试输出
        if (line_number <= 3) {  // 只输出前3行用于调试
            std::cout << "Line " << line_number << ": t=" << values[0] 
                      << ", pos=[" << translation.transpose() << "]"
                      << ", q=[" << q.w() << ", " << q.x() << ", " 
                      << q.y() << ", " << q.z() << "]" << std::endl;
        }
    }
    
    std::cout << "Loaded " << pose_list.size() << " poses from " 
              << line_number << " lines." << std::endl;
    
    // 9. 验证数据一致性
    if (time_list.size() != pose_list.size()) {
        std::cerr << "Error: Time list size (" << time_list.size() 
                  << ") doesn't match pose list size (" 
                  << pose_list.size() << ")" << std::endl;
    }
}

int findPoseIndexUsingTime(std::vector<double> &time_list, double &time) {
  double time_inc = 10000000000;
  int min_index = -1;
  for (size_t i = 0; i < time_list.size(); i++) {
    if (fabs(time_list[i] - time) < time_inc) {
      time_inc = fabs(time_list[i] - time);
      min_index = i;
    }
  }
  return min_index;
}

pcl::PointXYZRGB vec2pointrgb(const Eigen::Vector3d &vec) {
  pcl::PointXYZRGB pi;
  pi.x = vec[0];
  pi.y = vec[1];
  pi.z = vec[2];
  return pi;
}


pcl::PointXYZI vec2point(const Eigen::Vector3d &vec) {
  pcl::PointXYZI pi;
  pi.x = vec[0];
  pi.y = vec[1];
  pi.z = vec[2];
  return pi;
}
// Eigen::Vector3d point2vec(const pcl::PointXYZI &pi) {
//   return Eigen::Vector3d(pi.x, pi.y, pi.z);
// }

Eigen::Vector3d normal2vec(const pcl::PointXYZINormal &pi) {
  Eigen::Vector3d vec(pi.normal_x, pi.normal_y, pi.normal_z);
  return vec;
}

double time_inc(std::chrono::_V2::system_clock::time_point &t_end,
                std::chrono::_V2::system_clock::time_point &t_begin) {
  return std::chrono::duration_cast<std::chrono::duration<double>>(t_end -
                                                                   t_begin)
             .count() *
         1000;
}

double calc_overlap(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud1,
                    const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud2,
                    double dis_threshold) {
  int point_kip = 2;
  double match_num = 0;
  pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr kd_tree(
      new pcl::KdTreeFLANN<pcl::PointXYZI>);
  kd_tree->setInputCloud(cloud2);
  std::vector<int> pointIdxNKNSearch(1);
  std::vector<float> pointNKNSquaredDistance(1);
  for (size_t i = 0; i < cloud1->size(); i += point_kip) {
    pcl::PointXYZI searchPoint = cloud1->points[i];
    if (kd_tree->nearestKSearch(searchPoint, 1, pointIdxNKNSearch,
                                pointNKNSquaredDistance) > 0) {
      if (pointNKNSquaredDistance[0] < dis_threshold * dis_threshold) {
        match_num++;
      }
    }
  }
  // std::cout << "cloud1 size:" << cloud1->size()
  //           << " cloud2 size: " << cloud2->size() << " match size:" <<
  //           match_num
  //           << std::endl;
  double overlap =
      2 * match_num * point_kip / (cloud1->size() + cloud2->size());
  return overlap;
}

double calc_overlap(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud1,
                    const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud2,
                    double dis_threshold, int skip_num) {
  double match_num = 0;
  pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr kd_tree(
      new pcl::KdTreeFLANN<pcl::PointXYZI>);
  kd_tree->setInputCloud(cloud2);
  std::vector<int> pointIdxNKNSearch(1);
  std::vector<float> pointNKNSquaredDistance(1);
  for (size_t i = 0; i < cloud1->size(); i += skip_num) {
    pcl::PointXYZI searchPoint = cloud1->points[i];
    if (kd_tree->nearestKSearch(searchPoint, 1, pointIdxNKNSearch,
                                pointNKNSquaredDistance) > 0) {
      if (pointNKNSquaredDistance[0] < dis_threshold * dis_threshold) {
        match_num++;
      }
    }
  }
  // std::cout << "cloud1 size:" << cloud1->size()
  //           << " cloud2 size: " << cloud2->size() << " match size:" <<
  //           match_num
  //           << std::endl;
  double overlap =
      (2 * match_num * skip_num) / (cloud1->size() + cloud2->size());
  return overlap;
}
