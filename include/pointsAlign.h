#include <iostream>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/gicp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <Eigen/Dense>
#include <chrono>

// ============================================================
// 数据结构：位姿（位置 + 四元数）
// ============================================================
struct Pose {
    Eigen::Vector3d position;   // 位置 (x, y, z)
    Eigen::Quaterniond quat;    // 四元数 (w, x, y, z)

    // 获取齐次变换矩阵
    Eigen::Matrix4d toMatrix() const {
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T.block<3,3>(0,0) = quat.toRotationMatrix();
        T.block<3,1>(0,3) = position;
        return T;
    }

    // 从齐次变换矩阵构造
    static Pose fromMatrix(const Eigen::Matrix4d& T) {
        Pose p;
        p.position = T.block<3,1>(0,3);
        p.quat = Eigen::Quaterniond(T.block<3,3>(0,0));
        return p;
    }
};

// ============================================================
// 点云对齐器
// ============================================================
class PointCloudAligner {
public:
    enum Method {
        ICP,    // 点到点 ICP
        NDT,    // 正态分布变换
        GICP    // 广义 ICP（点对面）
    };

    struct Config {
        Method method = ICP;
        float voxel_size = 0.1f;           // 降采样体素大小
        float max_corr_dist = 1.0f;        // 最大对应距离
        int max_iterations = 50;
        float transformation_epsilon = 1e-8f;
        float ndt_resolution = 1.0f;       // NDT 网格分辨率
        bool verbose = true;               // 是否打印详细信息
        float stepSize = 0.1;
    };

    PointCloudAligner() : config_(Config()) {}
    Config config_;
    // ============================================================
    // 主对齐函数
    // ============================================================
    struct Result {
        Eigen::Matrix4d T_source_to_target;  // 源点云 → 目标点云的变换
        Pose relative_pose;                  // 相对位姿
        Pose target_pose_aligned;            // 配准后的目标位姿（世界坐标系）
        double fitness_score;                // 配准得分（越小越好）
        bool converged;                      // 是否收敛
        double runtime_ms;                   // 耗时(ms)
        pcl::PointCloud<pcl::PointXYZI>::Ptr aligned_cloud;  // 对齐后的源点云
    };
    Result align(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_source,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_target,
        const Pose& pose_source,
        const Pose& pose_target) 
    {
        Result result;
        auto start = std::chrono::high_resolution_clock::now();

        // Step 1: 将点云转换到世界坐标系
        pcl::PointCloud<pcl::PointXYZI>::Ptr source_world(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr target_world(new pcl::PointCloud<pcl::PointXYZI>());
        
        source_world = cloud_source;
        target_world = cloud_target;
        // pcl::transformPointCloud(*cloud_source, *source_world, pose_source.toMatrix());
        // pcl::transformPointCloud(*cloud_target, *target_world, pose_target.toMatrix());

        if (config_.verbose) {
            std::cout << "原始点云大小: source=" << cloud_source->size() 
                      << ", target=" << cloud_target->size() << std::endl;
        }

        // Step 2: 降采样
        pcl::PointCloud<pcl::PointXYZI>::Ptr source_filtered(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr target_filtered(new pcl::PointCloud<pcl::PointXYZI>());

        voxelFilter(source_world, source_filtered);
        voxelFilter(target_world, target_filtered);

        if (config_.verbose) {
            std::cout << "降采样后: source=" << source_filtered->size() 
                      << ", target=" << target_filtered->size() << std::endl;
        }

        // Step 3: 计算初始猜测（相对变换）
        Eigen::Matrix4d T_init = pose_target.toMatrix().inverse() * pose_source.toMatrix();
        std::cout << "\n配准之前的 相对变换矩阵:\n" << T_init << std::endl;

        std::cout << "配准之前相对位姿: pos=(" << Pose::fromMatrix(T_init).position.transpose() 
                  << "), quat=(" << Pose::fromMatrix(T_init).quat.coeffs().transpose() << ")" << std::endl;
        // Step 4: 执行配准
        pcl::PointCloud<pcl::PointXYZI>::Ptr aligned(new pcl::PointCloud<pcl::PointXYZI>());

        switch (config_.method) {
            case ICP:
                result.converged = runICP(source_filtered, target_filtered, T_init, aligned);
                break;
            case NDT:
                result.converged = runNDT(source_filtered, target_filtered, T_init, aligned);
                break;
            case GICP:
                result.converged = runGICP(source_filtered, target_filtered, T_init, aligned);
                break;
        }

        // Step 5: 组装结果
        if (result.converged) {
        result.T_source_to_target = T_init;  // 已被配准算法更新
        result.relative_pose = Pose::fromMatrix(result.T_source_to_target);
        
        // ★★★ 新增：计算配准后的目标位姿 ★★★
        // 目标点云在配准后的位姿 = 源点云位姿 * 相对变换
        result.target_pose_aligned.position = pose_source.position + 
            pose_source.quat * result.relative_pose.position;
        result.target_pose_aligned.quat = pose_source.quat * result.relative_pose.quat;
        
        result.fitness_score = computeFitness(aligned, target_filtered);
    } else {
        std::cerr << "配准失败！" << std::endl;
        result.T_source_to_target = Eigen::Matrix4d::Identity();
        result.fitness_score = -1.0;
    }

    result.aligned_cloud = aligned;

    auto end = std::chrono::high_resolution_clock::now();
    result.runtime_ms = std::chrono::duration<double, std::milli>(end - start).count();

    if (config_.verbose) {
        std::cout << "配准耗时: " << result.runtime_ms << " ms" << std::endl;
        std::cout << "收敛: " << (result.converged ? "是" : "否") << std::endl;
        std::cout << "Fitness Score: " << result.fitness_score << std::endl;
        
        // ★★★ 新增：输出配准后的目标位姿 ★★★
        std::cout << "\n=== 配准后的目标位姿 ===" << std::endl;
        std::cout << "位置: (" 
                  << result.target_pose_aligned.position.x() << ", "
                  << result.target_pose_aligned.position.y() << ", "
                  << result.target_pose_aligned.position.z() << ")" << std::endl;
        std::cout << "四元数: (w=" 
                  << result.target_pose_aligned.quat.w() << ", x="
                  << result.target_pose_aligned.quat.x() << ", y="
                  << result.target_pose_aligned.quat.y() << ", z="
                  << result.target_pose_aligned.quat.z() << ")" << std::endl;
        
        // 输出相对变换
        std::cout << "\n相对变换矩阵:\n" << result.T_source_to_target << std::endl;
        std::cout << "相对位姿: pos=(" << result.relative_pose.position.transpose() 
                  << "), quat=(" << result.relative_pose.quat.coeffs().transpose() << ")" << std::endl;
    }

    return result;
    }

private:
    

    // ============================================================
    // 体素降采样
    // ============================================================
    void voxelFilter(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& input,
        pcl::PointCloud<pcl::PointXYZI>::Ptr& output) 
    {
        pcl::VoxelGrid<pcl::PointXYZI> vg;
        vg.setInputCloud(input);
        vg.setLeafSize(config_.voxel_size, config_.voxel_size, config_.voxel_size);
        vg.filter(*output);
    }

    // ============================================================
    // ICP 配准
    // ============================================================
    bool runICP(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& source,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& target,
        Eigen::Matrix4d& T_init,
        pcl::PointCloud<pcl::PointXYZI>::Ptr& aligned)
    {
        pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
        icp.setInputSource(source);
        icp.setInputTarget(target);
        icp.setMaximumIterations(config_.max_iterations);
        icp.setTransformationEpsilon(config_.transformation_epsilon);
        icp.setMaxCorrespondenceDistance(config_.max_corr_dist);
        icp.setRANSACOutlierRejectionThreshold(0.05);

        icp.align(*aligned, T_init.cast<float>());

        if (icp.hasConverged()) {
            T_init = icp.getFinalTransformation().cast<double>();
            return true;
        }
        return false;
    }

    // ============================================================
    // NDT 配准
    // ============================================================
    bool runNDT(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& source,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& target,
        Eigen::Matrix4d& T_init,
        pcl::PointCloud<pcl::PointXYZI>::Ptr& aligned)
    {
        pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt;
        ndt.setInputSource(source);
        ndt.setInputTarget(target);
        ndt.setMaximumIterations(config_.max_iterations);
        ndt.setTransformationEpsilon(config_.transformation_epsilon);
        ndt.setStepSize(config_.stepSize);
        ndt.setResolution(config_.ndt_resolution);

        ndt.align(*aligned, T_init.cast<float>());

        if (ndt.hasConverged()) {
            T_init = ndt.getFinalTransformation().cast<double>();
            return true;
        }
        return false;
    }

    // ============================================================
    // GICP 配准
    // ============================================================
    bool runGICP(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& source,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& target,
        Eigen::Matrix4d& T_init,
        pcl::PointCloud<pcl::PointXYZI>::Ptr& aligned)
    {
        pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> gicp;
        gicp.setInputSource(source);
        gicp.setInputTarget(target);
        gicp.setMaximumIterations(config_.max_iterations);
        gicp.setTransformationEpsilon(config_.transformation_epsilon);
        gicp.setMaxCorrespondenceDistance(config_.max_corr_dist);
        gicp.setRANSACOutlierRejectionThreshold(0.05);

        gicp.align(*aligned, T_init.cast<float>());

        if (gicp.hasConverged()) {
            T_init = gicp.getFinalTransformation().cast<double>();
            return true;
        }
        return false;
    }

    // ============================================================
    // 计算配准得分
    // ============================================================
    double computeFitness(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& aligned,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& target)
    {
        pcl::search::KdTree<pcl::PointXYZI> tree;
        tree.setInputCloud(target);

        double total_dist = 0.0;
        int valid_points = 0;

        for (const auto& pt : aligned->points) {
            std::vector<int> indices(1);
            std::vector<float> distances(1);
            
            if (tree.nearestKSearch(pt, 1, indices, distances) > 0) {
                total_dist += std::sqrt(distances[0]);
                valid_points++;
            }
        }

        return (valid_points > 0) ? (total_dist / valid_points) : -1.0;
    }
};

// ============================================================
// 可视化
// ============================================================
void visualizeAlignment(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud1,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud2,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& aligned)
{
    pcl::visualization::PCLVisualizer viewer("点云对齐结果");
    viewer.setBackgroundColor(0.1, 0.1, 0.1);

    // 目标点云（白色）
    pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZI> target_color(cloud2, 255, 255, 255);
    viewer.addPointCloud(cloud2, target_color, "target");

    // 对齐前的源点云（红色）
    pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZI> source_color(cloud1, 255, 0, 0);
    viewer.addPointCloud(cloud1, source_color, "source_original");

    // 对齐后的源点云（绿色）
    pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZI> aligned_color(aligned, 0, 255, 0);
    viewer.addPointCloud(aligned, aligned_color, "aligned");

    viewer.spin();
}

// ============================================================
// 生成示例点云
// ============================================================
void generateExampleClouds(
    pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud1,
    pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud2,
    Pose& pose1,
    Pose& pose2)
{
    // 生成一个立方体点云（源点云）
    cloud1.reset(new pcl::PointCloud<pcl::PointXYZI>());
    for (float x = -1.0; x <= 1.0; x += 0.1) {
        for (float y = -1.0; y <= 1.0; y += 0.1) {
            for (float z = -1.0; z <= 1.0; z += 0.1) {
                // 只取表面点
                if (std::abs(x) < 0.9 && std::abs(y) < 0.9 && std::abs(z) < 0.9)
                    continue;
                pcl::PointXYZI point;
                point.x = x;
                point.y = y;
                point.z = z;
                cloud1->push_back(point);
            }
        }
    }

    // 生成目标点云（对源点云施加一个小变换）
    cloud2.reset(new pcl::PointCloud<pcl::PointXYZI>());
    Eigen::Matrix4d T_offset = Eigen::Matrix4d::Identity();
    T_offset.block<3,1>(0,3) = Eigen::Vector3d(0.5, 0.3, 0.2);  // 平移
    Eigen::Quaterniond q_offset(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()));
    T_offset.block<3,3>(0,0) = q_offset.toRotationMatrix();
    pcl::transformPointCloud(*cloud1, *cloud2, T_offset);

    // 设置初始位姿（模拟已知的近似位姿）
    pose1.position = Eigen::Vector3d(0, 0, 0);
    pose1.quat = Eigen::Quaterniond::Identity();

    pose2.position = Eigen::Vector3d(0.04, 0.02, 0.01);  // 故意给一个不太准的初值
    pose2.quat = Eigen::Quaterniond(Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()));
}

// // ============================================================
// // 主函数
// // ============================================================
int pcdtest(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_source,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_target,
        const Pose& pose_source,
        const Pose& pose_target, PointCloudAligner::Config cfgIn) {
    // 1. 准备数据
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_source11(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_target22(new pcl::PointCloud<pcl::PointXYZI>());
    // Pose pose_source, pose_target;

    cloud_source11 = cloud_source;
    cloud_target22 = cloud_target;
    // generateExampleClouds(cloud_source11, cloud_target22, pose_source, pose_target);

    std::cout << "=== test #############  初始条件 ===" << std::endl;
    std::cout << " test #############  源点位姿: pos=(" << pose_source.position.transpose() 
              << " test #############  ), quat=(" << pose_source.quat.coeffs().transpose() << ")" << std::endl;
    std::cout << " test #############  目标位姿: pos=(" << pose_target.position.transpose() 
              << " test #############  ), quat=(" << pose_target.quat.coeffs().transpose() << ")" << std::endl;

    // 2. 配置对齐器
    // PointCloudAligner::Config config;
    // config.method = PointCloudAligner::NDT;  // 推荐 NDT 或 GICP
    // config.voxel_size = 0.1f;
    // config.max_corr_dist = 30.0f;
    // config.max_iterations = 1000;
    // config.ndt_resolution = 0.5f;
    // config.verbose = true;

    PointCloudAligner aligner;
    aligner.config_ = cfgIn;

    // 3. 执行对齐
    auto result = aligner.align(cloud_source11, cloud_target22, pose_source, pose_target);

    // 4. 输出结果
    std::cout << "\n=== test  对齐结果 ===" << std::endl;
    if (result.converged) {
        std::cout << "✓  test  配准成功！" << std::endl;
        std::cout << " test  Fitness Score: " << result.fitness_score << std::endl;
        std::cout << " test  耗时: " << result.runtime_ms << " ms" << std::endl;
        
        // 计算真实变换（用于对比）
        Eigen::Matrix4d T_truth = pose_target.toMatrix().inverse() * 
                                  (pose_source.toMatrix() * Eigen::Matrix4d::Identity());
        // 注：这里 T_truth 需要根据实际生成逻辑调整
        std::cout << "\n test  估计的相对变换:\n" << T_truth << std::endl;
    } else {
        std::cout << "✗  test  配准失败" << std::endl;
    }

    // 5. 可视化
    visualizeAlignment(cloud_source11, cloud_target22, result.aligned_cloud);

    return 0;
}