#include "deltaobscalib.h"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <random>

#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/solvers/dense/linear_solver_dense.h"
#include "g2o/core/robust_kernel_impl.h"
#include "g2o/types/slam3d/edge_se3.h"
#include "g2o/types/slam3d/parameter_se3_offset.h"

using namespace std;

Pose3D se3quatToPose3d(const g2o::SE3Quat& seq)
{
	g2o::Vector7 v7d = seq.toVector();
	Pose3D pose;
    pose.setTranslation(Eigen::Vector3d(v7d[0], v7d[1], v7d[2]));
    pose.setQuaterniond(Eigen::Quaterniond(v7d[6], v7d[3], v7d[4], v7d[5]));
	return pose;
}
g2o::SE3Quat poseToSe3quat(Pose3D pose)
{
	// double d[7] = { pose._pos._xyz[0], pose._pos._xyz[1], pose._pos._xyz[2],
	// 	pose._orient._quat[1], pose._orient._quat[2], pose._orient._quat[3], pose._orient._quat[0] };
    double d[7] = { pose.translation().x(), pose.translation().y(), pose.translation().z(),
		pose.quaternion().x(), pose.quaternion().y(), pose.quaternion().z(), pose.quaternion().w() };
	g2o::Vector7 v7d(d);
	g2o::SE3Quat seq;
	seq.fromVector(v7d);
	return seq;
}
// g2o::SE3Quat poseToSe3quat(Pose3D pose)
// {
//     return g2o::SE3Quat(pose.quaternion(), pose.translation());
// }
// 辅助函数：转换为 Eigen::Isometry3d
static g2o::Isometry3 poseToIsometry(const Pose3D& pose)
{
    // Eigen::Isometry3d iso(pose.matrix());
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    iso.linear() = pose.rotationMatrix();
    iso.translation() = pose.translation();
    return iso;
}
// 辅助函数：从 Isometry3 转换为 Pose3D
Pose3D isometryToPose(const g2o::Isometry3& iso)
{
    // 提取旋转矩阵并转换为四元数
    Eigen::Quaterniond quat(iso.linear());
    Eigen::Vector3d pos = iso.translation();
    return Pose3D(quat, pos);
}

// delta_pose_list1: 腰部位姿delta列表
// delta_pose_list2: 相机位姿delta列表
// pose2to1: 相机相对于腰部末端的位姿
bool DeltaObsCalib::doCalibByG2o(const std::vector<Pose3D>& delta_pose_list1,
    const std::vector<Pose3D>& delta_pose_list2, Pose3D& pose2to1,
    int max_iterations, bool verbose)
{
    std::cout << "\ndoCalibByG2o... data size: " << delta_pose_list1.size() << std::endl;
    if (delta_pose_list1.size() != delta_pose_list2.size() || 
        delta_pose_list1.empty())
    {
        std::cout << "Error: invalid input data" << std::endl;
        return false;
    }
    typedef g2o::BlockSolver<g2o::BlockSolverTraits<6, 6>> BlockSolverType;
    typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType> LinearSolverType;
    
    // 创建线性求解器
    auto linearSolver = std::make_unique<LinearSolverType>();    
    // 创建块求解器
    auto blockSolver = std::make_unique<BlockSolverType>(std::move(linearSolver));    
    // 创建优化算法（LM）
    auto* algorithm = new g2o::OptimizationAlgorithmLevenberg(std::move(blockSolver));

    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(algorithm);
    optimizer.setVerbose(verbose);

    // 添加顶点
	auto *vX = new g2o::VertexSE3Expmap;
    vX->setId(0);
    vX->setEstimate(poseToSe3quat(pose2to1));
    optimizer.addVertex(vX);

    // 添加边
	std::vector<g2o::HyperGraph::Edge*> edges;
    auto it1 = delta_pose_list1.begin();
    auto it2 = delta_pose_list2.begin();

    while (it1 != delta_pose_list1.end() && it2 != delta_pose_list2.end())
    {
        auto* edge = new EdgeAXXB();
        edge->setVertex(0, vX);
        edge->setMeasurement(make_pair(poseToSe3quat(*it1), poseToSe3quat(*it2)));

        // 设置信息矩阵
        // Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Identity();
        double sigma_dis = 0.02;
        double sigma_rad = 1.0 * M_PI / 180.0;

        for (int i = 0; i < 3; ++i) info(i, i) = 1.0 / (sigma_dis * sigma_dis);
        for (int i = 3; i < 6; ++i) info(i, i) = 1.0 / (sigma_rad * sigma_rad);
        edge->setInformation(info);

        // 添加鲁棒核
        auto* kernel = new g2o::RobustKernelHuber();
        kernel->setDelta(0.025);
        edge->setRobustKernel(kernel);

        optimizer.addEdge(edge);
        edges.push_back(edge);

        ++it1; ++it2;
    }

    // 优化
    std::cout << "======== g2o Optimizing ========" << std::endl;
    optimizer.initializeOptimization();
    optimizer.optimize(max_iterations);

    // 获取结果
    pose2to1 = isometryToPose(vX->estimate());

    // 计算误差
    std::vector<Pose3D> err_poses;
    it1 = delta_pose_list1.begin();
    it2 = delta_pose_list2.begin();
    Pose3D X_inv = pose2to1.inverse();
    while (it1 != delta_pose_list1.end() && it2 != delta_pose_list2.end())
    {
        Pose3D err = (*it1) * pose2to1 * it2->inverse() * X_inv;
        err_poses.push_back(err);
        ++it1; ++it2;
    }
    printInfo(err_poses);

    // 清理
    optimizer.removeVertex(vX);
    for (auto* edge : edges) optimizer.removeEdge(edge);

    return true;
}

bool DeltaObsCalib::doCalibByG2o_old(std::vector<Pose3D>& delta_pose_list1, 
    std::vector<Pose3D>& delta_pose_list2, Pose3D &pose2to1)
{
    std::cout << "doCalibByG2o... data size: " << delta_pose_list1.size() << std::endl;
    if (delta_pose_list1.size() != delta_pose_list2.size() || 
        delta_pose_list1.empty())
    {
        std::cout << "Error: invalid input data" << std::endl;
        return false;
    }

	static std::unique_ptr<g2o::BlockSolverX::LinearSolverType> linearSolver(new g2o::LinearSolverDense<g2o::BlockSolverX::PoseMatrixType>());
	// create the block solver on the top of the linear solver
	static std::unique_ptr<g2o::BlockSolverX> blockSolver(new g2o::BlockSolverX(std::move(linearSolver)));
	static g2o::OptimizationAlgorithmLevenberg* optimizationAlgorithm = new g2o::OptimizationAlgorithmLevenberg(std::move(blockSolver));

	// create the optimizer
	static g2o::SparseOptimizer optimizer;
	static bool opt_init = false;
	if (opt_init == false) 
    {
		opt_init = true;
		optimizer.setAlgorithm(optimizationAlgorithm);
		//---for se3 pointxyz edge
		g2o::ParameterSE3Offset *cameraOffset = new g2o::ParameterSE3Offset;
		//cameraOffset->setOffset(Isometry3D::Identity());
		cameraOffset->setId(0);
		optimizer.addParameter(cameraOffset);
	}

	//add vertex
	g2o::VertexSE3Expmap *vse = new g2o::VertexSE3Expmap;
    vse->setId(0);
    vse->setEstimate(poseToSe3quat(pose2to1));
    optimizer.addVertex(vse);
	
	//add edge
	std::vector<g2o::HyperGraph::Edge*> g2o_edge_vec;
	std::vector<Pose3D>::iterator iter2 = delta_pose_list2.begin();
	for (std::vector<Pose3D>::iterator iter1 = delta_pose_list1.begin(); 
        iter1 != delta_pose_list1.end() && iter2 != delta_pose_list2.end(); ++iter1, ++iter2)
    {
		Pose3D dp1 = *iter1;
		Pose3D dp2 = *iter2;

		EdgeAXXB* edge = new EdgeAXXB;
		edge->setVertex(0, vse);
		edge->setMeasurement(std::make_pair(poseToSe3quat(dp1), poseToSe3quat(dp2)));

		Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
		double sigma_dis = 0.02;
		double sigma_rad = 1 * 3.1415 / 180;
		information(0, 0) = 1 / (sigma_dis*sigma_dis);
		information(1, 1) = 1 / (sigma_dis*sigma_dis);
		information(2, 2) = 1 / (sigma_dis*sigma_dis);
		information(3, 3) = 1 / (sigma_rad*sigma_rad);
		information(4, 4) = 1 / (sigma_rad*sigma_rad);
		information(5, 5) = 1 / (sigma_rad*sigma_rad);
		edge->setInformation(information);

		bool use_robust_kernel = true;
		if (use_robust_kernel == true) {
			g2o::RobustKernelHuber *robust_kernel_huber = new g2o::RobustKernelHuber();
			robust_kernel_huber->setDelta(0.025);
			edge->setRobustKernel(robust_kernel_huber);
		}

		optimizer.addEdge(edge);
		g2o_edge_vec.push_back(edge);
	}

	int opt_step = 20;
	optimizer.setVerbose(false);
	optimizer.initializeOptimization();
	optimizer.optimize(opt_step, false);

    const auto& r = vse->estimate();
    pose2to1 = se3quatToPose3d(r);

	optimizer.removeVertex(vse);

	for (int i = 0; i < g2o_edge_vec.size(); ++i) 
		optimizer.removeEdge(g2o_edge_vec[i]);

	// caculateError(delta_pose_list1, delta_pose_list2, pose2to1);

	return true;
}

void DeltaObsCalib::printInfo(const std::vector<Pose3D>& pose_vec)
{
    if (pose_vec.empty())
    {
        std::cout << "pose_vec is empty" << std::endl;
        return;
    }

    std::vector<double> x_vals, y_vals, z_vals;
    std::vector<double> yaw_vals, pitch_vals, roll_vals;

    for (const auto& p : pose_vec) 
    {
        auto t = p.translation();
        x_vals.push_back(t.x());
        y_vals.push_back(t.y());
        z_vals.push_back(t.z());
        
        auto ea = p.eulerAngles();
        yaw_vals.push_back(ea.x());
        pitch_vals.push_back(ea.y());
        roll_vals.push_back(ea.z());
    }

    auto get_mid = [](vector<double>& v) {
        sort(v.begin(), v.end());
        return v[v.size() / 2];
    };

    double x_mid = get_mid(x_vals);
    double y_mid = get_mid(y_vals);
    double z_mid = get_mid(z_vals);
    double yaw_mid = get_mid(yaw_vals);
    double pitch_mid = get_mid(pitch_vals);
    double roll_mid = get_mid(roll_vals);

    std::cout << "Error statistics (relative to median):" << std::endl;
    std::cout << "x range: [" << x_vals.front() << ", " << x_vals.back() << "] mid: " << x_mid << std::endl;
    std::cout << "y range: [" << y_vals.front() << ", " << y_vals.back() << "] mid: " << y_mid << std::endl;
    std::cout << "z range: [" << z_vals.front() << ", " << z_vals.back() << "] mid: " << z_mid << std::endl;

    // for (size_t i = 0; i < pose_vec.size(); ++i) 
    //     printf("err[%zu]: (%.3f %.3f %.3f) (%.3f %.3f %.3f)\n", i,
    //         x_vals[i] - x_mid, y_vals[i] - y_mid, z_vals[i] - z_mid,
    //         yaw_vals[i] - yaw_mid, pitch_vals[i] - pitch_mid, roll_vals[i] - roll_mid);
}
