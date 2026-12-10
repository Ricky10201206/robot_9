#ifndef DELTA_OBS_CALIB_H
#define DELTA_OBS_CALIB_H

#include <vector>
#include <list>
#include <memory>
#include <tuple> 
#include <Eigen/Core>
#include <Eigen/Geometry>

// 自定义 g2o 边：实现 AX=XB 误差
#include "g2o/config.h"
// #include "g2o/core/base_unary_edge.h"
#include "g2o/types/slam3d/se3quat.h"
#include "g2o/types/sba/g2o_types_sba_api.h"
#include "g2o/types/sba/types_six_dof_expmap.h"
#include <utility>

#include "pose3d.h"

class EdgeAXXB : public g2o::BaseUnaryEdge<6, std::pair<g2o::SE3Quat, g2o::SE3Quat>, g2o::VertexSE3Expmap> 
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW    
    EdgeAXXB() {}    
    void computeError() override
    {
        const g2o::VertexSE3Expmap* v = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
        g2o::SE3Quat X = v->estimate();
        g2o::SE3Quat A = _measurement.first;
        g2o::SE3Quat B = _measurement.second;
        
        // 误差计算： e = log(A * X * B^-1 * X^-1)
        _error = (A * X * B.inverse() * X.inverse()).log();
    }
    
    void setMeasurement(const std::pair<g2o::SE3Quat, g2o::SE3Quat>& m) override
    {
        _measurement = m;
    }
    
    virtual bool read(std::istream& is) override { return true; }
    virtual bool write(std::ostream& os) const override { return os.good(); }
};

class DeltaObsCalib 
{
public:
    DeltaObsCalib() {}
    // 核心标定函数
    bool doCalibByG2o(const std::vector<Pose3D>& delta_pose_list1,
                      const std::vector<Pose3D>& delta_pose_list2,
                      Pose3D& pose2to1,
                      int max_iterations = 20,
                      bool verbose = false);
    bool doCalibByG2o_old(std::vector<Pose3D>& delta_pose_list1, 
                          std::vector<Pose3D>& delta_pose_list2,
                          Pose3D &pose2to1);

private:    
    void printInfo(const std::vector<Pose3D>& pose_vec);
};

#endif