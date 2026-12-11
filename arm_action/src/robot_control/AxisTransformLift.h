#ifndef _AXIS_TRANSFORM_LIFT_H_
#define _AXIS_TRANSFORM_LIFT_H_

#include "Pose3DDataStruct.h"

using namespace Localization;

typedef enum AXIS_LEVEL {
  NONE_AXIS = -20,

  MAP_AXIS = -10,

  VEHICLE_AXIS = 0,

  FRONT_CAM_AXIS = 10,

  BACK_CAM_AXIS = 21,
  LEFT_CAM_AXIS = 22,
  RIGHT_CAM_AXIS = 23,

  BODY_CAM_AXIS = 20,

  LEFT_ARM_BASE_AXIS = 31,
  RIGHT_ARM_BASE_AXIS = 32,

  HEAD_CAM_AXIS = 30
};

class AxisTransformLift {
public:
  AxisTransformLift() {
    std::vector<Pose3D *> vec0, vec10, vec20, vec30;
    vec0.push_back(&_vehiclePose);

    vec10.push_back(&_posefrontCam2Vehicle);

    vec20.push_back(&_poseBodyCam2FrontCam);
    vec20.push_back(&_poseBackCam2FrontCam);
    vec20.push_back(&_poseLeftCam2FrontCam);
    vec20.push_back(&_poseRightCam2FrontCam);

    vec30.push_back(&_poseHeadCam2BodyCam);
    vec30.push_back(&_poseLeftArmBase2BodyCam);
    vec30.push_back(&_poseRightArmBase2BodyCam);

    _poseVecVec.push_back(vec0);
    _poseVecVec.push_back(vec10);
    _poseVecVec.push_back(vec20);
    _poseVecVec.push_back(vec30);
  }

private:
  std::vector<std::vector<Pose3D *>> _poseVecVec;
  Pose3D getAxisRelativePose(AXIS_LEVEL axis_level) {
    if (axis_level < 0) {
      return Pose3D();
    }
    return *_poseVecVec[axis_level / 10][axis_level % 10];
  }

  Pose3D getRelativePoseHight2Low(AXIS_LEVEL axis_level_high,
                                  AXIS_LEVEL axis_level_low) {
    Pose3D pose_from = getAxisRelativePose(axis_level_high);

    Pose3D result = pose_from;
    AXIS_LEVEL next_level =
        static_cast<AXIS_LEVEL>((axis_level_high / 10) * 10 - 10);
    while (next_level >= (axis_level_low / 10) * 10) {
      result = getAxisRelativePose(next_level) * result;
      next_level = static_cast<AXIS_LEVEL>(next_level - 10);
    }

    Pose3D pose_to = getAxisRelativePose(axis_level_low);
    return result / pose_to;
  }

private:
  Pose3D _vehiclePose;

  Pose3D _posefrontCam2Vehicle;

  Pose3D _poseBackCam2FrontCam, _poseLeftCam2FrontCam, _poseRightCam2FrontCam;
  Pose3D _poseWaistBottom2FrontCam;
  Pose3D _poseBodyCam2Waist;
  Pose3D _poseBodyCam2FrontCam;

  Pose3D _poseLeftArmBase2BodyCam;
  Pose3D _poseRightArmBase2BodyCam;
  Pose3D _poseNeck2BodyCam;
  Pose3D _poseHeadCam2Head;
  Pose3D _poseHeadCam2BodyCam;

public:
  Pose3D getRelativePose(AXIS_LEVEL axis_level_from, AXIS_LEVEL axis_level_to) {
    if (axis_level_from / 10 == axis_level_to / 10) {
      return getAxisRelativePose(axis_level_from) /
             getAxisRelativePose(axis_level_to);
    } else if (axis_level_from > axis_level_to) {
      return getRelativePoseHight2Low(axis_level_from, axis_level_to);
    } else if (axis_level_from < axis_level_to) {
      return getRelativePoseHight2Low(axis_level_to, axis_level_from)
          .getInvPose();
    }

    return Pose3D();
  }

  void setVehiclePose(double x, double y, double yaw_deg) {
    _vehiclePose = Pose3D(x, y, 0, yaw_deg, 0, 0);
  }

  void setFrontCam2VehicleCalib(Pose3D pose_calib) {
    _posefrontCam2Vehicle = pose_calib;
  }
  void setBackCam2FrontCamCalib(Pose3D pose_calib) {
    _poseBackCam2FrontCam = pose_calib;
  }
  void setLeftCam2FrontCamCalib(Pose3D pose_calib) {
    _poseLeftCam2FrontCam = pose_calib;
  }
  void setRightCam2FrontCamCalib(Pose3D pose_calib) {
    _poseRightCam2FrontCam = pose_calib;
  }

  void setBodyCamWaistFrontCamCalib(Pose3D pose_calib_frontcam2waistbottom,
                                    Pose3D pose_calib_bodycam2waist) {
    _poseWaistBottom2FrontCam = pose_calib_frontcam2waistbottom.getInvPose();
    _poseBodyCam2Waist = pose_calib_bodycam2waist;
  }
  void setWaistVar(double lifting_height, double pitch_var_deg) {
    Pose3D pose_waistvar2bottom =
        Pose3D(0, 0, lifting_height, 0, pitch_var_deg, 0);

    _poseBodyCam2FrontCam =
        _poseWaistBottom2FrontCam * pose_waistvar2bottom * _poseBodyCam2Waist;
  }

  void setBodyCam2LeftArmBaseCalib(Pose3D pose_calib_bodycam2leftarmbase) {
    _poseLeftArmBase2BodyCam = pose_calib_bodycam2leftarmbase.getInvPose();
  }

  void setBodyCam2RightArmBaseCalib(Pose3D pose_calib_bodycam2rightarmbase) {
    _poseRightArmBase2BodyCam = pose_calib_bodycam2rightarmbase.getInvPose();
  }

  void setHeadCamNeckBodyCamCalib(Pose3D pose_calib_bodycam2neck,
                                  Pose3D pose_calib_headcam2head) {
    _poseNeck2BodyCam = pose_calib_bodycam2neck.getInvPose();
    _poseHeadCam2Head = pose_calib_headcam2head;
  }
  void setHeadVar(double pitch_var_deg) {
    Pose3D pose_headvar2neck = Pose3D(0, 0, 0, 0, pitch_var_deg, 0);
    _poseHeadCam2BodyCam =
        _poseNeck2BodyCam * pose_headvar2neck * _poseHeadCam2Head;
  }

  static void test() {
    //#第一步：创建AxisTransformLift对象，设置标定参数
    AxisTransformLift atfl;
    atfl.setFrontCam2VehicleCalib(
        Pose3D(0.3215, 0, 0.275, -90, 0, -90)); //前相机相对于车底盘
    // atfl.setBackCam2FrontCamCalib(Pose3D(11,0,0,0,0,0)); //后相机相对于前相机
    // atfl.setLeftCam2FrontCamCalib(Pose3D(12,0,0,0,0,0)); //左相机相对于前相机
    // atfl.setRightCam2FrontCamCalib(Pose3D(13,0,0,0,0,0));
    // //右相机相对于前相机
    atfl.setBodyCamWaistFrontCamCalib(
        Pose3D(0.224714, -0.001647, -0.845932, -88.999446, -1.312463, -86.974),
        Pose3D(0.110088, 0.000000, 0.084479, -89.862933, -0.777690,
               -89.835)); //#前相机-腰部-胸部相机标定结果
    atfl.setBodyCam2LeftArmBaseCalib(
        Pose3D(0.29911, 0.0046122, -0.2803071, -90.2224, -0.455735,
               -94.2677)); //#胸部相机相对于左手手臂基座
    atfl.setBodyCam2RightArmBaseCalib(
        Pose3D(0.2999, 0.02109, -0.2764, -89.8953, 0.147941,
               -95.1454)); //#胸部相机相对于右手手臂基座
    atfl.setHeadCamNeckBodyCamCalib(
        Pose3D(-0.311891, 0.002825, 0.261005, -90.900208, 1.685825, 125.958439),
        Pose3D(-0.037970, 0.000000, -0.171577, -90.878577, 0.971691,
               90.0)); //#胸部相机-脖子-头部相机标定结果

    //#第二步：设置当前机器人定位，腰部的抬升和角度，头部的角度
    atfl.setVehiclePose(3, 0, 90);
    atfl.setWaistVar(0, 0);
    atfl.setHeadVar(0);

    //#第三步：可获取各个坐标系之间的相对pose
    atfl.getRelativePose(AXIS_LEVEL::HEAD_CAM_AXIS, AXIS_LEVEL::MAP_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::LEFT_ARM_BASE_AXIS, AXIS_LEVEL::MAP_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::BODY_CAM_AXIS, AXIS_LEVEL::MAP_AXIS)
        .print();

    atfl.getRelativePose(AXIS_LEVEL::FRONT_CAM_AXIS, AXIS_LEVEL::MAP_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::BACK_CAM_AXIS, AXIS_LEVEL::MAP_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::VEHICLE_AXIS, AXIS_LEVEL::MAP_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::LEFT_CAM_AXIS,
                         AXIS_LEVEL::RIGHT_ARM_BASE_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::RIGHT_ARM_BASE_AXIS,
                         AXIS_LEVEL::RIGHT_CAM_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::BACK_CAM_AXIS, AXIS_LEVEL::RIGHT_CAM_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::HEAD_CAM_AXIS, AXIS_LEVEL::BODY_CAM_AXIS)
        .print();
    atfl.getRelativePose(AXIS_LEVEL::BODY_CAM_AXIS, AXIS_LEVEL::FRONT_CAM_AXIS)
        .print();
  }
};

#endif