from basic.Pose3dUtils import *
from enum import IntEnum
import numpy as np
import yaml
import math
import os
from pathlib import Path


class AXIS_LEVEL(IntEnum):
    NONE_AXIS = -20 # 
    MAP_AXIS = -10 # 全局地图
    VEHICLE_AXIS = 0 # 地盘
    FRONT_CAM_AXIS = 10
    BACK_CAM_AXIS = 21
    LEFT_CAM_AXIS = 22
    RIGHT_CAM_AXIS = 23
    BODY_CAM_AXIS = 20
    LEFT_ARM_BASE_AXIS = 31
    RIGHT_ARM_BASE_AXIS = 32
    HEAD_CAM_AXIS = 30

class AxisTransformLift:
    def __init__(self):
        pose = Pose3D(0,0,0,0,0,0)
        self.__poseArr = np.empty(4,  dtype=object)
        self.__poseArr[0] = np.array([pose])
        self.__poseArr[1] = np.array([pose])
        self.__poseArr[2] = np.array([pose, pose, pose, pose])
        self.__poseArr[3] = np.array([pose, pose, pose])
        self.__poseWaistBottom2FrontCam = pose
        self.__poseBodyCam2Waist = pose
        self.__poseNeck2BodyCam = pose
        self.__poseHeadCam2Head = pose
        self.fold = False
        self.calf = 0.38
        self.thigh = 0.35
        self.init_data()

    def __getAxisRelativePose(self, axis_level:AXIS_LEVEL):
        if axis_level.value < 0:
            return Pose3D(0,0,0,0,0,0)
        return self.__poseArr[int(axis_level.value/10)][axis_level.value%10]
    def __setAxisRelativePose(self, axis_level:AXIS_LEVEL, pose:Pose3D):
        if axis_level.value >= 0:
            self.__poseArr[int(axis_level.value/10)][axis_level.value%10] = pose
    
    def __getRelativePoseHight2Low(self, axis_level_high:AXIS_LEVEL, axis_level_low:AXIS_LEVEL):
        pose_from = self.__getAxisRelativePose(axis_level_high)

        result = pose_from
        next_level = AXIS_LEVEL(int(axis_level_high.value/10)*10 -10)
        while next_level.value >= int(axis_level_low.value/10)*10:
            result = self.__getAxisRelativePose(next_level)*result
            next_level = AXIS_LEVEL(next_level - 10)

        pose_to = self.__getAxisRelativePose(axis_level_low)
        return result / pose_to

    def getRelativePose(self, axis_level_from:AXIS_LEVEL, axis_level_to:AXIS_LEVEL):
        if axis_level_from.value/10 == axis_level_to.value/10:
            return self.__getAxisRelativePose(axis_level_from) / self.__getAxisRelativePose(axis_level_to)
        elif axis_level_from.value > axis_level_to.value:
            return self.__getRelativePoseHight2Low(axis_level_from, axis_level_to)
        elif axis_level_from.value < axis_level_to.value:
            return self.__getRelativePoseHight2Low(axis_level_to, axis_level_from).getInvPose()
        else:
            return Pose3D(0,0,0,0,0,0)
        
    def setVehiclePose(self, x, y, yaw_deg):
        vehiclePose = Pose3D(x, y, 0, yaw_deg, 0, 0)
        self.__setAxisRelativePose(AXIS_LEVEL.VEHICLE_AXIS, vehiclePose)
    def setFrontCam2VehicleCalib(self, pose_calib:Pose3D):
        self.__setAxisRelativePose(AXIS_LEVEL.FRONT_CAM_AXIS, pose_calib)
    def setBackCam2FrontCamCalib(self, pose_calib:Pose3D):
        self.__setAxisRelativePose(AXIS_LEVEL.BACK_CAM_AXIS, pose_calib)
    def setLeftCam2FrontCamCalib(self, pose_calib:Pose3D):
        self.__setAxisRelativePose(AXIS_LEVEL.LEFT_CAM_AXIS, pose_calib)
    def setRightCam2FrontCamCalib(self, pose_calib:Pose3D):
        self.__setAxisRelativePose(AXIS_LEVEL.RIGHT_CAM_AXIS, pose_calib)
    def setBodyCamWaistFrontCamCalib(self, pose_calib_frontcam2waistbottom:Pose3D, pose_calib_bodycam2waist:Pose3D):
        self.__poseWaistBottom2FrontCam = pose_calib_frontcam2waistbottom.getInvPose()
        self.__poseBodyCam2Waist = pose_calib_bodycam2waist
    def setWaistVar(self, lifting_height, pitch_var_deg):
        if self.fold:            
            pitch1, pitch2, pitch3 = self.liftPitch2Angles(lifting_height, pitch_var_deg)
            pose_waistvar2bottom = Pose3D(0,0,0,0,pitch1,0)*Pose3D(0,0,self.calf,0,pitch2,0)*Pose3D(0,0,self.thigh,0,pitch3,0)
            print(f"lift = {lifting_height}, pitch = {pitch_var_deg}, pitch1, pitch2, pitch3 = {pitch1, pitch2, pitch3}")
            print(f"pose1 = {Pose3D(0,0,0,0,pitch1,0)}")
            print(f"pose2 = {Pose3D(0,0,self.calf,0,pitch2,0)}")
            print(f"pose3 = {Pose3D(0,0,self.thigh,0,pitch3,0)}")
            pitch1 = pitch1 * math.pi / 180
            pitch2 = pitch2 * math.pi / 180
            pitch3 = pitch3 * math.pi / 180
            print(f"pitch1, pitch2, pitch3 = {pitch1:6.2f}, {pitch2:6.2f}, {pitch3:6.2f}")
            
        else:
            pose_waistvar2bottom = Pose3D(0, 0, lifting_height, 0, pitch_var_deg, 0)
        pose_BodyCam2FrontCam = self.__poseWaistBottom2FrontCam*pose_waistvar2bottom*self.__poseBodyCam2Waist
        print(f"pose_waistvar2bottom = {pose_waistvar2bottom}")
        print(f"__poseWaistBottom2FrontCam = {self.__poseWaistBottom2FrontCam}")
        print(f"__poseBodyCam2Waist = {self.__poseBodyCam2Waist}")
        print(f"pose_BodyCam2FrontCam = {pose_BodyCam2FrontCam}")
        self.__setAxisRelativePose(AXIS_LEVEL.BODY_CAM_AXIS, pose_BodyCam2FrontCam)
    def setWaistFoldVar(self, pitch_deg1, length1, pitch_deg2, length2, pitch_deg3):
        #pose_waist_fold_var2bottom = Pose3D(0, 0, lifting_height, 0, pitch_var_deg, 0)
        pose_waist_fold_var2bottom = Pose3D(0,0,0,0,pitch_deg1,0)*Pose3D(0,0,length1,0,pitch_deg2,0)*Pose3D(0,0,length2,0,pitch_deg3,0)
        pose_BodyCam2FrontCam = self.__poseWaistBottom2FrontCam*pose_waist_fold_var2bottom*self.__poseBodyCam2Waist
        self.__setAxisRelativePose(AXIS_LEVEL.BODY_CAM_AXIS, pose_BodyCam2FrontCam)
    def liftPitch2Angles(self, lift, pitch): # 逆运动学
        if lift < 0:
            lift = -lift
        pitch = pitch * math.pi / 180
        taget_height = self.thigh + self.calf - lift  # 实际高度
        if lift <= 0.46:
            ankle_position = math.acos(
                (taget_height * taget_height - (self.thigh * self.thigh - self.calf * self.calf)) / (2.0 * taget_height * self.calf)
            )
            knee_position = math.acos(
                (taget_height * taget_height - (self.calf * self.calf + self.thigh * self.thigh)) / (2.0 * self.calf * self.thigh)
            )
            waist_position = -1 * math.acos(
                ((taget_height * taget_height + self.thigh * self.thigh) - self.calf * self.calf) / (2.0 * taget_height * self.thigh)
            ) + pitch
        else:
            angle_temp2 = math.acos(taget_height / 0.27)
            ankle_position = 62.4845 * math.pi / 180 - angle_temp2
            knee_position = 136.83 * math.pi / 180
            waist_position = -74.3452 * math.pi / 180 - angle_temp2 + pitch
        return (-ankle_position * 180 / math.pi, knee_position * 180 / math.pi, waist_position * 180 / math.pi)
    def testLiftPitch2Angles(self):
        num = 4
        lift_max, pitch_max = 0.58, 45
        for i in range(num + 1):
            lift = lift_max * i / num
            for j in range(num + 1):
                pitch = pitch_max * j / num
                pitch1, pitch2, pitch3 = self.liftPitch2Angles(lift, pitch)
                print(f"lift, pitch = {lift:6.4f}, {pitch:6.2f}")
                print(f"pitch1, pitch2, pitch3 = {pitch1:6.2f}, {pitch2:6.2f}, {pitch3:6.2f}")
                pitch1 = pitch1 * math.pi / 180
                pitch2 = pitch2 * math.pi / 180
                pitch3 = pitch3 * math.pi / 180
                print(f"pitch1, pitch2, pitch3 = {pitch1:6.2f}, {pitch2:6.2f}, {pitch3:6.2f}")
    
    def setBodyCam2LeftArmBaseCalib(self, pose_calib_bodycam2leftarmbase:Pose3D):
        self.__setAxisRelativePose(AXIS_LEVEL.LEFT_ARM_BASE_AXIS, pose_calib_bodycam2leftarmbase.getInvPose())
    def setBodyCam2RightArmBaseCalib(self, pose_calib_bodycam2Righttarmbase:Pose3D):
        self.__setAxisRelativePose(AXIS_LEVEL.RIGHT_ARM_BASE_AXIS, pose_calib_bodycam2Righttarmbase.getInvPose())
    def setHeadCamNeckBodyCamCalib(self, pose_calib_bodycam2neck:Pose3D, pose_calib_headcam2head:Pose3D):
        self.__poseNeck2BodyCam = pose_calib_bodycam2neck.getInvPose()
        self.__poseHeadCam2Head = pose_calib_headcam2head
    def setHeadVar(self, pitch_var_deg):
        pose_headvar2neck = Pose3D(0,0,0,0,pitch_var_deg,0)
        pose_HeadCam2BodyCam = self.__poseNeck2BodyCam*pose_headvar2neck*self.__poseHeadCam2Head
        self.__setAxisRelativePose(AXIS_LEVEL.HEAD_CAM_AXIS, pose_HeadCam2BodyCam)
    
    def get_rt(self, p3d: Pose3D):
        t_vec = p3d._pos.getArray().reshape(-1, 1)
        r_mat = p3d._orient._rotationMatrix
        RT_3x4 = np.hstack((r_mat, t_vec))  # 3x4
        RT = np.vstack((RT_3x4, np.array([[0, 0, 0, 1]])))  # 4x4
        return RT
    
    def init_data(self, fixed_head=True):
        username = os.getlogin()
        file_path = Path(f"/home/{username}/Programs/AGIInterface/Config/calibration.yaml")
        if not file_path.exists():
            raise FileNotFoundError(f"文件不存在: {file_path}")
        try:
            with open(file_path, 'r') as file:
                data = yaml.safe_load(file)
        except Exception as e:
            raise Exception(f"读取YAML文件失败: {e}")
        
        robot_body = data.get('RobotBody')
        if robot_body is None:
            raise ValueError("RobotBody 不存在")
        self.fold = robot_body["fold"]
        print(f"机器人版本: {'折叠型' if self.fold else '立柱版'}")
        if self.fold:
            self.calf  = robot_body["calf_length"]
            self.thigh = robot_body["thigh_length"]
        def read_data(data, type):
            calibration_data = data.get(type)
            if calibration_data is None:
                available_types = list(data.keys()) if data else []
                raise ValueError(f"标定类型 '{type}' 不存在。可用的类型: {available_types}")
            return Pose3D(calibration_data['translation']['x'], 
                          calibration_data['translation']['y'], 
                          calibration_data['translation']['z'], 
                          calibration_data['euler_degree']['yaw'], 
                          calibration_data['euler_degree']['pitch'], 
                          calibration_data['euler_degree']['roll'])
        
        # 设置底盘前相机相对于车辆底盘中心的标定参数
        self.setFrontCam2VehicleCalib(read_data(data, "BaseFront2Base"))
        # 设置底盘四个相机之间的标定参数
        # self.setBackCam2FrontCamCalib(read_data(data, "BaseBack2BaseFront"))
        # self.setLeftCam2FrontCamCalib(read_data(data, "BaseLeft2BaseFront"))
        # self.setRightCam2FrontCamCalib(read_data(data, "BaseRight2BaseFront"))
        # 设置多级坐标变换参数，底盘前相机-腰部-胸部相机
        self.setBodyCamWaistFrontCamCalib(
            read_data(data, "BaseFront2WaistLift"),
            read_data(data, "Chest2WaistPitch")
        )        
        # 设置手臂基座坐标参数，胸部相机相对于左手手臂基座
        self.setBodyCam2LeftArmBaseCalib(read_data(data, "Chest2ArmLeft"))
        # 设置手臂基座坐标参数，胸部相机相对于右手手臂基座
        self.setBodyCam2RightArmBaseCalib(read_data(data, "Chest2ArmRight"))
        # 设置头部相关坐标参数，胸部相机-脖子-头部相机
        self.setHeadCamNeckBodyCamCalib(
            read_data(data, "Chest2Neck"),
            read_data(data, "Eye2Head")
        )
        # 设置初始角度
        if fixed_head:
            self.setHeadVar(0)  # 头部角度始终设置为0
        self.AXIS_LEVEL_index_list = [AXIS_LEVEL.HEAD_CAM_AXIS, 
                                      AXIS_LEVEL.BODY_CAM_AXIS, 
                                      AXIS_LEVEL.FRONT_CAM_AXIS, 
                                      AXIS_LEVEL.BACK_CAM_AXIS, 
                                      AXIS_LEVEL.LEFT_CAM_AXIS, 
                                      AXIS_LEVEL.RIGHT_CAM_AXIS]
        print("初始化标定数据成功")
        
    def get_axis_level_index_list(self):
        return self.AXIS_LEVEL_index_list

if __name__ == '__main__':
    print("AxisTransformLift test")
    #第一步：创建AxisTransformLift对象，设置标定参数
    atfl = AxisTransformLift()
    AXIS_LEVEL_index_list = atfl.get_axis_level_index_list()
    
    #第二步：设置当前机器人定位，腰部的抬升和角度，头部的角度
    atfl.setVehiclePose(-10,0,0) # 车定位
    atfl.setWaistVar(0.2396, 8.91) # 升降m，俯仰°
    # atfl.setWaistFoldVar(-67.779814, 0.38, 126.281209, 0.35, -38.50139)
    atfl.setHeadVar(0) # 俯仰
    
    p3d_vehicle = atfl.getRelativePose(AXIS_LEVEL_index_list[0], AXIS_LEVEL.VEHICLE_AXIS)
    p3d_map = atfl.getRelativePose(AXIS_LEVEL_index_list[0], AXIS_LEVEL.MAP_AXIS)
    
    #第三步：可获取各个坐标系之间的相对pose
    # print('eye 2 chest', atfl.getRelativePose(AXIS_LEVEL.HEAD_CAM_AXIS, AXIS_LEVEL.BODY_CAM_AXIS))
    # print('eye 2 front', atfl.getRelativePose(AXIS_LEVEL.HEAD_CAM_AXIS, AXIS_LEVEL.FRONT_CAM_AXIS))
    print('eye 2 vehicle', atfl.getRelativePose(AXIS_LEVEL.HEAD_CAM_AXIS, AXIS_LEVEL.VEHICLE_AXIS))
    # # print('eye 2 map', atfl.getRelativePose(AXIS_LEVEL.HEAD_CAM_AXIS, AXIS_LEVEL.MAP_AXIS))
    # print('chest 2 front', atfl.getRelativePose(AXIS_LEVEL.BODY_CAM_AXIS, AXIS_LEVEL.FRONT_CAM_AXIS))
    print('chest 2 vehicle', atfl.getRelativePose(AXIS_LEVEL.BODY_CAM_AXIS, AXIS_LEVEL.VEHICLE_AXIS))
    # # print('chest 2 map', atfl.getRelativePose(AXIS_LEVEL.BODY_CAM_AXIS, AXIS_LEVEL.MAP_AXIS))
    # print('front 2 vehicle',atfl.getRelativePose(AXIS_LEVEL.FRONT_CAM_AXIS, AXIS_LEVEL.VEHICLE_AXIS))
    # # print('front 2 map',atfl.getRelativePose(AXIS_LEVEL.FRONT_CAM_AXIS, AXIS_LEVEL.MAP_AXIS))
    # print('base left 2 front', atfl.getRelativePose(AXIS_LEVEL.LEFT_CAM_AXIS, AXIS_LEVEL.FRONT_CAM_AXIS))
    # print('base right 2 front', atfl.getRelativePose(AXIS_LEVEL.RIGHT_CAM_AXIS, AXIS_LEVEL.FRONT_CAM_AXIS))
    # print('base back 2 front', atfl.getRelativePose(AXIS_LEVEL.BACK_CAM_AXIS, AXIS_LEVEL.FRONT_CAM_AXIS))
    # atfl.testLiftPitch2Angles()

