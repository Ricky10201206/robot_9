#include "calibrate.h"
#include "deltaobscalib.h"
#include "armcontrol.h"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <QCollator>

Calibrate::Calibrate(QObject *parent) :
    QThread{parent},
    m_save_ind(0), m_online1_times(0),
    m_close_flag(false)
{
    m_save_config = g_path + "/Config/";
}

Calibrate::~Calibrate()
{}

void Calibrate::run()
{
    g_logger->info("Calibrate start.");
    while(true)
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        if(!g_cal_start.load())
        {
            QThread::msleep(1000);
            continue;
        }
        if(g_cal_online)
        {
            if((g_cal_type != CalibrateType::EyeNeckChest && g_cal_type != CalibrateType::ChestWaistBase) ||
                ((g_cal_type == CalibrateType::EyeNeckChest || g_cal_type == CalibrateType::ChestWaistBase) && m_online1_times == 0))
            {
                QDateTime now = QDateTime::currentDateTime();
                QString timestamp = now.toString("yyyyMMdd_hhmmss");
                m_save_data = g_path + "/Data/" + calibrateType2String(g_cal_type) +
                        "_" + timestamp + "/";
            }
            m_save_ind = 0;

            switch (g_cal_type) {
            case CalibrateType::EyeNeckChest:
            case CalibrateType::ChestWaistBase: calibrateOnline1(); break;
            case CalibrateType::EyeArmLeft:
            case CalibrateType::EyeArmRight:
            case CalibrateType::ChestArmLeft:
            case CalibrateType::ChestArmRight:
            case CalibrateType::ArmLeftGrip:
            case CalibrateType::ArmRightGrip: calibrateOnline2();   break;
            case CalibrateType::BaseLeftFront:
            case CalibrateType::BaseRightFront:
            case CalibrateType::BaseBackLeft:
            case CalibrateType::BaseBackRight: calibrateOnline3();  break;
            case CalibrateType::EyeChest: calibrateOnline4();       break;
            case CalibrateType::BaseFrontBase: calibrateOnline5();  break;
            case CalibrateType::BodyArm: calibrateBodyArm();        break;
            }
            g_cal_start.store(false);
        }
        else
        {
            switch (g_cal_type) {
            case CalibrateType::EyeNeckChest:
            case CalibrateType::ChestWaistBase: calibrateOffline1(); break;
            case CalibrateType::EyeArmLeft:
            case CalibrateType::EyeArmRight:
            case CalibrateType::ChestArmLeft:
            case CalibrateType::ChestArmRight:
            case CalibrateType::ArmLeftGrip:
            case CalibrateType::ArmRightGrip:
            case CalibrateType::BaseFrontArm: calibrateOffline2();   break;
            case CalibrateType::BaseLeftFront:
            case CalibrateType::BaseRightFront:
            case CalibrateType::BaseBackLeft:
            case CalibrateType::BaseBackRight: calibrateOffline3();  break;
            case CalibrateType::EyeChest: calibrateOffline4();       break;
            case CalibrateType::BaseFrontBase: calibrateOffline5();  break;
            case CalibrateType::EyeBody: calibrateOffline6();        break;
            case CalibrateType::BaseFrontBody: calibrateOffline7();  break;
            case CalibrateType::BodyArm: calibrateBodyArm();         break;
            }
            g_cal_start.store(false);
        }
        emit state(101);
        QThread::msleep(10);
    }
    g_logger->info("Calibrate exit.\n");
}

bool Calibrate::calibrateOnline1()
{
    QString qs;
    TransformType tt;
    QString cam_up, cam_down;
    if(g_cal_type == CalibrateType::EyeNeckChest)
    {
        qs = tr("眼颈胸");
        tt = TransformType::Eye2Head;
        cam_up = "eye"; cam_down = "chest";
    }
    else
    {
        qs  = tr("胸腰底盘");
        tt = TransformType::Chest2WaistPitch;
        cam_up = "chest"; cam_down = "Bfront";
    }

    cv::Mat intrinsic_up, dist_up, intrinsic_down, dist_down;
    if(!getCamParamLive(cam_up, intrinsic_up, dist_up)) return false;
    if(!getCamParamLive(cam_down, intrinsic_down, dist_down)) return false;

    std::vector<std::vector<float>> send_list;
    generateSendList(send_list, g_cal_waist_x_max, g_cal_waist_x_min,
        g_cal_waist_z_max, g_cal_waist_z_min, g_cal_waist_p_max, g_cal_waist_p_min);

    static std::vector<std::vector<Pose3D>> end2bodys, board2chests, board2fronts;
    std::vector<Pose3D> end2body, board2chest, board2front;

    RedisWrapper redis(g_redis_body_addr, g_redis_body_port, g_redis_body_pw);
    for(uint i = 0; i < send_list.size(); ++i)
    {
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.", calibrateType2String(g_cal_type));
            return false;
        }
        g_logger->info("[{}/{}] send pose:", i + 1, send_list.size());
        std::vector<float> recv_value;
        int res;
        if(!moveBody(redis, send_list[i], recv_value, res))
        {
            if(res != -1)
            {
                emit state(-118);
                g_logger->error("Move body failed!");
                return false;
            }
            continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        cv::Mat R_board2chest, t_board2chest, img_chest;
        cv::Mat R_board2front, t_board2front, img_front;
        if(!getBoard2CameraLive(cam_up, intrinsic_up, dist_up,
            R_board2chest, t_board2chest, img_chest)) continue;
        if(!getBoard2CameraLive(cam_down, intrinsic_down, dist_down,
            R_board2front, t_board2front, img_front)) continue;
        board2chest.push_back(Pose3D(R_board2chest, t_board2chest));
        board2front.push_back(Pose3D(R_board2front, t_board2front));

        Pose3D pose1, pose2, pose3;
        pose1.setTranslation(Eigen::Vector3d(0, 0, 0));
        pose1.setEulerAngles(0, recv_value[0] * M_PI / 180, 0);
        pose2.setTranslation(Eigen::Vector3d(0, 0, g_fold_calf));
        pose2.setEulerAngles(0, recv_value[1] * M_PI / 180, 0);
        pose3.setTranslation(Eigen::Vector3d(0, 0, g_fold_thigh));
        pose3.setEulerAngles(0, recv_value[2] * M_PI / 180, 0);
        Pose3D pose = pose1 * pose2 * pose3;
        end2body.push_back(pose);

        savePosesLive(pose, &recv_value);
        saveImgLive(cam_up,   img_chest);
        saveImgLive(cam_down, img_front);
        ++m_save_ind;
    }
    if(end2body.size() < 8)
    {
        qs += tr(": [") + QString::number(m_online1_times + 1) + "/" + QString::number(3) +
            tr("] 有效数据太少，只有 ") + QString::number(end2body.size()) + " 组";
        g_logger->warn("Calibrate {}: [{}/3] not enough valid data {}.",
            calibrateType2String(g_cal_type), m_online1_times + 1, end2body.size());
        emit state(201, qs);
        return true;
    }
    end2bodys.push_back(end2body);
    board2chests.push_back(board2chest);
    board2fronts.push_back(board2front);

    m_online1_times = end2bodys.size();
    g_logger->info("Calibrate {}: [{}/3] collection complete for this session.",
        calibrateType2String(g_cal_type), m_online1_times);
    if(m_online1_times < 3)
    {
        qs += tr(": [") + QString::number(m_online1_times) + "/" + QString::number(3) +
            tr("] 本组数据采集完成");
        emit state(200, qs);
        return true;
    }

    std::vector<Pose3D> chest_deltas, body_deltas;
    for(uint i = 0; i < end2bodys.size(); ++i)
        for(uint j = 0; j < end2bodys[i].size() - 1; ++j)
            for(uint k = j + 1; k < end2bodys[i].size(); ++k)
            {
                Pose3D chest_delta  = board2chests[i][k] * board2chests[i][j].inverse();
                Pose3D body_delta = end2bodys[i][k].inverse() * end2bodys[i][j];
                chest_deltas.push_back(chest_delta);
                body_deltas.push_back(body_delta);
            }
    Pose3D chest2waist;
    DeltaObsCalib doc;
    doc.doCalibByG2o(body_deltas, chest_deltas, chest2waist);
    g_logger->info("Original result: {}", chest2waist.print("chest2waist"));
    Eigen::Vector3d trans_ori = chest2waist.translation();
    chest2waist.setTranslation(Eigen::Vector3d(trans_ori.x(), 0, trans_ori.z()));

    std::vector<Pose3D> verify_poses, front2bodys;
    for(uint i = 0; i < end2bodys.size(); ++i)
    {
        for(uint j = 0; j < end2bodys[i].size(); ++j)
        {
            Pose3D board2body = end2bodys[i][j] * chest2waist * board2chests[i][j];
            verify_poses.push_back(board2body);
            Pose3D front2body = board2body * board2fronts[i][j].inverse();
            front2bodys.push_back(front2body);
        }
        g_logger->info("[{}/{}] Verifing results of {} ...", i+1,
            end2bodys.size(), transformType2String(tt));
        getMidPoseAndVerify(verify_poses, transformType2String(tt));
        verify_poses.clear();
    }
    Pose3D front2waist_base;
    TransformType tt_next = static_cast<TransformType>(tt+1);
    g_logger->info("Get middle pose and verifing results of {} ...", transformType2String(tt_next));
    getMidPoseAndVerify(front2bodys, transformType2String(tt_next), &front2waist_base);

    std::vector<Pose3D> poses{chest2waist, front2waist_base};
    std::vector<TransformType> tts{tt, tt_next};
    g_logger->info("Calibrate {} succeed. {}\n{}", calibrateType2String(g_cal_type),
        chest2waist.print("chest2waist"), front2waist_base.print("front2waist_base"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);

    m_online1_times = 0;
    end2bodys.clear();
    board2chests.clear();
    board2fronts.clear();
    return true;
}

bool Calibrate::calibrateOnline2()
{
    QString qs, cam_name;
    bool eye2hand = false, left_arm = false;
    TransformType tt;
    if(g_cal_type == CalibrateType::EyeArmLeft)
    {
        left_arm = true;
        cam_name = "eye";
        eye2hand = true;
        qs = tr("眼左臂");
        tt = TransformType::Eye2ArmLeft;
    }
    else if(g_cal_type == CalibrateType::EyeArmRight)
    {
        left_arm = false;
        cam_name = "eye";
        eye2hand = true;
        qs = tr("眼右臂");
        tt = TransformType::Eye2ArmRight;
    }
    else if(g_cal_type == CalibrateType::ChestArmLeft)
    {
        left_arm = true;
        cam_name = "chest";
        eye2hand = true;
        qs = tr("胸左臂");
        tt = TransformType::Chest2ArmLeft;
    }
    else if(g_cal_type == CalibrateType::ChestArmRight)
    {
        left_arm = false;
        cam_name = "chest";
        eye2hand = true;
        qs = tr("胸右臂");
        tt = TransformType::Chest2ArmRight;
    }
    else if(g_cal_type == CalibrateType::ArmLeftGrip)
    {
        left_arm = true;
        cam_name = "Aleft";
        eye2hand = false;
        qs = tr("左臂相机");
        tt = TransformType::ArmLeftCamera2Grip;
    }
    else if(g_cal_type == CalibrateType::ArmRightGrip)
    {
        left_arm = false;
        cam_name = "Aright";
        eye2hand = false;
        qs = tr("右臂相机");
        tt = TransformType::ArmRightCamera2Grip;
    }
    cv::Mat intrinsic, dist;
    if(!getCamParamLive(cam_name, intrinsic, dist)) return false;

    static ArmControl arm;
    if(!arm.init(g_arm_ip))
    {
        emit armSig(-1);
        return false;
    }
    std::vector<std::vector<double>> tar_joints;
    if((left_arm && !g_arm_l_joints.empty()) || (!left_arm && !g_arm_r_joints.empty()))
    {
        g_arm_win_choice.store(0);
        QString qs = QString("检测到之前保存的%1标定点,是否使用?")
                .arg(left_arm ? "左臂" : "右臂");
        emit armSig(0, qs);
        while(true)
        {
            if(!g_cal_start.load())
            {
                emit state(-116);
                g_logger->warn("Manually stopped calibration {}.",
                                       calibrateType2String(g_cal_type));
                return false;
            }
            if(g_arm_win_choice.load() == 1)
            {
                tar_joints = left_arm ? g_arm_l_joints : g_arm_r_joints;
                break;
            }
            else if(g_arm_win_choice.load() == 2) break;
            QThread::msleep(100);
        }
    }
    else g_arm_win_choice.store(2);
    if(g_arm_win_choice.load() == 2) g_arm_drag_done.store(false);

    uint num = g_arm_win_choice.load() == 2 ? 15 : tar_joints.size();
    // 开始标定前，先让两臂回零位（只做一次，后面十几组不再重复）
    if(g_arm_win_choice.load() != 2 && !arm.homeBoth())
    {
        g_logger->error("Home both arms failed!");
        return false;
    }
    std::vector<cv::Mat> R_board2cam, t_board2cam;
    std::vector<cv::Mat> R_gripper2base, t_gripper2base;
    for(uint i = 0; i < num; ++i)
    {
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.",
                                   calibrateType2String(g_cal_type));
            return false;
        }
        if(g_arm_win_choice.load() == 2)
        {
            if(!arm.setMode(1))
            {
                emit armSig(-2);
                return false;
            }
            QString qs = QString("进入拖动模式，请拖动%1至合适位置，然后点击OK")
                    .arg(left_arm ? "左臂" : "右臂");
            emit armSig(2, qs);
            while(true)
            {
                if(!g_cal_start.load())
                {
                    emit state(-116);
                    g_logger->warn("Manually stopped calibration {}.",
                                           calibrateType2String(g_cal_type));
                    return false;
                }
                if(g_arm_drag_done.load()) break;
                QThread::msleep(100);
            }
            g_arm_drag_done.store(false);
            if(!arm.setMode(0))
            {
                emit armSig(-3);
                return false;
            }
        }
        else
        {
            std::vector<std::vector<double>> dul_joints;
            if(left_arm)
            {
                dul_joints.push_back(tar_joints[i]);
                dul_joints.push_back(std::vector<double>(7, 0.0));
            }
            else
            {
                dul_joints.push_back(std::vector<double>(7, 0.0));
                dul_joints.push_back(tar_joints[i]);
            }
            arm.moveJ(dul_joints);
        }
        cv::Mat R, t, img;
        if(!getBoard2CameraLive(cam_name, intrinsic, dist, R, t, img))
        {
            if(g_arm_win_choice.load() == 2) --i;
            continue;
        }
        std::vector<std::vector<double>> cur_carte;
        if(!arm.getCurrentCartesian(cur_carte))
        {
            emit armSig(-4);
            return false;
        }
        R_board2cam.push_back(R);
        t_board2cam.push_back(t);
        Pose3D arm_pose(cur_carte[!left_arm][0] / 1000.0,
            cur_carte[!left_arm][1] / 1000.0, cur_carte[!left_arm][2] / 1000.0,
            cur_carte[!left_arm][5] * M_PI / 180.0, cur_carte[!left_arm][4] * M_PI / 180.0,
            cur_carte[!left_arm][3] * M_PI / 180.0);
        R_gripper2base.push_back(arm_pose.rotationMat().clone());
        t_gripper2base.push_back(arm_pose.translationMat().clone());
        savePosesLive(arm_pose);
        saveImgLive(cam_name, img);
        ++m_save_ind;
    }
    if(R_board2cam.size() < 10)
    {
        g_logger->error("Not enough valid images and arm poses: {}!", R_board2cam.size());
        emit state(-114, QString::number(R_board2cam.size()));
        return false;
    }
    if(eye2hand)
    {
        for(uint i = 0; i < R_gripper2base.size(); ++i)
            inverseRt(R_gripper2base[i], t_gripper2base[i]);
    }

    std::vector<Pose3D> poses;
    std::vector<TransformType> tts;
    calibrateAndSave(tt,
                     R_gripper2base, t_gripper2base,
                     R_board2cam, t_board2cam,
                     poses, tts);

    std::vector<Pose3D> verify_poses;
    for(uint i = 0; i < R_board2cam.size(); ++i)
    {
        Pose3D board2cam(R_board2cam[i], t_board2cam[i]);
        Pose3D gripper2base(R_gripper2base[i], t_gripper2base[i]);
        verify_poses.push_back(gripper2base * poses[0] * board2cam);
    }
    g_logger->info("Verifing results of {} ...", transformType2String(tt));
    getMidPoseAndVerify(verify_poses, transformType2String(tt));

    g_logger->info("Calibrate {} online succeed.", calibrateType2String(g_cal_type));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    g_arm_win_choice.store(0);
    return true;
}

bool Calibrate::calibrateOnline3()
{
    QString qs, cam_name1, cam_name2;
    TransformType tt;
    if(g_cal_type == CalibrateType::BaseLeftFront)
    {
        qs = tr("底盘左前");
        tt = TransformType::BaseLeft2BaseFront;
        cam_name1 = "Bfront";
        cam_name2 = "Bleft";
    }
    else if(g_cal_type == CalibrateType::BaseRightFront)
    {
        qs = tr("底盘右前");
        tt = TransformType::BaseRight2BaseFront;
        cam_name1 = "Bfront";
        cam_name2 = "Bright";
    }
    else if(g_cal_type == CalibrateType::BaseBackLeft)
    {
        qs  = tr("底盘后左");
        tt  = TransformType::BaseBack2BaseLeft;
        cam_name1 = "Bleft";
        cam_name2 = "Bback";
    }
    else if(g_cal_type == CalibrateType::BaseBackRight)
    {
        qs  = tr("底盘后右");
        tt  = TransformType::BaseBack2BaseRight;
        cam_name1 = "Bright";
        cam_name2 = "Bback";
    }
    AprilTag at(m_tag_type);
    std::map<int, TagPose> tag_map;
    if(!getTagMap(g_cal_tags_map, tag_map)) return false;

    cv::Mat intrinsic1, dist1, intrinsic2, dist2;
    if(!getCamParamLive(cam_name1, intrinsic1, dist1)) return false;
    if(!getCamParamLive(cam_name2, intrinsic2, dist2)) return false;
    cv::Mat R_tag2cam1, t_tag2cam1, R_tag2cam2, t_tag2cam2, img1, img2;
    if(!getTag2CameraLive(cam_name1, at, intrinsic1, dist1,
                          tag_map, R_tag2cam1, t_tag2cam1, img1, 1)) return false;
    if(!getTag2CameraLive(cam_name2, at, intrinsic2, dist2,
                          tag_map, R_tag2cam2, t_tag2cam2, img2, 1)) return false;
    saveImgLive(cam_name1, img1);
    saveImgLive(cam_name2, img2);
    saveTagMapLive(tag_map);
    Pose3D pose1(R_tag2cam1, t_tag2cam1);
    Pose3D pose2(R_tag2cam2, t_tag2cam2);
    std::vector<Pose3D> poses;
    std::vector<TransformType> tts;

    Pose3D pose = pose1 * pose2.inverse();
    poses.push_back(pose);
    tts.push_back(tt);
    if(g_cal_type == CalibrateType::BaseLeftFront)
        m_left2front = pose;
    else if(g_cal_type == CalibrateType::BaseRightFront)
        m_right2front = pose;
    else if(g_cal_type == CalibrateType::BaseBackLeft)
    {
        if(m_left2front.isZero())
        {
            emit state(-122);
            g_logger->info("Need calibrate left2front before back2left.");
            return false;
        }
        pose = m_left2front * pose;
        poses.push_back(pose);
        tts.push_back(TransformType::BaseBack2BaseFront);
    }
    else if(g_cal_type == CalibrateType::BaseBackRight)
    {
        if(m_right2front.isZero())
        {
            emit state(-123);
            g_logger->info("Need calibrate right2front before back2right.");
            return false;
        }
        pose = m_right2front * pose;
        poses.push_back(pose);
        tts.push_back(TransformType::BaseBack2BaseFront);
    }

    g_logger->info("Calibrate {} online succeed.", calibrateType2String(g_cal_type));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOnline4()
{
    QString qs = tr("眼胸");
    TransformType tt = TransformType::Eye2Head;
    QString cam_up = "eye", cam_down = "chest";

    cv::Mat intrinsic_up, dist_up, intrinsic_down, dist_down;
    if(!getCamParamLive(cam_up, intrinsic_up, dist_up)) return false;
    if(!getCamParamLive(cam_down, intrinsic_down, dist_down)) return false;

    std::vector<std::vector<float>> send_list;
    generateSendList(send_list, g_cal_waist_x_max, g_cal_waist_x_min,
        g_cal_waist_z_max, g_cal_waist_z_min, g_cal_waist_p_max, g_cal_waist_p_min);

    std::vector<Pose3D> board2eye, board2chest;
    RedisWrapper redis(g_redis_body_addr, g_redis_body_port, g_redis_body_pw);
    for(uint i = 0; i < send_list.size(); ++i)
    {
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.", calibrateType2String(g_cal_type));
            return false;
        }
        g_logger->info("[{}/{}] send pose:", i + 1, send_list.size());
        std::vector<float> recv_value;
        int res;
        if(!moveBody(redis, send_list[i], recv_value, res))
        {
            if(res != -1)
            {
                emit state(-118);
                g_logger->error("Move body failed!");
                return false;
            }
            continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        cv::Mat R_board2eye,   t_board2eye,   img_eye;
        cv::Mat R_board2chest, t_board2chest, img_chest;
        if(!getBoard2CameraLive(cam_up, intrinsic_up, dist_up,
            R_board2eye, t_board2eye, img_eye)) continue;
        if(!getBoard2CameraLive(cam_down, intrinsic_down, dist_down,
            R_board2chest, t_board2chest, img_chest)) continue;
        board2eye.push_back(Pose3D(R_board2eye, t_board2eye));
        board2chest.push_back(Pose3D(R_board2chest, t_board2chest));

        saveImgLive(cam_up,   img_eye);
        saveImgLive(cam_down, img_chest);
        ++m_save_ind;
    }
    if(board2eye.size() < 5)
    {
        g_logger->warn("Calibrate {}: not enough valid data {}.",
            calibrateType2String(g_cal_type), board2eye.size());
        emit state(-105, QString::number(board2eye.size()));
        return false;
    }

    std::vector<Pose3D> eye2chests;
    for(uint i = 0; i < board2eye.size(); ++i)
        eye2chests.push_back(board2chest[i] * board2eye[i].inverse());
    Pose3D eye2chest;
    g_logger->info("Get middle pose and verifing results of {} ...", transformType2String(tt));
    getMidPoseAndVerify(eye2chests, transformType2String(tt), &eye2chest);

    std::vector<Pose3D> poses{eye2chest, Pose3D()};
    std::vector<TransformType> tts{tt, TransformType::Chest2Neck};
    g_logger->info("Calibrate {} succeed. {}", calibrateType2String(g_cal_type),
        eye2chest.print("eye2chest"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOnline5()
{
    std::string str;
    QString qs = tr("底盘前中");
    QString cam_name = "Bfront";
    TransformType tt = TransformType::BaseFront2Base;

    cv::Mat intrinsic, dist;
    if(!getCamParamLive(cam_name, intrinsic, dist)) return false;

    cv::Mat img;
    std::vector<Pose3D> board2base;
    for(uint i = 0; i < 20; ++i)
    {
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.", calibrateType2String(g_cal_type));
            return false;
        }
        QString dis = (i % 2 == 0 ? "far" : "near");
        g_logger->info("{}: Ready to capture No. {}/20 '{}' picture!",
            calibrateType2String(g_cal_type), i + 1, dis);
        emit captureSig(i, dis);
        while (g_cal_start.load())
        {
            if(g_cal_capture.load() == false)
            {
                QThread::msleep(100);
                continue;
            }
            g_cal_capture.store(false);
            cv::Mat R_board2front, t_board2front;
            if(getBoard2CameraLive(cam_name, intrinsic, dist,
                R_board2front, t_board2front, img))
            {
                Pose3D board2front(R_board2front, t_board2front);
                board2base.push_back(g_front2base * board2front);
                saveImgLive(cam_name, img);
                ++m_save_ind;
            }
            else
            {
                --i;
                emit state(-117, qs);
            }
            break;
        }
    }
    emit captureSig(100);

    std::vector<Pose3D> delta_poses;
    for(uint i = 0; i < board2base.size() - 1; i += 2)
    {
        Pose3D& board2base0 = board2base[i];
        Pose3D& board2base1 = board2base[i + 1];
        if(board2base0.translation().x() - board2base1.translation().x() < 0.5)
            continue;

        double dx = board2base0.translation().x() - board2base1.translation().x();
        double dy = board2base0.translation().y() - board2base1.translation().y();
        double dz = board2base0.translation().z() - board2base1.translation().z();
        double dis = std::sqrt(dx * dx + dy * dy + dz * dz);
        double delta_yaw   = std::asin(-dy / dis);
        double delta_pitch = std::asin(dz / dis);
        delta_poses.push_back(Pose3D(0, 0, 0, delta_yaw, delta_pitch, 0));
    }
    Pose3D delta_pose;
    g_logger->info("Get middle pose and verifing results of {} ...", transformType2String(tt));
    getMidPoseAndVerify(delta_poses, transformType2String(tt), &delta_pose);
    Eigen::Vector3d trans_ori = g_front2base.translation();
    Pose3D front2base = delta_pose * g_front2base;
    front2base.setTranslation(trans_ori);

    std::stringstream ss;
    ss<<"Verify delta x:"<<std::endl;
    for(uint i = 0; i < board2base.size() - 1; i += 2)
    {
        Pose3D& board2base0 = board2base[i];
        Pose3D& board2base1 = board2base[i + 1];
        delta_pose = board2base0.inverse() * board2base1;
        ss<<"["<<i<<"] ("<<delta_pose.translation().x()<<" "<<delta_pose.translation().y()<<" "
            <<delta_pose.translation().z()<<")("<<delta_pose.eulerAngles().x() * 180 / M_PI<<" "
            <<delta_pose.eulerAngles().y() * 180 / M_PI<<" "
            <<delta_pose.eulerAngles().z() * 180 / M_PI<<")"<<std::endl;
    }
    g_logger->info(ss.str());

    std::vector<Pose3D> poses{front2base};
    std::vector<TransformType> tts{tt};
    g_logger->info("Calibrate {} succeed. {}", calibrateType2String(g_cal_type),
        front2base.print("front2base"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);

    return true;
}

bool Calibrate::calibrateOffline1()
{
    std::string str;
    QString qs;
    TransformType tt;
    QString chest_path, body_path, front_path;
    QString chest_filter, front_filter;
    if(g_cal_type == CalibrateType::EyeNeckChest)
    {
        qs = tr("眼颈胸");
        tt = TransformType::Eye2Head;
        chest_path = m_data_path + "/eye-neck-chest";
        body_path  = m_data_path + "/neck.txt";
        front_path = m_data_path + "/chest-neck-eye";
    }
    else
    {
        qs = tr("胸腰底盘");
        tt = TransformType::Chest2WaistPitch;
        chest_path = m_data_path + "/chest-Bfront";
        body_path  = m_data_path + "/body";
        front_path = m_data_path + "/Bfront-chest";
        chest_filter = tr("chest");
        front_filter = tr("Bfront");
    }

    QStringList body_formats = {"*.txt"};
    QList<QFileInfo> body_files    = collectFiles(body_path, body_formats);
    QList<QFileInfo> chest_folders = getFolders(chest_path, chest_filter);
    QList<QFileInfo> front_folders = getFolders(front_path, front_filter);
    if(body_files.size() != chest_folders.size() ||
        body_files.size() != front_folders.size())
    {
        str = std::to_string(body_files.size()) + ":" +
            std::to_string(chest_folders.size()) + ":" +
            std::to_string(front_folders.size());
        g_logger->error("{} folders num need to be equal with chest and {}! {}",
            g_cal_type == CalibrateType::EyeNeckChest ? "Neck" : "Body",
            g_cal_type == CalibrateType::EyeNeckChest ? "eye" : "Bfront",
            str);
        emit state(-106, QString::fromStdString(str));
        return false;
    }

    std::vector<std::vector<Pose3D>> end2bodys, board2chests, board2fronts;
    for (int i = 0; i < chest_folders.size(); ++i)
    {
        std::vector<cv::Mat> R_end2body,    t_end2body;
        std::vector<cv::Mat> R_board2chest, t_board2chest;
        std::vector<cv::Mat> R_board2front, t_board2front;
        std::vector<bool> valid_chest, valid_front;

        if(!getBodyPoseFromFile(body_files[i].absoluteFilePath(),
            R_end2body, t_end2body)) return false;
        if(!getBoard2CameraFromFile(chest_folders[i].absoluteFilePath(),
            R_board2chest, t_board2chest, valid_chest)) return false;
        if(!getBoard2CameraFromFile(front_folders[i].absoluteFilePath(),
            R_board2front, t_board2front, valid_front)) return false;
        if(R_end2body.size() != R_board2chest.size() ||
            R_end2body.size() != R_board2front.size())
        {
            str = "[ " + std::to_string(i) + "] " +
                std::to_string(R_end2body.size()) + ":" +
                std::to_string(R_board2chest.size()) + ":" +
                std::to_string(R_board2front.size());
            g_logger->error("[{}] {} poses num need to be equal with chest and {}! {}", i,
                g_cal_type == CalibrateType::EyeNeckChest ? "Neck" : "Body",
                g_cal_type == CalibrateType::EyeNeckChest ? "eye" : "Bfront",
                str);
            emit state(-106, QString::fromStdString(str));
            return false;
        }

        std::vector<Pose3D> end2body, board2chest, board2front;
        for(uint j = 0; j < valid_chest.size(); ++j)
        {
            if(valid_chest[j] && valid_front[j])
            {
                end2body.push_back(Pose3D(R_end2body[j], t_end2body[j]));
                board2chest.push_back(Pose3D(R_board2chest[j], t_board2chest[j]));
                board2front.push_back(Pose3D(R_board2front[j], t_board2front[j]));
            }
        }
        if(end2body.size() < 5)
        {
            g_logger->error("[{}] Not enough valid {} images: {}!", i,
                g_cal_type == CalibrateType::EyeNeckChest ? "eye" : "chest",
                end2body.size());
            emit state(-105, QString::number(end2body.size()));
            return false;
        }
        end2bodys.push_back(end2body);
        board2chests.push_back(board2chest);
        board2fronts.push_back(board2front);
    }

    std::vector<Pose3D> chest_deltas, body_deltas;
    for(uint i = 0; i < end2bodys.size(); ++i)
        for(uint j = 0; j < end2bodys[i].size() - 1; ++j)
            for(uint k = j + 1; k < end2bodys[i].size(); ++k)
            {
                Pose3D chest_delta = board2chests[i][k] * board2chests[i][j].inverse();
                Pose3D body_delta = end2bodys[i][k].inverse() * end2bodys[i][j];
                chest_deltas.push_back(chest_delta);
                body_deltas.push_back(body_delta);
            }
    Pose3D chest2waist;
    DeltaObsCalib doc;
    doc.doCalibByG2o(body_deltas, chest_deltas, chest2waist);
    g_logger->info("Original result: {}", chest2waist.print("chest2waist"));
    Eigen::Vector3d trans_ori = chest2waist.translation();
    chest2waist.setTranslation(Eigen::Vector3d(trans_ori.x(), 0, trans_ori.z()));

    for(uint j = 0; j < body_deltas.size();++j)
        g_logger->info("{}\n{}", body_deltas[j].print("body_delta"),
                       chest_deltas[j].print("chest_delta"));

    std::vector<Pose3D> verify_poses, front2bodys;
    for(uint i = 0; i < end2bodys.size(); ++i)
    {
        for(uint j = 0; j < end2bodys[i].size(); ++j)
        {
            Pose3D board2body = end2bodys[i][j] * chest2waist * board2chests[i][j];
            verify_poses.push_back(board2body);
            Pose3D front2body = board2body * board2fronts[i][j].inverse();
            front2bodys.push_back(front2body);
        }
        g_logger->info("[{}/{}] Verifing results of {} ...", i+1,
            end2bodys.size(), transformType2String(tt));
        getMidPoseAndVerify(verify_poses, transformType2String(tt));
        verify_poses.clear();
    }
    Pose3D front2waist_base;
    TransformType tt_next = static_cast<TransformType>(tt+1);
    g_logger->info("Get middle pose and verifing results of {} ...", transformType2String(tt_next));
    getMidPoseAndVerify(front2bodys, transformType2String(tt_next), &front2waist_base);

    std::vector<Pose3D> poses{chest2waist, front2waist_base};
    std::vector<TransformType> tts{tt, tt_next};
    g_logger->info("Calibrate {} succeed. {}\n{}", calibrateType2String(g_cal_type),
        chest2waist.print("chest2waist"), front2waist_base.print("front2waist_base"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOffline2()
{
    std::string str;
    QString cam_path, arm_path;
    QString qs;
    bool eye2hand = false;
    TransformType tt;
    if(g_cal_type == CalibrateType::EyeArmLeft)
    {
        eye2hand = true;
        qs = tr("眼左臂");
        tt = TransformType::Eye2ArmLeft;
        cam_path = m_data_path + "/eye-AGleft";
        arm_path = m_data_path + "/AGleft-eye.txt";
    }
    else if(g_cal_type == CalibrateType::EyeArmRight)
    {
        eye2hand = true;
        qs = tr("眼右臂");
        tt = TransformType::Eye2ArmRight;
        cam_path = m_data_path + "/eye-AGright";
        arm_path = m_data_path + "/AGright-eye.txt";
    }
    else if(g_cal_type == CalibrateType::ChestArmLeft)
    {
        eye2hand = true;
        qs = tr("胸左臂");
        tt = TransformType::Chest2ArmLeft;
        cam_path = m_data_path + "/chest-AGleft";
        arm_path = m_data_path + "/AGleft-chest.txt";
    }
    else if(g_cal_type == CalibrateType::ChestArmRight)
    {
        eye2hand = true;
        qs = tr("胸右臂");
        tt = TransformType::Chest2ArmRight;
        cam_path = m_data_path + "/chest-AGright";
        arm_path = m_data_path + "/AGright-chest.txt";
    }
    else if(g_cal_type == CalibrateType::ArmLeftGrip)
    {
        qs = tr("左臂相机");
        tt = TransformType::ArmLeftCamera2Grip;
        cam_path = m_data_path + "/Aleft-AGleft";
        arm_path = m_data_path + "/AGleft-Aleft.txt";
    }
    else if(g_cal_type == CalibrateType::ArmRightGrip)
    {
        qs = tr("右臂相机");
        tt = TransformType::ArmRightCamera2Grip;
        cam_path = m_data_path + "/Aright-AGright";
        arm_path = m_data_path + "/AGright-Aright.txt";
    }
    if(g_cal_type == CalibrateType::BaseFrontArm)
    {
        eye2hand = true;
        qs = tr("复合前臂(6轴)");
        tt = TransformType::BaseFront2Arm;
        cam_path = m_data_path + "/Bfront-arm";
        arm_path = m_data_path + "/arm.txt";
    }

    std::vector<cv::Mat> R_board2cam, t_board2cam;
    std::vector<cv::Mat> R_gripper2base, t_gripper2base;
    std::vector<bool> valid_ind;
    if(!getBoard2CameraFromFile(cam_path, R_board2cam, t_board2cam, valid_ind))
        return false;
    if(!getArmPoseFromFile(arm_path, R_gripper2base, t_gripper2base))
        return false;
    if(valid_ind.size() != R_gripper2base.size())
    {
        str = std::to_string(valid_ind.size()) + ":" +
                std::to_string(R_gripper2base.size());
        g_logger->error("Image num {} is not equal to arm pose num {}!",
                               valid_ind.size(), R_gripper2base.size());
        emit state(-113, QString::fromStdString(str));
        return false;
    }
    for(int i = valid_ind.size() - 1; i >= 0; --i)
        if(!valid_ind[i])
        {
            R_board2cam.erase(R_board2cam.begin() + i);
            t_board2cam.erase(t_board2cam.begin() + i);
            R_gripper2base.erase(R_gripper2base.begin() + i);
            t_gripper2base.erase(t_gripper2base.begin() + i);
        }
    if(R_board2cam.size() < 10)
    {
        g_logger->error("Not enough valid images and arm poses: {}!", R_board2cam.size());
        emit state(-114, QString::number(R_board2cam.size()));
        return false;
    }
    if(eye2hand)
    {
        for(uint i = 0; i < R_gripper2base.size(); ++i)
            inverseRt(R_gripper2base[i], t_gripper2base[i]);
    }

    std::vector<Pose3D> poses;
    std::vector<TransformType> tts;
    cv::Mat R_cam2gripper, t_cam2gripper;
    calibrateAndSave(tt,
                     R_gripper2base, t_gripper2base,
                     R_board2cam, t_board2cam,
                     poses, tts);

    g_logger->info("Calibrate {} succeed.", calibrateType2String(g_cal_type));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOffline3()
{
    QString cam1_path, cam2_path;
    QString qs;
    TransformType tt;
    if(g_cal_type == CalibrateType::BaseLeftFront)
    {
        qs  = tr("底盘左前");
        tt  = TransformType::BaseLeft2BaseFront;
        cam1_path = m_data_path + "/Bfront-Bleft";
        cam2_path = m_data_path + "/Bleft-Bfront";
    }
    else if(g_cal_type == CalibrateType::BaseRightFront)
    {
        qs  = tr("底盘右前");
        tt  = TransformType::BaseRight2BaseFront;
        cam1_path = m_data_path + "/Bfront-Bright";
        cam2_path = m_data_path + "/Bright-Bfront";
    }
    else if(g_cal_type == CalibrateType::BaseBackLeft)
    {
        qs  = tr("底盘后左");
        tt  = TransformType::BaseBack2BaseLeft;
        cam1_path = m_data_path + "/Bleft-Bback";
        cam2_path = m_data_path + "/Bback-Bleft";
    }
    else if(g_cal_type == CalibrateType::BaseBackRight)
    {
        qs  = tr("底盘后右");
        tt  = TransformType::BaseBack2BaseRight;
        cam1_path = m_data_path + "/Bright-Bback";
        cam2_path = m_data_path + "/Bback-Bright";
    }
    QString map_path = m_data_path + "/map.txt";
    std::map<int, TagPose> tag_map;
    if(!getTagMap(map_path, tag_map)) return false;

    AprilTag at(m_tag_type);
    std::vector<cv::Mat> R_tag2cam1, t_tag2cam1;
    std::vector<cv::Mat> R_tag2cam2, t_tag2cam2;
    std::vector<bool> valid_img;
    if(!getTag2CameraFromFile(cam1_path, at, tag_map, R_tag2cam1, t_tag2cam1, valid_img, 1))
        return false;
    if(!getTag2CameraFromFile(cam2_path, at, tag_map, R_tag2cam2, t_tag2cam2, valid_img, 1))
        return false;
    Pose3D pose1(R_tag2cam1.back(), t_tag2cam1.back());
    Pose3D pose2(R_tag2cam2.back(), t_tag2cam2.back());
    std::vector<Pose3D> poses;
    std::vector<TransformType> tts;

    Pose3D pose = pose1 * pose2.inverse();
    poses.push_back(pose);
    tts.push_back(tt);
    if(g_cal_type == CalibrateType::BaseLeftFront)
        m_left2front = pose;
    else if(g_cal_type == CalibrateType::BaseRightFront)
        m_right2front = pose;
    else if(g_cal_type == CalibrateType::BaseBackLeft)
    {
        if(m_left2front.isZero())
        {
            emit state(-122);
            g_logger->info("Need calibrate left2front before back2left.");
            return false;
        }
        pose = m_left2front * pose;
        poses.push_back(pose);
        tts.push_back(TransformType::BaseBack2BaseFront);
    }
    else if(g_cal_type == CalibrateType::BaseBackRight)
    {
        if(m_right2front.isZero())
        {
            emit state(-123);
            g_logger->info("Need calibrate right2front before back2right.");
            return false;
        }
        pose = m_right2front * pose;
        poses.push_back(pose);
        tts.push_back(TransformType::BaseBack2BaseFront);
    }

    g_logger->info("Calibrate {} offline succeed.", calibrateType2String(g_cal_type));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOffline4()
{
    std::string str;
    QString chest_path = m_data_path + "/chest-eye";
    QString eye_path   = m_data_path + "/eye-chest";
    QString qs = tr("眼胸");
    TransformType tt = TransformType::Eye2Head;

    std::vector<cv::Mat> R_board2chest, t_board2chest;
    std::vector<cv::Mat> R_board2eye,   t_board2eye;
    std::vector<bool> valid_chest, valid_eye;

    if(!getBoard2CameraFromFile(chest_path,
        R_board2chest, t_board2chest, valid_chest)) return false;
    if(!getBoard2CameraFromFile(eye_path,
        R_board2eye, t_board2eye, valid_eye)) return false;
    if(R_board2chest.size() != R_board2eye.size())
    {
        str = std::to_string(R_board2chest.size()) + ":" +
            std::to_string(R_board2eye.size());
        g_logger->error("Eye poses num need to be equal with chest ! {}", str);
        emit state(-106, QString::fromStdString(str));
        return false;
    }

    std::vector<Pose3D> eye2chests;
    for(uint j = 0; j < valid_chest.size(); ++j)
    {
        if(valid_chest[j] && valid_eye[j])
        {
            Pose3D board2chest(R_board2chest[j], t_board2chest[j]);
            Pose3D board2eye(R_board2eye[j], t_board2eye[j]);
            eye2chests.push_back(board2chest * board2eye.inverse());
        }
    }
    if(eye2chests.size() < 5)
    {
        g_logger->error("Not enough valid eye and chest images: {}!",
            eye2chests.size());
        emit state(-105, QString::number(eye2chests.size()));
        return false;
    }
    Pose3D eye2chest;
    g_logger->info("Get middle pose and verifing results of {} ...", transformType2String(tt));
    getMidPoseAndVerify(eye2chests, transformType2String(tt), &eye2chest);

    std::vector<Pose3D> poses{eye2chest, Pose3D()};
    std::vector<TransformType> tts{tt, TransformType::Chest2Neck};
    g_logger->info("Calibrate {} succeed. {}", calibrateType2String(g_cal_type),
        eye2chest.print("eye2chest"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOffline5()
{
    std::string str;
    QString front_path = m_data_path + "/Bfront-Base";
    QString qs = tr("底盘前中");
    TransformType tt = TransformType::BaseFront2Base;

    std::vector<cv::Mat> R_board2front, t_board2front;
    std::vector<bool> valid_front;
    if(!getBoard2CameraFromFile(front_path,
        R_board2front, t_board2front, valid_front)) return false;

    std::vector<Pose3D> board2base, delta_poses;
    for(uint i = 0; i < valid_front.size() - 1; i += 2)
        if(valid_front[i] && valid_front[i + 1])
        {
            Pose3D board2front0(R_board2front[i], t_board2front[i]);
            Pose3D board2front1(R_board2front[i + 1], t_board2front[i + 1]);
            Pose3D board2base0 = g_front2base * board2front0;
            Pose3D board2base1 = g_front2base * board2front1;
            board2base.push_back(board2base0);
            board2base.push_back(board2base1);
            if(board2base0.translation().x() - board2base1.translation().x() < 0.5)
                continue;

            double dx = board2base0.translation().x() - board2base1.translation().x();
            double dy = board2base0.translation().y() - board2base1.translation().y();
            double dz = board2base0.translation().z() - board2base1.translation().z();
            double dis = std::sqrt(dx * dx + dy * dy + dz * dz);
            double delta_yaw   = std::asin(-dy / dis);
            double delta_pitch = std::asin(dz / dis);
            delta_poses.push_back(Pose3D(0, 0, 0, delta_yaw, delta_pitch, 0));
        }
    Pose3D delta_pose;
    g_logger->info("Get middle pose and verifing results of {} ...", transformType2String(tt));
    getMidPoseAndVerify(delta_poses, transformType2String(tt), &delta_pose);
    Eigen::Vector3d trans_ori = g_front2base.translation();
    Pose3D front2base = delta_pose * g_front2base;
    front2base.setTranslation(trans_ori);

    std::stringstream ss;
    ss<<"Verify delta x:"<<std::endl;
    for(uint i = 0; i < board2base.size() - 1; i += 2)
    {
        Pose3D& board2base0 = board2base[i];
        Pose3D& board2base1 = board2base[i + 1];
        delta_pose = board2base0.inverse() * board2base1;
        ss<<"["<<i<<"] ("<<delta_pose.translation().x()<<" "<<delta_pose.translation().y()<<" "
            <<delta_pose.translation().z()<<")("<<delta_pose.eulerAngles().x() * 180 / M_PI<<" "
            <<delta_pose.eulerAngles().y() * 180 / M_PI<<" "
            <<delta_pose.eulerAngles().z() * 180 / M_PI<<")"<<std::endl;
    }
    g_logger->info(ss.str());

    std::vector<Pose3D> poses{front2base};
    std::vector<TransformType> tts{tt};
    g_logger->info("Calibrate {} succeed. {}", calibrateType2String(g_cal_type),
        front2base.print("front2base"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOffline6()
{
    std::string str;
    QString qs        = tr("复合眼躯干");
    TransformType tt  = TransformType::ArmJoint2_2Joint1;
    QString eye_path  = m_data_path + "/eye-body";
    QString body_path = m_data_path + "/body-eye";
    QString eye_filter("eye");

    QStringList body_formats = {"*.txt"};
    QList<QFileInfo> body_files  = collectFiles(body_path, body_formats);
    QList<QFileInfo> eye_folders = getFolders(eye_path, eye_filter);
    if(body_files.size() != eye_folders.size())
    {
        str = std::to_string(body_files.size()) + ":" +
            std::to_string(eye_folders.size());
        g_logger->error("Eye folders num need to be equal with body files! {}", str);
        emit state(-106, QString::fromStdString(str));
        return false;
    }
    uint joint_num, data_num;
    if(!getFolderStruct(eye_folders, joint_num, data_num))
    {
        g_logger->error("Eye folders structure error!");
        emit state(-106, QString::fromStdString(str));
        return false;
    }

    std::vector<std::vector<Pose3D>> end2bodys, board2eyes;
    for (int i = 0; i < eye_folders.size(); ++i)
    {
        std::vector<cv::Mat> R_end2body,  t_end2body;
        std::vector<cv::Mat> R_board2eye, t_board2eye;
        std::vector<bool> valid_eye;

        if(!getBodyPoseFromFile(body_files[i].absoluteFilePath(),
            R_end2body, t_end2body)) return false;
        if(!getBoard2CameraFromFile(eye_folders[i].absoluteFilePath(),
            R_board2eye, t_board2eye, valid_eye)) return false;
        if(R_end2body.size() != R_board2eye.size())
        {
            str = "[ " + std::to_string(i) + "] " +
                std::to_string(R_end2body.size()) + ":" +
                std::to_string(R_board2eye.size());
            g_logger->error("[{}] Body poses num need to be equal with eye! {}", i, str);
            emit state(-106, QString::fromStdString(str));
            return false;
        }

        std::vector<Pose3D> end2body, board2eye;
        for(uint j = 0; j < valid_eye.size(); ++j)
            if(valid_eye[j])
            {
                end2body.push_back(Pose3D(R_end2body[j], t_end2body[j]));
                board2eye.push_back(Pose3D(R_board2eye[j], t_board2eye[j]));
            }
        if(end2body.size() < 5)
        {
            g_logger->error("[{}] Not enough valid eye images: {}!", i,
                end2body.size());
            emit state(-105, QString::number(end2body.size()));
            return false;
        }
        end2bodys.push_back(end2body);
        board2eyes.push_back(board2eye);
    }

    std::vector<Pose3D> eye2joints;
    Pose3D eye2base(-0.22, 0.2654, 1.269, 0.0, -110.0 * M_PI / 180, 0.0);
    Pose3D joint3base(-0.22, 0.34, 1.2359, 0.0, 0.0, 90.0 * M_PI / 180);
    Pose3D joint2base(-0.22, 0.34, 1.1621, 0.0, 0.0, 0.0);
    eye2joints.push_back(eye2base);
    eye2joints.push_back(joint2base.inverse() * eye2base);
    eye2joints.push_back(joint3base.inverse() * eye2base);
    for(uint i = 0; i < data_num; ++i)
    {
        std::vector<Pose3D> eye_deltas, body_deltas;
        for(uint j = i * data_num; j < end2bodys.size() && j < (i + 1) * data_num; ++j)
            for(uint k = 0; k < end2bodys[j].size() - 1; ++k)
                for(uint m = k + 1; m < end2bodys[j].size(); ++m)
                {
                    Pose3D eye_delta  = board2eyes[j][m] * board2eyes[j][k].inverse();
                    Pose3D body_delta = end2bodys[j][m].inverse() * end2bodys[j][k];
                    eye_deltas.push_back(eye_delta);
                    body_deltas.push_back(body_delta);
                }
        DeltaObsCalib doc;
        doc.doCalibByG2o(body_deltas, eye_deltas, eye2joints[i]);
        g_logger->info("{}/{} Original result {}", i + 1, data_num,
                       eye2joints[i].print("eye2joint" + std::to_string(i + 1)));

        std::vector<Pose3D> verify_poses;
        for(uint j = i * data_num; j < end2bodys.size() && j < (i + 1) * data_num; ++j)
        {
            for(uint k = 0; k < end2bodys[j].size(); ++k)
            {
                Pose3D board2body = end2bodys[j][k] * eye2joints[i] * board2eyes[j][k];
                verify_poses.push_back(board2body);
//                if(i != 0 || j != 1) continue;
//                g_logger->info("Original [{}][{}][{}]:", i+1, j % data_num+1, k+1);
//                g_logger->info("{}", end2bodys[j][k].print("end2bodys"));
//                g_logger->info("{}", board2eyes[j][k].print("board2eyes"));
            }
            g_logger->info("[{}/{}/{}] Verifing results of {} ...", j % data_num + 1, i + 1,
                data_num, "eye2joint" + std::to_string(i + 1));
            getMidPoseAndVerify(verify_poses, "eye2joint" + QString::number(i + 1));
            verify_poses.clear();
        }
    }

    std::vector<TransformType> tts{tt, static_cast<TransformType>(tt+1),
                static_cast<TransformType>(tt+2)};
    std::vector<Pose3D> poses;
    poses.push_back(eye2joints[0] * eye2joints[1].inverse());
    poses.push_back(eye2joints[1] * eye2joints[2].inverse());
    poses.push_back(eye2joints[2]);
    g_logger->info("Calibrate {} succeed. \n{}\n{}\n{}", calibrateType2String(g_cal_type),
        poses[0].print("joint2_2joint1"), poses[1].print("joint3_2joint2"),
        poses[2].print("eye2joint3"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateOffline7()
{
    std::string str;
    QString qs         = tr("复合前躯干");
    TransformType tt   = TransformType::BaseFront2Body;
    QString eye_path   = m_data_path + "/eye-Bfront";
    QString front_path = m_data_path + "/Bfront-eye";
    QString body_path  = m_data_path + "/body.txt";

    std::vector<cv::Mat> R_end2body,    t_end2body;
    std::vector<cv::Mat> R_board2eye,   t_board2eye;
    std::vector<cv::Mat> R_board2front, t_board2front;
    std::vector<bool> valid_eye, valid_front;

    if(!getBodyPoseFromFile(body_path, R_end2body, t_end2body, true)) return false;
    if(!getBoard2CameraFromFile(eye_path,
        R_board2eye, t_board2eye, valid_eye)) return false;
    if(!getBoard2CameraFromFile(front_path,
        R_board2front, t_board2front, valid_front)) return false;
    if(R_board2front.size() != R_board2eye.size() ||
            R_board2front.size() != R_end2body.size())
    {
        str = std::to_string(R_board2eye.size()) + ":" +
            std::to_string(R_board2front.size()) + ":" +
            std::to_string(R_end2body.size());
        g_logger->error("Eye poses num need to be equal with front and end ! {}", str);
        emit state(-106, QString::fromStdString(str));
        return false;
    }

    std::vector<Pose3D> front2bodys;
    for(uint j = 0; j < valid_eye.size(); ++j)
    {
        if(valid_eye[j] && valid_front[j])
        {
            Pose3D board2eye(R_board2eye[j], t_board2eye[j]);
            Pose3D board2front(R_board2front[j], t_board2front[j]);
            Pose3D end2body(R_end2body[j], t_end2body[j]);
            front2bodys.push_back(end2body * board2eye * board2front.inverse());
        }
    }
    if(front2bodys.size() < 5)
    {
        g_logger->error("Not enough valid eye and front images: {}!",
            front2bodys.size());
        emit state(-105, QString::number(front2bodys.size()));
        return false;
    }
    Pose3D front2body;
    g_logger->info("Get middle pose and verifing results of {} ...", transformType2String(tt));
    getMidPoseAndVerify(front2bodys, transformType2String(tt), &front2body);

    std::vector<Pose3D> poses{front2body};
    std::vector<TransformType> tts{tt};
    g_logger->info("Calibrate {} succeed. {}", calibrateType2String(g_cal_type),
        front2body.print("front2body"));
    emit state(100, qs);
    emit freshCalibrate(poses, tts);
    return true;
}

bool Calibrate::calibrateBodyArm()
{
    if(!loadCalibrations(g_front2body, TransformType::BaseFront2Body) ||
       !loadCalibrations(g_front2arm, TransformType::BaseFront2Arm))
    {
        emit state(-125);
        return false;
    }
    Pose3D body2arm = g_front2arm * g_front2body.inverse();

    std::vector<Pose3D> poses{body2arm};
    std::vector<TransformType> tts{TransformType::Body2Arm};
    g_logger->info("Calibrate {} succeed. {}", calibrateType2String(g_cal_type),
        body2arm.print("front2body"));
    emit state(100, "复合躯干臂");
    emit freshCalibrate(poses, tts);
    return true;
}

void Calibrate::calibrateAndSave(TransformType tt,
                      std::vector<cv::Mat> &R_gripper2base,
                      std::vector<cv::Mat> &t_gripper2base,
                      std::vector<cv::Mat> &R_target2cam,
                      std::vector<cv::Mat> &t_target2cam,
                      std::vector<Pose3D>  &poses,
                      std::vector<TransformType> &tts)
{
    std::string str;

    // ---- 输入校验：剔除退化/非有限旋转矩阵，避免 OpenCV 在 handEye 里抛异常 ----
    auto valid_R = [](const cv::Mat &R) {
        if (R.rows != 3 || R.cols != 3) return false;
        cv::Mat R64;
        R.convertTo(R64, CV_64F);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                if (!std::isfinite(R64.at<double>(r, c))) return false;
        double d = cv::determinant(R64);
        return std::fabs(std::fabs(d) - 1.0) < 1e-2;
    };
    size_t n_in = R_gripper2base.size();
    std::vector<cv::Mat> Rg, tg, Rc, tc;
    for (size_t i = 0; i < n_in; ++i)
    {
        bool ok = valid_R(R_gripper2base[i]) && valid_R(R_target2cam[i]) &&
                  t_gripper2base[i].total() == 3 && t_target2cam[i].total() == 3;
        if (!ok)
        {
            g_logger->warn("Drop invalid hand-eye sample #{} (degenerate rotation).", i);
            continue;
        }
        Rg.push_back(R_gripper2base[i]); tg.push_back(t_gripper2base[i]);
        Rc.push_back(R_target2cam[i]);   tc.push_back(t_target2cam[i]);
    }
    if (Rg.size() < 3)
    {
        g_logger->error("Not enough valid samples for hand-eye: {}!", Rg.size());
        return;
    }
    // 姿态多样性检查
    double max_ang = 0;
    for (size_t i = 1; i < Rg.size(); ++i)
    {
        cv::Mat dR = Rg[0].t() * Rg[i];
        double tr = cv::trace(dR)[0];
        double ang = std::acos(std::max(-1.0, std::min(1.0, (tr - 1) / 2))) * 180 / M_PI;
        max_ang = std::max(max_ang, ang);
    }
    g_logger->info("Hand-eye samples: {} valid, max rotation spread {:.1f} deg.",
                   Rg.size(), max_ang);

    static QStringList methods_str{"tasi", "park", "horaud", "andreff", "daniilidis"};
    static std::vector<cv::HandEyeCalibrationMethod> methods = {
        cv::CALIB_HAND_EYE_TSAI,
        cv::CALIB_HAND_EYE_PARK,
        cv::CALIB_HAND_EYE_HORAUD,
        cv::CALIB_HAND_EYE_ANDREFF,
        cv::CALIB_HAND_EYE_DANIILIDIS
    };
    std::vector<Pose3D> target2base;
    for(int i = 0; i < 5; ++i)
    {
        str = "method[" + std::to_string(i) + "] " + methods_str[i].toStdString() + ":\n";
        cv::Mat R_cam2gripper, t_cam2gripper;
        try
        {
            cv::calibrateHandEye(Rg, tg, Rc, tc,
                             R_cam2gripper, t_cam2gripper, methods[i]);
        }
        catch (const cv::Exception &e)
        {
            g_logger->warn("hand-eye method[{}] {} failed: {}", i, methods_str[i].toStdString(), e.what());
            continue;
        }
        Pose3D pose(R_cam2gripper, t_cam2gripper);
        if(i == 1)
        {
            poses.push_back(pose);
            tts.push_back(tt);
            for(uint j = 0; j < R_target2cam.size(); ++j)
            {
                Pose3D gripper2base(R_gripper2base[j], t_gripper2base[j]);
                Pose3D target2cam(R_target2cam[j], t_target2cam[j]);
                target2base.push_back(gripper2base * pose * target2cam);
            }
            getMidPoseAndVerify(target2base, transformType2String(tt));
        }
        str += pose.print(transformType2String(tt).toStdString());

        g_logger->info(str);
    }
}

void Calibrate::getMidPoseAndVerify(std::vector<Pose3D>& poses, QString type, Pose3D *pose)
{
    if (poses.empty())
    {
        emit state(-124, type);
        g_logger->error("{}: verify results empty!", type);
        return;
    }

    std::vector<double> x_vec, y_vec, z_vec, yaw_vec, pitch_vec, roll_vec;
    for (uint i = 0; i < poses.size(); ++i)
    {
        x_vec.push_back(poses[i].translation().x());
        y_vec.push_back(poses[i].translation().y());
        z_vec.push_back(poses[i].translation().z());
        yaw_vec.push_back(poses[i].eulerAngles().x());
        pitch_vec.push_back(poses[i].eulerAngles().y());
        roll_vec.push_back(poses[i].eulerAngles().z());
    }

    std::sort(x_vec.begin(), x_vec.end());
    std::sort(y_vec.begin(), y_vec.end());
    std::sort(z_vec.begin(), z_vec.end());
    std::sort(yaw_vec.begin(),   yaw_vec.end());
    std::sort(pitch_vec.begin(), pitch_vec.end());
    std::sort(roll_vec.begin(),  roll_vec.end());
    int mid = x_vec.size() / 2;
    if(pose)
        *pose = Pose3D(x_vec[mid], y_vec[mid], z_vec[mid],
            yaw_vec[mid], pitch_vec[mid], roll_vec[mid]);

    std::stringstream ss;
    ss<<"Error statistics (relative to median) of "<<type.toStdString()<<":"<< std::endl
        <<"x range: ["<<x_vec.front()<<", "<<x_vec.back()<<"] mid: "<<x_vec[mid]<< std::endl
        <<"y range: ["<<y_vec.front()<<", "<<y_vec.back()<<"] mid: "<<y_vec[mid]<< std::endl
        <<"z range: ["<<z_vec.front()<<", "<<z_vec.back()<<"] mid: "<<z_vec[mid]<< std::endl
        <<"yaw   range: ["<<yaw_vec.front()   * 180 / M_PI<<", "<<yaw_vec.back()   * 180 / M_PI
        <<"] mid: "<<yaw_vec[mid] * 180 / M_PI<< std::endl
        <<"pitch range: ["<<pitch_vec.front() * 180 / M_PI<<", "<<pitch_vec.back() * 180 / M_PI
        <<"] mid: "<<pitch_vec[mid] * 180 / M_PI<< std::endl
        <<"roll  range: ["<<roll_vec.front()  * 180 / M_PI<<", "<<roll_vec.back()  * 180 / M_PI
        <<"] mid: "<<roll_vec[mid] * 180 / M_PI<< std::endl;
    for(uint i = 0; i < x_vec.size(); ++i)
        ss<<std::setprecision(5)<<"("<<x_vec[i]-x_vec[mid]<<" "<<y_vec[i]-y_vec[mid]<<" "
            <<z_vec[i]-z_vec[mid]<<")("<<(yaw_vec[i]-yaw_vec[mid]) * 180 / M_PI<<" "
            <<(pitch_vec[i]-pitch_vec[mid]) * 180 / M_PI<<" "
            <<(roll_vec[i]-roll_vec[mid]) * 180 / M_PI<<")"<< std::endl;
    g_logger->info(ss.str());
}

/******* get board2camera pose ********/
bool Calibrate::getBoard2Camera(cv::Mat &img, cv::Mat &intrinsic, cv::Mat &dist,
    cv::Size board_size, double board_step, cv::Mat &R, cv::Mat &t)
{
    if (img.empty())
    {
        g_logger->error("Read image failed!");
        return false;
    }
    cv::Mat gray_img;
    if(img.channels() == 3) cv::cvtColor(img, gray_img, cv::COLOR_BGR2GRAY);
    else
    {
        gray_img = img.clone();
        cv::cvtColor(gray_img, img, cv::COLOR_GRAY2BGR);
    }
    // 检测角点
    std::vector<cv::Point2f> corners;
    bool found_corners = findChessboardCornersSB(
                gray_img, board_size, corners,
                cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY
    );
    cv::Size draw_size = board_size;
    if (!found_corners)
    {
        g_logger->warn("Could not find corners!");
        return false;
    }

    // -------------------------------
    // 核心部分：构建3D世界坐标 & PnP解算
    // -------------------------------
    std::vector<cv::Point3f> objectPoints;
    for (int y = 0; y < board_size.height; ++y)
        for (int x = 0; x < board_size.width; ++x)
        {
            // 构建Z=0平面的世界坐标（右手坐标系）
            objectPoints.emplace_back(cv::Point3f(
                static_cast<float>(x * board_step),
                static_cast<float>(y * board_step),
                0.0f));
        }
    // 使用 solvePnPRansac 进行PnP解算
    std::vector<int> inliers;
    cv::Mat rvec;
    solvePnPRansac(objectPoints, corners, intrinsic, dist, rvec, t, false, 100, 2.0, 0.99, inliers);
    // 转换为旋转矩阵
    Rodrigues(rvec, R);

    for (size_t i = 0; i < inliers.size(); i++)
        circle(img, corners[inliers[i]], 5, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
    // 显示检测到的角点
    drawChessboardCorners(img, draw_size, cv::Mat(corners), found_corners);
    cv::putText(img, "0", corners[0], cv::FONT_HERSHEY_SIMPLEX, 2.5, cv::Scalar(70, 220, 200), 4);
    cv::putText(img, "1", corners[4], cv::FONT_HERSHEY_SIMPLEX, 2.5, cv::Scalar(50, 230, 170), 4);
    cv::putText(img, "E", corners.back(), cv::FONT_HERSHEY_SIMPLEX, 2.5, cv::Scalar(20, 240, 150), 4);
    return true;
}

/******* images and poses from live ********/
bool Calibrate::getBoard2CameraLive(QString &cam_name,
    cv::Mat &intrinsic, cv::Mat &dist_coffs,
    cv::Mat &R_board2cam, cv::Mat &t_board2cam, cv::Mat &img)
{
    cv::Mat temp;
    {
        QMutexLocker locker(&g_cam_lock);
        temp = g_cam_imgs[cam_name].img.clone();
    }
    ImageData img_data;
    img_data.img = temp.clone();
    emit freshImg(img_data, 0);
    img = temp.clone();
    if(!getBoard2Camera(temp, intrinsic, dist_coffs, m_board_size, m_board_step,
        R_board2cam, t_board2cam))
        return false;
    img_data.img = temp.clone();
    emit freshImg(img_data, 0);
    if(g_cal_show_img) QThread::msleep(1500);
    else QThread::msleep(200);
    return true;
}

bool Calibrate::getTag2CameraLive(QString &cam_name, AprilTag &at,
                           cv::Mat &intrinsic, cv::Mat &dist_coffs,
                           std::map<int, TagPose> &tag_map,
                           cv::Mat &R_tag2cam, cv::Mat &t_tag2cam,
                           cv::Mat &img, int type)
{
    cv::Mat temp;
    {
        QMutexLocker locker(&g_cam_lock);
        temp = g_cam_imgs[cam_name].img.clone();
    }
    ImageData img_data;
    img_data.img = temp.clone();
    emit freshImg(img_data, 0);
    img = temp.clone();
    bool flag = at.tag2Camera(intrinsic, dist_coffs, tag_map, temp, R_tag2cam, t_tag2cam, cam_name);
    img_data.img = temp.clone();
    emit freshImg(img_data, 0);
    if(g_cal_show_img) QThread::msleep(2000);
    if(type == 1 && flag == false)
    {
        emit state(-103, cam_name);
        g_logger->error("[{}] get tag2Camera failed!", cam_name);
        return false;
    }
    return flag;
}

bool Calibrate::getCamParamLive(const QString &cam, cv::Mat &intrinsic, cv::Mat &dist_coffs)
{
    QJsonObject obj = g_cam_params[cam];
    if (!obj.contains("RGB_Sensor_Intrinsic") || !obj.contains("RGB_Sensor_Distortion_Coefficient"))
    {
        emit state(-115, cam);
        g_logger->error("[{}] Get parameter failed!", cam);
        return false;
    }
    // 获取RGB内参
    QJsonObject rgbIntrinsic = obj["RGB_Sensor_Intrinsic"].toObject();
    double fx = rgbIntrinsic["fx"].toDouble();
    double fy = rgbIntrinsic["fy"].toDouble();
    double cx = rgbIntrinsic["cx"].toDouble();
    double cy = rgbIntrinsic["cy"].toDouble();
    intrinsic = (cv::Mat_<double>(3, 3) << fx,  0, cx,
                                            0, fy, cy,
                                            0,  0,  1);
    // 获取RGB畸变系数
    QJsonObject rgbDistortion = obj["RGB_Sensor_Distortion_Coefficient"].toObject();
    double k1 = rgbDistortion["k1"].toDouble();
    double k2 = rgbDistortion["k2"].toDouble();
    double k3 = rgbDistortion["k3"].toDouble();
    double p1 = rgbDistortion["p1"].toDouble();
    double p2 = rgbDistortion["p2"].toDouble();
    dist_coffs = (cv::Mat_<double>(5, 1) << k1, k2, p1, p2, k3);
    g_logger->info("[{}] Get parameter succeed.", cam);
//    std::cout<<cam.toStdString() + "-intrinsic: "<<intrinsic<<std::endl;
//    std::cout<<cam.toStdString() + "-dist_coffs: "<<dist_coffs<<std::endl;
    return true;
}

void Calibrate::saveImgLive(QString &cam_name, cv::Mat &img)
{
    bool save_once = false;
    QString path;
    switch (g_cal_type) {
    case CalibrateType::EyeNeckChest:
        if(cam_name == "eye")        path = "eye-neck-chest/eye";
        else if(cam_name == "chest") path = "chest-neck-eye/chest";
        path += QString::number(m_online1_times);
        break;
    case CalibrateType::ChestWaistBase:
        if(cam_name == "chest")       path = "chest-Bfront/chest";
        else if(cam_name == "Bfront") path = "Bfront-chest/Bfront";
        path += QString::number(m_online1_times);
        break;
    case CalibrateType::EyeArmLeft:    path = "eye-AGleft";     break;
    case CalibrateType::EyeArmRight:   path = "eye-AGright";    break;
    case CalibrateType::ChestArmLeft:  path = "chest-AGleft";   break;
    case CalibrateType::ChestArmRight: path = "chest-AGright";  break;
    case CalibrateType::ArmLeftGrip:   path = "Aleft-AGleft";   break;
    case CalibrateType::ArmRightGrip:  path = "Aright-AGright"; break;
    case CalibrateType::EyeChest:
        if(cam_name == "eye") path = "eye-chest";
        else if(cam_name == "chest") path = "chest-eye";
        break;
    case CalibrateType::BaseLeftFront:
        if(cam_name == "Bfront") path = "Bfront-Bleft";
        else if(cam_name == "Bleft") path = "Bleft-Bfront";
        save_once = true;
        break;
    case CalibrateType::BaseRightFront:
        if(cam_name == "Bfront") path = "Bfront-Bright";
        else if(cam_name == "Bright") path = "Bright-Bfront";
        save_once = true;
        break;
    case CalibrateType::BaseBackLeft:
        if(cam_name == "Bback") path = "Bback-Bleft";
        else if(cam_name == "Bleft") path = "Bleft-Bback";
        save_once = true;
        break;
    case CalibrateType::BaseBackRight:
        if(cam_name == "Bback") path = "Bback-Bright";
        else if(cam_name == "Bright") path = "Bright-Bback";
        save_once = true;
        break;
    case CalibrateType::BaseFrontBase: path = "Bfront-Base";
    }
    path = m_save_data + path;
    ensureDirExists(path);

    QString img_name("1.png");
    if(save_once == false) img_name = QString::number(m_save_ind) + ".png";
    QString img_path = path + "/" + img_name;
    g_logger->info("Save image to {}.", img_path);
    saveImgWithQfile(img, img_path);

    QString param_path(path + "/cam_param.json");
    if (!QFile::exists(param_path)) saveJson(g_cam_params[cam_name], param_path);
    param_path = path + "/board_param.json";
    if (!QFile::exists(param_path))
    {
        QJsonObject obj, board_param;
        board_param["inner_corner_cols"] = m_board_size.width;
        board_param["inner_corner_rows"] = m_board_size.height;
        board_param["grid_size"] = m_board_step;
        obj["board_param"] = board_param;
        saveJson(obj, param_path);
    }
}

void Calibrate::savePosesLive(Pose3D &pose, std::vector<float> *joints)
{
    bool arm_pose = true;
    QString path, file_name;
    switch (g_cal_type) {
    case CalibrateType::EyeNeckChest:
        path = "neck";
        file_name = "neck" + QString::number(m_online1_times);
        arm_pose = false;
        break;
    case CalibrateType::ChestWaistBase:
        path = "body";
        file_name = "body" + QString::number(m_online1_times);
        arm_pose = false;
        break;
    case CalibrateType::EyeArmLeft:    file_name = "AGleft-eye";     break;
    case CalibrateType::EyeArmRight:   file_name = "AGright-eye";    break;
    case CalibrateType::ChestArmLeft:  file_name = "AGleft-chest";   break;
    case CalibrateType::ChestArmRight: file_name = "AGright-chest";  break;
    case CalibrateType::ArmLeftGrip:   file_name = "AGleft-Aleft";   break;
    case CalibrateType::ArmRightGrip:  file_name = "AGright-Aright"; break;
    default: break;
    }
    path = m_save_data + path;
    ensureDirExists(path);
    path += file_name + ".txt";
    g_logger->info("Save pose to {}: \n{}", path, pose.print());

    QFile file(path);
    bool file_exists = file.exists();
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Append))
    {
        g_logger->error("Could not open: {}, error: {}!", path, file.errorString());
        return;
    }

    QTextStream out(&file);
    if(!file_exists && g_fold_version && g_cal_type == CalibrateType::ChestWaistBase)
        out << QString("length1 %1 length2 %2\n").arg(g_fold_calf).arg(g_fold_thigh);
    QString line;
    if(arm_pose)
    {
        line = QString("%1,%2,%3,%4,%5,%6")
                .arg(pose.translation().x())
                .arg(pose.translation().y())
                .arg(pose.translation().z())
                .arg(pose.eulerAngles().z() * 180 / M_PI)
                .arg(pose.eulerAngles().y() * 180 / M_PI)
                .arg(pose.eulerAngles().x() * 180 / M_PI);
    }
    else
    {
        if(joints == nullptr)
        {
            file.close();
            g_logger->error("savePosesLive failed due to joints is null!");
            return;
        }
        if(g_fold_version && g_cal_type == CalibrateType::ChestWaistBase)
            line = QString("%1 %2 %3 %4")
                .arg(m_save_ind)
                .arg((*joints)[0])
                .arg((*joints)[1])
                .arg((*joints)[2]);
        else if(g_cal_type == CalibrateType::EyeNeckChest)
            line = QString("%1 %2 %3")
                .arg(m_save_ind)
                .arg((*joints)[0])
                .arg((*joints)[1]);
    }
    out << line << "\n";
    file.close();
}

void Calibrate::saveTagMapLive(std::map<int, TagPose> &tag_map)
{
    ensureDirExists(m_save_data);
    QString path = m_save_data + "map.txt";
    g_logger->info("Save map to {}.", path);
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Append))
    {
        g_logger->error("Could not open: {}, error: {}!", path, file.errorString());
        return;
    }
    QTextStream out(&file);
    QString line;
    for (auto& pair : tag_map)
    {
        int ind = pair.first;
        Pose3D& pose = pair.second.pose;
        line = QString("tag %1 %2 %3 %4 %5 %6 %7 %8")
                .arg(ind)
                .arg(pose.translation().x())
                .arg(pose.translation().y())
                .arg(pose.translation().z())
                .arg(pose.quaternion().x())
                .arg(pose.quaternion().y())
                .arg(pose.quaternion().z())
                .arg(pose.quaternion().w());
        out << line << "\n";
    }
    file.close();
}

/******* images and poses from file ********/
bool Calibrate::getBoard2CameraFromFile(const QString &path,
    std::vector<cv::Mat> &R_board2cam, std::vector<cv::Mat> &t_board2cam,
    std::vector<bool> &valid_ind)
{
    cv::Mat intrinsic, dist_coffs;
    if(!getCamParamFromFile(path + "/cam_param.json", intrinsic, dist_coffs)) return false;
    if(!getBoardParamFromFile(path + "/board_param.json", m_board_size, m_board_step)) return false;

    QStringList image_formats = {"*.png", "*.jpg", "*.jpeg"};
    QList<QFileInfo> images = collectFiles(path, image_formats);

    cv::Mat R, t;
    foreach (const QFileInfo &file, images)
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.",
                calibrateType2String(g_cal_type));
            return false;
        }
        cv::Mat img = cv::imread(file.absoluteFilePath().toStdString());
        if(getBoard2Camera(img, intrinsic, dist_coffs, m_board_size, m_board_step, R, t))
            valid_ind.push_back(1);
        else
            valid_ind.push_back(0);
        R_board2cam.push_back(R.clone());
        t_board2cam.push_back(t.clone());

        ImageData img_data;
        img_data.img = img.clone();
        emit freshImg(img_data, 0);
        if(g_cal_show_img) QThread::msleep(2000);
    }
    g_logger->info("Get board2camera succeed from '{}' with size: {}.",
        path, valid_ind.size());
    return true;
}

bool Calibrate::getTag2CameraFromFile(const QString &path, AprilTag &at,
                           std::map<int, TagPose> &tag_map,
                           std::vector<cv::Mat> &R_tag2cam,
                           std::vector<cv::Mat> &t_tag2cam,
                           std::vector<bool> &valid_ind, int type)
{
    cv::Mat intrinsic, dist_coffs;
    if(!getCamParamFromFile(path + "/cam_param.json", intrinsic, dist_coffs)) return false;
    if(type == 1)
    {
        QString temp = path + "/1.png";
        if (!QFile::exists(temp))
        {
            temp = path + "/rgb.png";
            if (!QFile::exists(temp))
            {
                emit state(-110, temp);
                g_logger->error("Down camera image does not exist: {}!", temp);
                return false;
            }
        }
        cv::Mat R, t;
        cv::Mat img = cv::imread(temp.toStdString());
        if(!at.tag2Camera(intrinsic, dist_coffs, tag_map, img, R, t, temp))
        {
            emit state(-103, path);
            g_logger->error("Down camera get tag2Camera failed: {}!", temp);
            return false;
        }
        R_tag2cam.push_back(R.clone());
        t_tag2cam.push_back(t.clone());
        ImageData img_data;
        img_data.img = img.clone();
        emit freshImg(img_data, 0);
        if(g_cal_show_img) QThread::msleep(2000);
        g_logger->info("Get down tag2camera from '{}' succeed.", path);
        return true;
    }

    QStringList image_formats = {"*.png", "*.jpg", "*.jpeg"};
    QList<QFileInfo> images = collectFiles(path, image_formats);

    cv::Mat R, t;
    foreach (const QFileInfo &file, images)
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.",
                                   calibrateType2String(g_cal_type));
            return false;
        }
        cv::Mat img = cv::imread(file.absoluteFilePath().toStdString());
        if(at.tag2Camera(intrinsic, dist_coffs, tag_map, img, R, t, file.absoluteFilePath()))
            valid_ind.push_back(1);
        else
            valid_ind.push_back(0);
        R_tag2cam.push_back(R.clone());
        t_tag2cam.push_back(t.clone());
        ImageData img_data;
        img_data.img = img.clone();
        emit freshImg(img_data, 0);
        if(g_cal_show_img) QThread::msleep(2000);
    }
    g_logger->info("Get up tag2camera succeed from '{}' with size {}.",
        path, valid_ind.size());
    return true;
}

bool Calibrate::getArmPoseFromFile(const QString &path,
                         std::vector<cv::Mat> &R_gripper2base,
                         std::vector<cv::Mat> &t_gripper2base)
{
    if (!QFile::exists(path))
    {
        emit state(-111, path);
        g_logger->error("Arm pose file does not exist: {}!", path);
        return false;
    }
    std::ifstream is(path.toStdString());
    if(is.is_open() == false)
    {
        emit state(-112, path);
        g_logger->error("Open arm pose file failed: {}!", path);
        return false;
    }

    std::string line_str;
    cv::Mat R, t;
    while(getline(is, line_str))
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.",
                                   calibrateType2String(g_cal_type));
            return false;
        }
        std::vector<std::string> words = splitString(line_str);
        if(words.size() == 1) words = splitString(line_str, ',');
        if(words.size() == 6)
        {
            Pose3D pose;
            pose.setTranslation(Eigen::Vector3d(
                    atof(words[0].c_str()),
                    atof(words[1].c_str()),
                    atof(words[2].c_str())
                    ));
            pose.setEulerAngles(
                    atof(words[5].c_str()) * M_PI / 180,
                    atof(words[4].c_str()) * M_PI / 180,
                    atof(words[3].c_str()) * M_PI / 180
                    );
            R_gripper2base.push_back(pose.rotationMat().clone());
            t_gripper2base.push_back(pose.translationMat().clone());
        }
    }
    is.close();
    g_logger->info("Get arm pose succeed from '{}' with size: {}.",
        path, R_gripper2base.size());
    return true;
}

bool Calibrate::getBodyPoseFromFile(const QString &path,
    std::vector<cv::Mat> &R_end2base, std::vector<cv::Mat> &t_end2base, bool need_calib)
{
    if (!QFile::exists(path))
    {
        emit state(-109, path);
        g_logger->error("Body pose file does not exist: {}!", path);
        return false;
    }
    std::ifstream is(path.toStdString());
    if(is.is_open() == false)
    {
        emit state(-104, path);
        g_logger->error("Open body pose file failed: {}!", path);
        return false;
    }
    if(need_calib)
    {
        g_eye2joints.resize(3);
        if(!loadCalibrations(g_eye2joints[0], TransformType::ArmJoint2_2Joint1) ||
           !loadCalibrations(g_eye2joints[1], TransformType::ArmJoint3_2Joint2) ||
           !loadCalibrations(g_eye2joints[2], TransformType::Eye2ArmJoint3))
        {
            emit state(-125, path);
            return false;
        }
    }

    double length1 = 0;
    double length2 = 0;
    std::string line_str;
    cv::Mat R, t;
    while(getline(is, line_str))
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        if(!g_cal_start.load())
        {
            emit state(-116);
            g_logger->warn("Manually stopped calibration {}.",
                calibrateType2String(g_cal_type));
            return false;
        }
        std::vector<std::string> words = splitString(line_str);
        if(need_calib && words.size() == 3)
        {
            double deg1 = atof(words[0].c_str());
            double deg2 = atof(words[1].c_str());
            double deg3 = atof(words[2].c_str());
            Pose3D pose1, pose2, pose3;
            pose1.setTranslation(Eigen::Vector3d(0, 0, 0));
            pose1.setEulerAngles(deg1 * M_PI / 180, 0, 0);
            pose2.setTranslation(Eigen::Vector3d(0, 0, 0));
            pose2.setEulerAngles(deg2 * M_PI / 180, 0, 0);
            pose3.setTranslation(Eigen::Vector3d(0, 0, 0));
            pose3.setEulerAngles(deg3 * M_PI / 180, 0, 0);
            Pose3D pose = pose1 * g_eye2joints[0] * pose2 * g_eye2joints[1] * pose3 * g_eye2joints[2];
            R_end2base.push_back(pose.rotationMat().clone());
            t_end2base.push_back(pose.translationMat().clone());
        }
        else if(words.size() == 4 && words[0] == "length1")
        {
            length1 = atof(words[1].c_str());
            length2 = atof(words[3].c_str());
        }
        else if(words.size() == 4 && words[0] != "length1")
        {
            Pose3D pose1, pose2, pose3;
            double pitch_deg1 = atof(words[1].c_str());
            double pitch_deg2 = atof(words[2].c_str());
            double pitch_deg3 = atof(words[3].c_str());
//            std::cout<<"\n"<<words[0]<<" "<<"pitch_deg1 "<< pitch_deg1 <<" pitch_deg2 "<< pitch_deg2 <<" pitch_deg3 "<< pitch_deg3<<std::endl;
            pose1.setTranslation(Eigen::Vector3d(0, 0, 0));
            pose1.setEulerAngles(0, pitch_deg1 * M_PI / 180, 0);
            pose2.setTranslation(Eigen::Vector3d(0, 0, length1));
            pose2.setEulerAngles(0, pitch_deg2 * M_PI / 180, 0);
            pose3.setTranslation(Eigen::Vector3d(0, 0, length2));
            pose3.setEulerAngles(0, pitch_deg3 * M_PI / 180, 0);

            Pose3D pose = pose1 * pose2 * pose3;
            R_end2base.push_back(pose.rotationMat().clone());
            t_end2base.push_back(pose.translationMat().clone());
        }
        else if(words.size() == 3)
        {
            Pose3D pose;
            double yaw   = atof(words[0].c_str());
            double pitch = atof(words[1].c_str());
            double roll  = atof(words[2].c_str());
//            std::cout<<"\n"<<yaw<<" "<<pitch<<" "<<roll<<std::endl;
            pose.setTranslation(Eigen::Vector3d(0, 0, 0));
            pose.setEulerAngles(yaw * M_PI / 180, pitch * M_PI / 180, roll * M_PI / 180);

            R_end2base.push_back(pose.rotationMat().clone());
            t_end2base.push_back(pose.translationMat().clone());

//            g_logger->info("Body pose: {}", pose.print());
        }
    }
    is.close();
    g_logger->info("Get body pose succeed from '{}' with size {}.",
        path, R_end2base.size());
    return true;
}

bool Calibrate::getCamParamFromFile(const QString &path, cv::Mat &intrinsic, cv::Mat &dist_coffs)
{
    QJsonObject jo;
    if(!loadJson(path, jo))
    {
        emit state(-100, path);
        g_logger->error("Open file failed: {}!", path);
        return false;
    }

    QJsonObject intrinsic_obj = jo["RGB_Sensor_Intrinsic"].toObject();
    double fx = intrinsic_obj["fx"].toDouble();
    double fy = intrinsic_obj["fy"].toDouble();
    double cx = intrinsic_obj["cx"].toDouble();
    double cy = intrinsic_obj["cy"].toDouble();
    intrinsic = (cv::Mat_<double>(3, 3) << fx,  0, cx,
                                            0, fy, cy,
                                            0,  0,  1);

    QJsonObject distortion_obj = jo["RGB_Sensor_Distortion_Coefficient"].toObject();
    double k1 = distortion_obj["k1"].toDouble();
    double k2 = distortion_obj["k2"].toDouble();
    double p1 = distortion_obj["p1"].toDouble();
    double p2 = distortion_obj["p2"].toDouble();
    double k3 = distortion_obj.value("k3").toDouble(0.0); // 如果没有k3，默认为0

    dist_coffs = (cv::Mat_<double>(5, 1) << k1, k2, p1, p2, k3);
    g_logger->info("Get camera parameters succeed from '{}'.", path);
    return true;
}

bool Calibrate::getBoardParamFromFile(const QString &path, cv::Size &board_size,
    double &board_step)
{
    QJsonObject jo;
    if(!loadJson(path, jo))
    {
        emit state(-100, path);
        g_logger->error("Open file failed: {}!", path);
        return false;
    }

    QJsonObject obj = jo["board_param"].toObject();
    board_size.height = obj["inner_corner_rows"].toInt();
    board_size.width  = obj["inner_corner_cols"].toInt();
    board_step = obj["grid_size"].toDouble();

    g_logger->info("Get board parameters succeed from '{}'. {} x {}, step: {} m.",
        path, board_size.height, board_size.width, board_step);
    return true;
}

QList<QFileInfo> Calibrate::collectFiles(const QString &path, const QStringList &formats)
{
    QDir dir(path);
    QList<QFileInfo> result;

    if (!dir.exists())
    {
        emit state(-102, path);
        g_logger->error("Directory does not exist: {}!", path);
        return result;
    }

    // 遍历当前目录下的所有文件和文件夹
    QFileInfoList entries = dir.entryInfoList(QDir::NoDotAndDotDot | QDir::AllEntries);
    for (const QFileInfo &entry : entries)
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        if (entry.isDir())
            result += (collectFiles(entry.absoluteFilePath(), formats));
        else if (entry.isFile())
            if (formats.contains("*." + entry.suffix().toLower()))
                result.append(entry);
    }
    std::sort(result.begin(), result.end(), [](const QFileInfo &a, const QFileInfo &b)
    {
        QString baseNameA = a.baseName(); // 获取不带后缀的文件名（如 "1"）
        QString baseNameB = b.baseName(); // 获取不带后缀的文件名（如 "2"）
        int numA = baseNameA.toInt();
        int numB = baseNameB.toInt();
        return numA < numB;
    });

    g_logger->info("Get {} '{}' from {}.", result.size(),
        formats.join(",").toStdString(), path);
    return result;
}

QList<QFileInfo> Calibrate::getFolders(const QString &path, const QString &filter)
{
    QDir dir(path);
    QList<QFileInfo> result;

    if (!dir.exists())
    {
        emit state(-102, path);
        g_logger->error("Directory does not exist: {}!", path);
        return result;
    }

    // 遍历当前目录下的所有文件夹
    QFileInfoList entries = dir.entryInfoList(QDir::NoDotAndDotDot | QDir::AllEntries);
    for (const QFileInfo &entry : entries)
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        if (entry.isDir() && entry.fileName().contains(filter)) result.append(entry);
    }
    std::sort(result.begin(), result.end(), [](const QFileInfo &a, const QFileInfo &b) {
        static QCollator collator;
        collator.setNumericMode(true);  // 启用数字模式，会自然排序 "chest2" < "chest10"
        return collator.compare(a.baseName(), b.baseName()) < 0;
    });

    g_logger->info("Get {} '{}' from {}.", result.size(), filter, path);
    return result;
}

bool Calibrate::getFolderStruct(QList<QFileInfo>& folders, uint &row, uint& col)
{
    row = 0; col = 0;
    for (int i = 0; i < folders.size(); ++i)
    {
        QString qs = folders[i].baseName().right(3);
        int left_num  = qs.at(0).digitValue();
        int right_num = qs.at(2).digitValue();
        if(left_num  > row) row = left_num;
        if(right_num > col) col = right_num;
    }
    return true;
}

/******* tag map from file ********/
bool Calibrate::getTagMap(const QString &path, std::map<int, TagPose> &tag_map)
{
    if (!QFile::exists(path))
    {
        emit state(-107, path);
        g_logger->error("Tag map does not exist: {}!", path);
        return false;
    }
    tag_map.clear();
    std::ifstream is(path.toStdString());
    if (!is.is_open())
    {
        emit state(-108, path);
        g_logger->error("Open tag map file failed: {}!", path);
        return false;
    }

    std::string line_str;
    while (getline(is, line_str))
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        std::vector<std::string> words = splitString(line_str);
        if(words.size() == 9 && words[0] == "tag")
        {
            Pose3D pose;
            pose.setTranslation(Eigen::Vector3d(atof(words[2].c_str()), atof(words[3].c_str()),
                    atof(words[4].c_str())));
            pose.setQuaterniond(Eigen::Quaterniond(atof(words[8].c_str()), atof(words[5].c_str()),
                    atof(words[6].c_str()), atof(words[7].c_str())));
            int id = atoi(words[1].c_str());

            TagPose tp(id, pose, m_tag_size);
            tag_map[id] = tp;
        }
    }
    is.close();
    g_logger->info("Get tag map succeed: {}!", path);
    return true;
}

/******** redis function **********/
// 躯干（JointDriver 中的机器人名 body_flex）对应的 redis key，按实际部署修改这里即可
static const char* kBodyMoveKey    = "body_flex_move";
static const char* kBodyMoveAnsKey = "body_flex_move_ans";
static const char* kBodyStatusKey  = "body_flex_status";

float generateRandom(float step)
{
    if(step < 0.01f) return 0.0f;
    static std::random_device rd;
    static std::mt19937 gen(rd());

    std::uniform_real_distribution<float> dis(0.0, step);
    return dis(gen);
}

void Calibrate::generateSendList(std::vector<std::vector<float>> &send_list,
    float x_max, float x_min, float z_max, float z_min, float p_max, float p_min)
{
    int x_nums = 3, z_nums = 5, p_nums = 2;
    float x_step = (x_max - x_min) / (x_nums - 1);
    float z_step = (z_max - z_min) / (z_nums - 1);
    float p_step = (p_max - p_min) / (p_nums - 1);

    // 生成点
    for (int zi = z_nums - 1; zi >= 0; --zi)
    {
        float z_offset = generateRandom(z_step * 0.6f) - z_step * 0.3f;
        if(zi == 0) z_offset = std::abs(z_offset);
        else if(zi == z_nums - 1) z_offset = -std::abs(z_offset);
        float z = z_min + zi * z_step + z_offset;

        for (int xi = 0; xi < x_nums; ++xi)
        {
            float x_offset = generateRandom(x_step * 0.6f) - x_step * 0.3f;
            if(xi == 0) x_offset = std::abs(x_offset);
            else if(xi == x_nums - 1) x_offset = -std::abs(x_offset);
            float x = x_min + xi * x_step + x_offset;

            if(z < 0.28f && x < 0.0f) continue;

            for (int pi = 0; pi < p_nums; ++pi)
            {
                float p_offset = generateRandom(p_step * 0.6f) - p_step * 0.3f;
                if(pi == 0) p_offset = std::abs(p_offset);
                else if(pi == p_nums - 1) p_offset = -std::abs(p_offset);
                float p = p_min + pi * p_step + p_offset;

                float dis = std::sqrt(x * x + z * z);
                if(dis < g_fold_calf + g_fold_thigh) send_list.push_back({x, z, p});
            }
        }
    }
}

bool Calibrate::moveBody(RedisWrapper &redis, std::vector<float> &send_data,
    std::vector<float> &recv_value, int &res)
{
    try
    {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        uint64_t timestamp_ms = ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;

        int action = 22;
        float x = send_data[0], z = send_data[1], pitch = send_data[2];
        g_logger->info("x = {}, z = {}, pitch = {}", x, z, pitch);
        sendBodyAction(redis, timestamp_ms, x, z, pitch);

        if(checkBodyStatus(redis, timestamp_ms, action, res))
        {
            recv_value = recvBodyStatus(redis);
            if(recv_value.size() == 3) return true;
        }
    }
    catch (const std::runtime_error& e)
    {
        g_logger->error("Calibrate {} online failed. Error: {}",
            calibrateType2String(g_cal_type), e.what());
        return false;
    }
    return false;
}

bool Calibrate::checkBodyStatus(RedisWrapper &redis, uint64_t id, int action, int &res)
{
    int count = 0;
    while(count < 120)
    {
        if(recvBodyMoveAns(redis, id, action, res))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            return true;
        }
        if(res == -1)
        {
            g_logger->warn("Body: failed to move!");
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        ++count;
    }
    g_logger->warn("Body: tried too many times and failed!");
    return false;
}

bool Calibrate::sendBodyAction(RedisWrapper &redis, uint64_t id, float x, float z, float pitch)
{
    json action_json;
    action_json["taskID"] = id;
    action_json["armID"]  = 3;
    action_json["action"] = 22;

    json params, pose;
    pose["x"]       = x;
    pose["z"]       = z;
    pose["theta"]   = pitch;
    params["pose"]  = pose;
    params["speed"] = 0.5;
    action_json["params"] = params;

    g_logger->info("Send body redis: {}", action_json.dump(4));
    return redis.SetJson(kBodyMoveKey, action_json);
}

std::vector<float> Calibrate::recvBodyStatus(RedisWrapper &redis)
{
    std::vector<float> res;
    auto action_json_opt = redis.GetJson(kBodyStatusKey);
    if (!action_json_opt)
    {
        g_logger->error("Body redis '{}' not found or invalid JSON!", kBodyStatusKey);
        return res;
    }
    const auto& action_json = *action_json_opt;
    try
    {
        std::vector<double> joints;
        if (!action_json.contains("joint"))
        {
            g_logger->error("Body redis '{}' has no key: 'joint' !", kBodyStatusKey);
            return res;
        }
        // 踝关节取负值
        res.push_back(-action_json["joint"][0].get<double>());
        res.push_back(action_json["joint"][1].get<double>());
        res.push_back(action_json["joint"][2].get<double>());
        g_logger->info("Read body joint: {} deg, {} deg, {} deg", res[0], res[1], res[2]);

        // 读取pose
        if (!action_json.contains("pose"))
        {
            g_logger->error("Body redis '{}' has no key: 'pose' !", kBodyStatusKey);
            return res;
        }
        double x = action_json["pose"]["x"].get<double>();
        double z = action_json["pose"]["z"].get<double>();
        double p = action_json["pose"]["theta"].get<double>();
        g_logger->info("Read body pose: x={} m, z={} m, pitch={} deg",
            x, z, p);
    }
    catch (const nlohmann::json::exception& e)
    {
        g_logger->error("Body redis JSON parse error: {}!", e.what());
    }
    return res;
}

bool Calibrate::recvBodyMoveAns(RedisWrapper &redis, uint64_t id, int action, int &res)
{
    res = 0;
    auto action_json_opt = redis.GetJson(kBodyMoveAnsKey);
    if (!action_json_opt)
    {
        return false;  // 还没有应答
    }
    const auto& action_json = *action_json_opt;
    try
    {
        if (!action_json.contains("taskID"))
        {
            g_logger->error("Body redis '{}' has no key: 'taskID' !", kBodyMoveAnsKey);
            return false;
        }
        uint64_t task_id = action_json["taskID"].get<uint64_t>();
        if(task_id != id) return false;

        if (!action_json.contains("action"))
        {
            g_logger->error("Body redis '{}' has no key: 'action' !", kBodyMoveAnsKey);
            return false;
        }
        int action_type = action_json["action"].get<int>();
        if(action_type != action) return false;

        if (!action_json.contains("params"))
        {
            g_logger->error("Body redis '{}' has no key: 'params' !", kBodyMoveAnsKey);
            return false;
        }
        res = action_json["params"]["return"].get<int>();
        if(res == 0) return true;
        else return false;
    }
    catch (const nlohmann::json::exception& e)
    {
        g_logger->error("Body redis JSON parse error: {}!", e.what());
    }
    return false;
}

/******** set properties *********/
void Calibrate::setOfflinePath(QString &path)
{
    m_data_path = path;
}

void Calibrate::setBoardType(const cv::Size board_size, const double board_step,
                             const QString &tag_type, const double tag_size)
{
    m_board_size = board_size;
    m_board_step = board_step;
    m_tag_size   = tag_size;
    m_tag_type   = tag_type.toStdString();
    g_logger->info("Set board size: {} x {}, step: {} m. tag type: {}, size: {} m.",
                          board_size.width, board_size.height, board_step, tag_type, tag_size);
}

void Calibrate::stop()
{
    QMutexLocker locker(&m_lock);
    m_close_flag = true;
}

/******** other function *********/
void Calibrate::inverseRt(cv::Mat &R, cv::Mat &t)
{
    cv::Mat T = cv::Mat::eye(4, 4, CV_64F);
    R.copyTo(T(cv::Rect(0, 0, 3, 3)));
    t.copyTo(T(cv::Rect(3, 0, 1, 3)));
    cv::Mat T_inv = T.inv();
    R = T_inv(cv::Rect(0, 0, 3, 3)).clone();
    t = T_inv(cv::Rect(3, 0, 1, 3)).clone();
}



AprilTag::AprilTag(std::string& fam)
{
    if (fam == "16h5")
        tf = tag16h5_create();
    else if (fam == "36h11")
        tf = tag36h11_create();
    family = fam;
    td = apriltag_detector_create();
    apriltag_detector_add_family(td, tf);
    td->quad_decimate = 1.5;  // 降低图像分辨率以加快处理速度
    td->quad_sigma = 0.8;     // 高斯模糊
    td->nthreads = 4;         // 使用多线程
    td->debug = 0;            // 不输出调试信息
    td->refine_edges = 1;     // 启用亚像素边缘细化（必须开启）
    td->qtp.min_white_black_diff = 40;  // 提高黑白对比度阈值
}

AprilTag::~AprilTag()
{
    apriltag_detector_destroy(td);
    if (family == "16h5")
        tag16h5_destroy(tf);
    else
        tag36h11_destroy(tf);
}

bool AprilTag::tag2Camera(const cv::Mat &intrinsic, const cv::Mat &dist_coeffs,
                          std::map<int, TagPose> &tag_map, cv::Mat &img,
                          cv::Mat &R, cv::Mat &t, QString name)
{
    cv::Mat gray_img, small_img;
    if(img.channels() == 3) cv::cvtColor(img, gray_img, cv::COLOR_BGR2GRAY);
    else
    {
        gray_img = img.clone();
        cv::cvtColor(gray_img, img, cv::COLOR_GRAY2BGR);
    }
    small_img = gray_img;

    int rows = gray_img.rows, cols = gray_img.cols;
    double ratio = 1.0;
    if(family == "16h5" && cols > 800)
    {
        ratio = 640.0 / cols;
        cv::resize(gray_img, small_img, cv::Size(640, int(gray_img.rows * ratio)));
    }

    image_u8_t im =
    {
        .width  = small_img.cols,
        .height = small_img.rows,
        .stride = small_img.cols,
        .buf    = small_img.data
    };
    zarray_t* detections = apriltag_detector_detect(td, &im);
    removeInvalidDetections(detections);

    std::vector<cv::Point2f> tags_2d;
    std::vector<cv::Point3f> tags_3d;
    int border = 20;
    for(int i = 0; i < zarray_size(detections); i++)
    {
        apriltag_detection_t* det;
        zarray_get(detections, i, &det);
        cv::Point2f pc(det->c[0] / ratio,    det->c[1] / ratio);
        cv::Point2f p0(det->p[0][0] / ratio, det->p[0][1] / ratio);
        cv::Point2f p1(det->p[1][0] / ratio, det->p[1][1] / ratio);
        cv::Point2f p2(det->p[2][0] / ratio, det->p[2][1] / ratio);
        cv::Point2f p3(det->p[3][0] / ratio, det->p[3][1] / ratio);
        if(p0.x < border || p0.x > cols - border || p0.y < border || p0.y > rows - border ||
            p1.x < border || p1.x > cols - border || p1.y < border || p1.y > rows - border ||
            p2.x < border || p2.x > cols - border || p2.y < border || p2.y > rows - border ||
            p3.x < border || p3.x > cols - border || p3.y < border || p3.y > rows - border)
            continue;

        line(img, p0, p1, cv::Scalar(200, 205, 100), 2);
        line(img, p1, p2, cv::Scalar(200, 205, 100), 2);
        line(img, p2, p3, cv::Scalar(200, 205, 100), 2);
        line(img, p3, p0, cv::Scalar(200, 205, 100), 2);
        putText(img, "0", p0 - cv::Point2f(10, -5), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(205, 100, 250), 2);
        putText(img, "1", p1 + cv::Point2f(5, 5),   cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(205, 100, 250), 2);
        putText(img, "2", p2 + cv::Point2f(5, 5),   cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(205, 100, 250), 2);
        putText(img, "3", p3 + cv::Point2f(5, 5),   cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(205, 100, 250), 2);
        cv::putText(img, std::to_string(det->id), pc,
                cv::FONT_HERSHEY_SIMPLEX, 1.2, cv::Scalar(100, 240, 205), 2);

        if(tag_map.find(det->id) != tag_map.end())
        {
            tags_2d.push_back(p0);
            tags_2d.push_back(p1);
            tags_2d.push_back(p2);
            tags_2d.push_back(p3);
            auto &tag_pose = tag_map[det->id];
            for(int j = 0; j < 4; ++j)
                tags_3d.push_back(cv::Point3f(static_cast<float>(tag_pose.points[j].x()),
                                              static_cast<float>(tag_pose.points[j].y()),
                                              static_cast<float>(tag_pose.points[j].z())));
        }
    }
    apriltag_detections_destroy(detections);
    if(tags_2d.size() < 3)
    {
        g_logger->error("AprilTag: Could not find cornors in {}!", name);
        return false;
    }
    cv::Mat rot_vec;
//    if(!cv::solvePnP(tags_3d, tags_2d, intrinsic, dist_coeffs, rot_vec, t, false, cv::SOLVEPNP_ITERATIVE))
    if(!cv::solvePnPRansac(tags_3d, tags_2d, intrinsic, dist_coeffs, rot_vec, t, false, 100, 2))
    {
        static int count = 0;
        cv::imwrite(name.toStdString()+std::to_string(count++)+".png", img);
        g_logger->error("AprilTag: solvePnPRansac failed in {}!", name);
        return false;
    }
    cv::Rodrigues(rot_vec, R);
    return true;
}

// 计算四边形最大角度偏离（单位：度）
float AprilTag::maxAngleDeviation(const apriltag_detection_t* det)
{
    cv::Point2f corners[4];
    for (int i = 0; i < 4; i++)
        corners[i] = cv::Point2f(det->p[i][0], det->p[i][1]);

    // 计算四个内角角度
    float angles[4];
    for (int i = 0; i < 4; i++)
    {
        cv::Point2f a = corners[(i+3)%4] - corners[i];
        cv::Point2f b = corners[(i+1)%4] - corners[i];
        float dot = a.x*b.x + a.y*b.y;
        float cross = a.x*b.y - a.y*b.x;
        angles[i] = std::abs(atan2(cross, dot) * 180 / CV_PI);
    }

    // 返回与90度的最大偏差
    float max_dev = 0;
    for (float ang : angles) {
        max_dev = std::max(max_dev, std::abs(ang - 90));
    }
    return max_dev;
}

bool AprilTag::isValidShape(const apriltag_detection_t* det)
{
    float edges[4];
    for (int i = 0; i < 4; i++)
    {
        int j = (i + 1) % 4;
        edges[i] = sqrt(pow(det->p[j][0]-det->p[i][0], 2) +
                   pow(det->p[j][1]-det->p[i][1], 2));
    }

    // 计算最长边与最短边比例
    float max_len = *std::max_element(edges, edges+4);
    float min_len = *std::min_element(edges, edges+4);
    return (max_len / min_len) < 2.5f; // 比例阈值
}

float AprilTag::checkReprojectionError(const apriltag_detection_t* det)
{
    // 标准Tag坐标（假设为10x10的方形）
    std::vector<cv::Point2f> obj_pts = {
        {0,0}, {10,0}, {10,10}, {0,10}
    };

    // 检测到的角点
    std::vector<cv::Point2f> img_pts;
    for (int i = 0; i < 4; i++) {
        img_pts.emplace_back(det->p[i][0], det->p[i][1]);
    }

    // 计算Homography矩阵
    cv::Mat H = cv::findHomography(obj_pts, img_pts);

    // 计算重投影误差
    std::vector<cv::Point2f> reprojected;
    cv::perspectiveTransform(obj_pts, reprojected, H);

    float total_error = 0;
    for (int i = 0; i < 4; i++)
        total_error += cv::norm(img_pts[i] - reprojected[i]);

    return total_error / 4; // 返回平均像素误差
}

bool AprilTag::isValidDetection(const apriltag_detection_t* det)
{
    // 条件1：角度偏离不超过20度
    // if (max_angle_deviation(det) > 30.0f) return false;
    // 条件2：边长比例不超过2.5
    if (!isValidShape(det)) return false;
    // 条件3：重投影误差小于2像素
    if (checkReprojectionError(det) > 2.0f) return false;
    // 条件4：解码置信度（decision_margin）阈值
    if (det->decision_margin < 30.0f) return false;
    return true;
}

void AprilTag::removeInvalidDetections(zarray_t* detections)
{
    for (int i = zarray_size(detections)-1; i >= 0; i--)
    {
        apriltag_detection_t* det;
        zarray_get(detections, i, &det);
        if (!isValidDetection(det))
            zarray_remove_index(detections, i, true);
    }
}

