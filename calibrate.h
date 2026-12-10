#ifndef CALIBRATE_H
#define CALIBRATE_H

#include <QObject>
#include <QThread>
#include <apriltag/apriltag.h>
#include <apriltag/tag16h5.h>
#include <apriltag/tag36h11.h>
#include "param.h"

class AprilTag {
public:
    AprilTag(std::string&);
    ~AprilTag();
    void setTagFamily(const std::string& family);
    bool tag2Camera(const cv::Mat &intrinsic, const cv::Mat &dist_coeffs,
                    std::map<int, TagPose> &tag_map, cv::Mat &img,
                    cv::Mat &R, cv::Mat &t, QString name);

private:
    float maxAngleDeviation(const apriltag_detection_t* det);
    bool isValidShape(const apriltag_detection_t* det);
    float checkReprojectionError(const apriltag_detection_t* det);
    bool isValidDetection(const apriltag_detection_t* det);
    void removeInvalidDetections(zarray_t* detections);

    apriltag_family_t*   tf;
    apriltag_detector_t* td;
    std::string family;
};

class Calibrate : public QThread
{
    Q_OBJECT
public:
    explicit Calibrate(QObject *parent = nullptr);
    ~Calibrate();
    void run();
    void stop();
    void setBoardType(const cv::Size board_size, const double board_step,
                      const QString &tag_type, const double tag_size);
    void setOfflinePath(QString &path);

signals:
    //  100: calibrate EyeNeckChest succeed
    //  101: calibrate finished
    //  200: Chest2WaistEnd captured one group data
    //  201: Chest2WaistEnd not enough valid imgs in last captured
    // -100: open json filed failed
    // -101: get json context failed
    // -102: folder does not exist
    // -103: get down camera tags failed
    // -104: open body file failed
    // -105: not enough valid images
    // -106: image num is not equal to body pose num
    // -107: tag map does not exist
    // -108: open tag map failed
    // -109: body pose does not exist
    // -110: down camera image does not exist
    // -111: arm pose file not exist
    // -112: open arm pose file failed
    // -113: image num is not equal to arm pose num
    // -114: not enough valid images and arm poses
    // -115: get camera parameter live failed
    // -116: calibrate manually stopped
    // -117: get board2img live failed
    // -118: set vehicle redis failed
    // -119: check vehicle redis failed
    // -120: set arm redis failed
    // -121: check arm redis failed
    // -122: need calibrate left2front before back2left
    // -123: need calibrate right2front before back2right

    // -124: verify results empty
    void state(int, QString qs="");
    void freshImg(const ImageData&, int);
    void freshCalibrate(std::vector<Pose3D>, std::vector<TransformType>);
    void captureSig(uint, QString qs="");
    //  0: found saved joints
    //  2: set drag mode succeed
    // -1: init failed
    // -2: set drag mode failed
    // -3: set position mode failed
    // -4: get cartesian failed
    void armSig(int, QString qs="");

private:
    bool calibrateOnline1();
    bool calibrateOnline2();
    bool calibrateOnline3();
    bool calibrateOnline4();
    bool calibrateOnline5();
    bool calibrateOffline1();
    bool calibrateOffline2();
    bool calibrateOffline3();
    bool calibrateOffline4();
    bool calibrateOffline5();
    bool calibrateOffline6();
    bool calibrateOffline7();
    bool calibrateBodyArm();
    void calibrateAndSave(TransformType tt,
                          std::vector<cv::Mat> &R_gripper2base,
                          std::vector<cv::Mat> &t_gripper2base,
                          std::vector<cv::Mat> &R_target2cam,
                          std::vector<cv::Mat> &t_target2cam,
                          std::vector<Pose3D>  &poses,
                          std::vector<TransformType> &tts);
    void getMidPoseAndVerify(std::vector<Pose3D>& poses, QString type,
        Pose3D *pose=nullptr);
    /******* get board2camera pose ********/
    bool getBoard2Camera(cv::Mat &img, cv::Mat &intrinsic, cv::Mat &dist,
        cv::Size board_size, double board_step, cv::Mat &R, cv::Mat &t);
    /******* images and poses from live ********/
    bool getBoard2CameraLive(QString &cam_name,
        cv::Mat &intrinsic, cv::Mat &dist_coffs,
        cv::Mat &R_board2cam, cv::Mat &t_board2cam, cv::Mat &img);
    bool getTag2CameraLive(QString &cam_name, AprilTag &at,
                           cv::Mat &intrinsic, cv::Mat &dist_coffs,
                           std::map<int, TagPose> &tag_map,
                           cv::Mat &R_tag2cam, cv::Mat &t_tag2cam,
                           cv::Mat &img, int type=0);
    bool getCamParamLive(const QString &cam, cv::Mat &intrinsic, cv::Mat &dist_coffs);
    void saveImgLive(QString &cam_name, cv::Mat &img);
    void savePosesLive(Pose3D &pose, std::vector<float> *joints=nullptr);
    void saveTagMapLive(std::map<int, TagPose> &tag_map);
    /******* images and poses from file ********/
    bool getBoard2CameraFromFile(const QString &path,
        std::vector<cv::Mat> &R_board2cam, std::vector<cv::Mat> &t_board2cam,
        std::vector<bool> &valid_ind);
    bool getTag2CameraFromFile(const QString &path, AprilTag &at,
                               std::map<int, TagPose> &tag_map,
                               std::vector<cv::Mat> &R_tag2cam,
                               std::vector<cv::Mat> &t_tag2cam,
                               std::vector<bool> &valid_ind, int type=0);
    bool getArmPoseFromFile(const QString &path,
                            std::vector<cv::Mat> &R_gripper2base,
                            std::vector<cv::Mat> &t_gripper2base);
    bool getBodyPoseFromFile(const QString &path, std::vector<cv::Mat> &R_end2base,
                             std::vector<cv::Mat> &t_end2base, bool need_calib=false);
    bool getCamParamFromFile(const QString &path, cv::Mat &intrinsic, cv::Mat &dist_coffs);
    bool getBoardParamFromFile(const QString &path, cv::Size &board_size,
        double &board_step);
    QList<QFileInfo> collectFiles(const QString& path, const QStringList &formats);
    QList<QFileInfo> getFolders(const QString &path, const QString &filter);
    bool getFolderStruct(QList<QFileInfo>& folders, uint &row, uint& col);
    /******* tag map from file ********/
    bool getTagMap(const QString &path, std::map<int, TagPose> &tag_map);

    /******** redis function **********/
    void generateSendList(std::vector<std::vector<float>> &send_list,
        float x_max, float x_min, float z_max, float z_min, float p_max, float p_min);
    bool moveBody(RedisWrapper &redis, std::vector<float> &send_data,
        std::vector<float> &recv_values, int &res);
    bool checkBodyStatus(RedisWrapper &redis, uint64_t id, int action, int &res);
    bool sendBodyAction(RedisWrapper &redis, uint64_t id, float x, float z, float pitch);
    std::vector<float> recvBodyStatus(RedisWrapper &redis);
    bool recvBodyMoveAns(RedisWrapper &redis, uint64_t id, int action, int &res);
    /******** other function *********/
    void inverseRt(cv::Mat &R, cv::Mat &t);

    uint     m_save_ind, m_online1_times;
    Pose3D   m_left2front, m_right2front;
    QString  m_data_path, m_save_config, m_save_data;
    cv::Size m_board_size;
    double   m_board_step, m_tag_size;
    std::string m_tag_type;
    QMutex   m_lock, m_show_lock;
    bool     m_close_flag;
};

#endif // CALIBRATE_H
