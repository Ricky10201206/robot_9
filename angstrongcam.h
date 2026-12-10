#ifndef ANGSTRONGCAM_H
#define ANGSTRONGCAM_H

#include <QMutex>
#include <QJsonObject>
#include <QJsonArray>
#include <opencv2/opencv.hpp>
#include "param.h"
#include "as_camera_sdk_api.h"

struct AngstrongContext;
class AngstrongCam : public QObject
{
    Q_OBJECT
public:
    explicit AngstrongCam(QObject *parent, std::vector<CameraConfig> &cfgs);
    ~AngstrongCam();
    bool start();
    void stop();
    void handleStreamData(AS_CAM_PTR p_camera, const AS_SDK_Data_s* pst_data, void* private_data);

    std::vector<CameraConfig> configs;
    std::vector<AS_CAM_PTR> cameras;
    std::map<AS_CAM_PTR, std::shared_ptr<AngstrongContext>> callback_contexts;

signals:
    void freshImg(const ImageData&, int);
    void sendOpened(QString);

private:
    bool getParams(AS_CAM_PTR p_camera, intptr_t cam_id);

    std::vector<bool> m_params_flags;
    QMutex m_lock;
    bool   m_close_flag;
};

struct AngstrongContext
{
    AngstrongCam* camera;
    int cam_id;
};

void onAttachedCallback(AS_CAM_ATTR_S* attr, void* private_data);
void onDetachedCallback(AS_CAM_ATTR_S* attr, void* private_data);
void streamCallbackStatic(AS_CAM_PTR p_camera, const AS_SDK_Data_s* pst_data, void* private_data);

#endif // ANGSTRONGCAM_H
