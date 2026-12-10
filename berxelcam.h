#ifndef BERXELCAM_H
#define BERXELCAM_H

#include <QThread>
#include <QMutex>
#include <QJsonObject>
#include <QJsonArray>
#include <opencv2/opencv.hpp>
#include "BerxelHawkContext.h"
#include "BerxelHawkDevice.h"
#include "BerxelHawkFrame.h"
#include "BerxelHawkDefines.h"
#include "BerxelCommonFunc.h"
#include "param.h"

class BerxelCam : public QThread
{
    Q_OBJECT
public:
    explicit BerxelCam(QObject *parent, CameraConfig &cfg);
    ~BerxelCam();
    void run();
    void stop();

signals:
    void state(int, QString qs="");
    void freshImg(const ImageData&, int);
    void sendOpened(QString);

private:
    bool init();
    void getParam();

    berxel::BerxelHawkDevice* m_device = nullptr;

    int m_rgb_width, m_rgb_height;
    std::vector<uint8_t> m_rgb;

    CameraConfig m_cfg;
    QMutex m_lock;
    bool   m_close_flag;
};

#endif // BERXELCAM_H
