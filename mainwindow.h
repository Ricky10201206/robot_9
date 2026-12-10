#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QTimer>
#include <QtConcurrent/QtConcurrentRun>
#include <QFutureWatcher>
#include <QProgressDialog>
#include "param.h"

QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class BerxelCam;
class AngstrongCam;
class Calibrate;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    void showImg(const ImageData&, int);
    void showState(int, QString qs="");
    void showDownCamAndWarning(QString qs);
    void showCalibrate(std::vector<Pose3D>, std::vector<TransformType>);
    void captureSlot(uint, QString qs="");
    void armSlot(int, QString qs="");
    void recvOpened(QString);
    void setCamID(QStringList);

    void on_cam_list_cbBox_currentIndexChanged(const QString &arg1);
    void on_show_cBox_stateChanged(int arg1);
    void on_online_cBox_stateChanged(int arg1);
    void on_cam_open_pBtn_clicked();
    void on_cali_start_pBtn_clicked();

private:
    QStringList getCamerasID();
    void setCamLight(QString, bool);
    void outEdit(QString qs);
    void loadBasicInfos();
    void loadCameraConfigs();
    void loadCameraParameters();
    void setupDefaultCameraConfigs();

    Ui::MainWindow *ui;
    QFutureWatcher<QStringList> m_watcher;

    int m_init_ret;
    QImage m_qimg;
    QString m_path, m_curr_cam_id;
    bool m_has_angstrong;

    QString m_config_path;
    QStringList m_cam_names;
    QMap<QString, QString> m_cam_names_zh;
    QMap<QString, CameraConfig> m_cam_configs;

    std::vector<std::shared_ptr<BerxelCam>> m_berxel_cams;
    AngstrongCam *m_angstrong_cams;
    Calibrate *m_calibrate;
};
#endif // MAINWINDOW_H
