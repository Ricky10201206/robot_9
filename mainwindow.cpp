#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "berxelcam.h"
#include "angstrongcam.h"
#include "calibrate.h"
#include <QFileDialog>
#include <QMessageBox>
#include <fstream>

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , m_has_angstrong(false)
{
    ui->setupUi(this);
    m_config_path = g_path + "/Config/";
    loadBasicInfos();
    loadCameraConfigs();
    loadCameraParameters();
    m_init_ret = !loadCalibrations(g_front2base, TransformType::BaseFront2Base) ? -5 : 0;

    AS_SDK_Init();

    qRegisterMetaType<cv::Mat>("cv::Mat");
    qRegisterMetaType<ImageData>("ImageData");
    qRegisterMetaType<Pose3D>("Pose3D");
    qRegisterMetaType<std::vector<Pose3D>>("std::vector<Pose3D>");
    qRegisterMetaType<std::vector<TransformType>>("std::vector<TransformType>");
    setWindowTitle("自动标定");
    setFixedSize(this->width(), this->height());
    setWindowFlags(windowFlags()& ~Qt::WindowMaximizeButtonHint);
    m_path = g_path;

    QStringList qlist;
    for(auto &name : m_cam_names)
        if(m_cam_configs.contains(name))
            qlist.append(m_cam_names_zh[name]);
    ui->cam_list_cbBox->addItems(qlist);
    ui->cam_list_cbBox->setCurrentIndex(0);
    qlist.clear();
    qlist<<tr("眼颈胸")<<tr("眼胸")
         <<tr("眼左臂")<<tr("眼右臂")<<tr("胸左臂")<<tr("胸右臂")
         <<tr("左臂相机")<<tr("右臂相机")<<tr("胸腰底盘")
         <<tr("底盘左前")<<tr("底盘右前")<<tr("底盘后左")<<tr("底盘后右")
         <<tr("底盘前中")<<tr("复合眼躯干")<<tr("复合前躯干")<<tr("复合前臂")<<tr("复合躯干臂");
    ui->cali_type_cbBox->addItems(qlist);
    ui->cali_type_cbBox->setCurrentIndex(0);
    qlist.clear();
    qlist<<"8x11x15"<<"6x9x84.25";
    ui->board_config_cbBox->addItems(qlist);
    ui->board_config_cbBox->setCurrentIndex(0);
    qlist.clear();
    qlist<<"16h5"<<"36h11";
    ui->tag_type_cbBox->addItems(qlist);
    ui->tag_type_cbBox->setCurrentIndex(0);
    ui->cam_open_pBtn->setEnabled(false);

    m_calibrate = new Calibrate(this);
    connect(m_calibrate, &Calibrate::state, this, &MainWindow::showState);
    connect(m_calibrate, &Calibrate::freshImg, this, &MainWindow::showImg);
    connect(m_calibrate, &Calibrate::freshCalibrate, this, &MainWindow::showCalibrate);
    connect(m_calibrate, &Calibrate::captureSig, this, &MainWindow::captureSlot);
    connect(m_calibrate, &Calibrate::armSig, this, &MainWindow::armSlot);
    m_calibrate->start();

    connect(&m_watcher, &QFutureWatcher<QStringList>::finished, this, [this]() {
            QStringList ips = m_watcher.future().result();
            setCamID(ips);
        });
    QFuture<QStringList> future = QtConcurrent::run(this, &MainWindow::getCamerasID);
    m_watcher.setFuture(future);
}

MainWindow::~MainWindow()
{
    g_cal_start.store(false);
    for(auto &cam : m_berxel_cams)
    {
        if(cam && cam->isRunning())
        {
            cam->stop();
            cam->wait();
        }
    }
    m_berxel_cams.clear();
    if(m_has_angstrong && m_angstrong_cams) m_angstrong_cams->stop();
    if(m_calibrate && m_calibrate->isRunning())
    {
        m_calibrate->stop();
        m_calibrate->wait();
    }
    {
        QMutexLocker locker(&g_berxel_lock);
        if(g_berxel_context)
        {
            berxel::BerxelHawkContext::destroyBerxelContext(g_berxel_context);
            g_berxel_context = nullptr;
            g_logger->info("Destroy berxel context.");
        }
    }
    delete ui;
    if(m_init_ret == 0) saveBasicYaml();
    g_logger->info("Exit.\n");
    AS_SDK_Deinit();
}

void MainWindow::setCamID(QStringList all_ids)
{
    QString msg;
    switch(m_init_ret)
    {
    case -1: msg = tr("加载基础配置文件失败！"); break;
    case -2: msg = tr("找不到Tag地图: ") + g_cal_tags_map; break;
    case -3: msg = tr("读取相机配置文件失败！"); break;
    case -4: msg = tr("安思疆配置文件不存在，请检查路径：") + g_angstrong_config; break;
    case -5: msg = tr("加载标定文件失败！"); break;
    case -6: msg = tr("加载相机参数文件失败！"); break;
    }
    if(!msg.isEmpty())
    {
        QMessageBox::information(this, tr("错误"), msg, QMessageBox::Ok, QMessageBox::Ok);
        return;
    }
    if(all_ids.isEmpty())
    {
        g_logger->error("Get no connected cameras!");
        QMessageBox::information(this, tr("错误"), tr("获取相机列表失败！"),
            QMessageBox::Ok, QMessageBox::Ok);
        return;
    }

    std::vector<CameraConfig> as_configs;
    for (auto &cfg : m_cam_configs)
    {
        if(all_ids.contains(cfg.id))
        {
            if(cfg.type == "berxel")
            {
                std::shared_ptr<BerxelCam> camera = std::make_shared<BerxelCam>(this, cfg);
                connect(camera.get(), &BerxelCam::freshImg, this, &MainWindow::showImg);
                connect(camera.get(), &BerxelCam::state, this, &MainWindow::showState);
                connect(camera.get(), &BerxelCam::sendOpened, this, &MainWindow::recvOpened);
                m_berxel_cams.push_back(camera);
            }
            else if(cfg.type == "angstrong") as_configs.push_back(cfg);
            else
            {
                msg += tr("不支持的相机类型：") + cfg.type + "\n";
                g_logger->error("Unknown camera type: {}!", cfg.type);
            }
        }
        else
        {
            msg += tr("找不到") + tr("相机ID: ") + cfg.id + "\n";
            g_logger->error("Could not find camera with ID: {}!", cfg.id);
        }
    }

    if(!as_configs.empty())
    {
        m_has_angstrong = true;
        m_angstrong_cams = new AngstrongCam(this, as_configs);
        connect(m_angstrong_cams, &AngstrongCam::freshImg, this, &MainWindow::showImg);
        connect(m_angstrong_cams, &AngstrongCam::sendOpened, this, &MainWindow::recvOpened);
    }

    ui->cam_open_pBtn->setEnabled(true);
    if(!msg.isEmpty())
        QMessageBox::information(this, tr("错误"), msg, QMessageBox::Ok, QMessageBox::Ok);
}

QStringList MainWindow::getCamerasID()
{
    g_logger->info("Geting berxel cameras IP...");
    QStringList qlist;
    berxel::BerxelHawkDeviceInfo current_device_info;
    berxel::BerxelHawkDeviceInfo* p_device_info = NULL;
    uint32_t device_count = 0;
    {
        QMutexLocker locker(&g_berxel_lock);
        if(!g_berxel_context)
            g_berxel_context = berxel::BerxelHawkContext::getBerxelContext();
        g_berxel_context->getDeviceList(&p_device_info, &device_count);
        if((device_count <= 0) || (NULL == p_device_info))
        {
            if(g_berxel_context)
            {
                berxel::BerxelHawkContext::destroyBerxelContext(g_berxel_context);
                g_berxel_context = nullptr;
            }
        }
    }
    if(device_count > 0)
        g_logger->info("Get {} berxel cameras. IPs:", device_count);;
    for(uint i = 0; i < device_count; ++i)
    {
        current_device_info = p_device_info[i];
        QString qs = QString::fromLocal8Bit(current_device_info.deviceAddress);
        qlist << qs;
        g_logger->info("{} : {}", i, qs);
    }

    g_logger->info("Geting angstrong cameras port...");
    std::list<AS_CAM_PTR> dev_list;
    int ret = AS_SDK_GetCameraList(dev_list);
    if (ret < 0)
    {
        g_logger->warn("Failed to get angstrong camera list with error code: {}!", ret);
        return qlist;
    }
    if(dev_list.size() > 0)
        g_logger->info("Get {} angstrong cameras. Ports:", dev_list.size());
    uint i = 0;
    for (const AS_CAM_PTR& cam : dev_list)
    {
        AS_CAM_ATTR_S camAttr;
        ret = AS_SDK_GetCameraAttrs(cam, camAttr);
        if (ret == 0)
        {
            QString qs = QString::fromLocal8Bit(camAttr.attr.usbAttrs.port_numbers);
            qlist << qs;
            g_logger->info("{} : {}", i, qs);
        }
        else
            g_logger->warn("Failed to get angstrong camera attributes with error code: {}.", ret);
        ++i;
    }
    ret = AS_SDK_FreeCameraList(dev_list);
    return qlist;
}

// type: 0-calibrate image, 1-camera image
void MainWindow::showImg(const ImageData& data, int type)
{
    static int count = 100;
    if(g_cal_start.load())
    {
        if(type == 0) count = 0;
        if(type == 1 && m_curr_cam_id != data.name) return;
        if(type == 1 && m_curr_cam_id == data.name)
        {
            ++count;
            if(data.type == "angstrong" && count < 10) return;
            if(data.type == "berxel"    && count < 10) return;
        }
    }
    else
    {
        if(type == 0 || m_curr_cam_id != data.name) return;
    }

    cv::Mat temp = data.img.clone();
    static cv::Size label_size(ui->rgb_label->width(), ui->rgb_label->height());
    cv::Size img_size = temp.size();
    double scale = std::min(static_cast<double>(label_size.width) / img_size.width,
        static_cast<double>(label_size.height) / img_size.height);
    cv::Size new_size(static_cast<int>(img_size.width * scale),
        static_cast<int>(img_size.height * scale));
    cv::resize(temp, temp, new_size, 0, 0, cv::INTER_LINEAR);
    if(!g_cal_start.load() && g_cal_online)
    {
        CalibrateType ct = CalibrateType(ui->cali_type_cbBox->currentIndex());
        if(((ct == CalibrateType::EyeArmLeft || ct == CalibrateType::EyeArmRight)
                && m_curr_cam_id == "eye") ||
           ((ct == CalibrateType::ChestArmLeft || ct == CalibrateType::ChestArmRight)
                && m_curr_cam_id == "chest") ||
           (ct == CalibrateType::ArmLeftGrip && m_curr_cam_id == "Aleft") ||
           (ct == CalibrateType::ArmRightGrip && m_curr_cam_id == "Aright"))
        {
            if(temp.channels() == 1) cv::cvtColor(temp, temp, cv::COLOR_GRAY2BGR);
            int w = temp.cols, h = temp.rows;
            cv::Point start_h(w / 4, h / 2), end_h(w * 3 / 4, h / 2);
            cv::Point start_v(w / 2, h / 4), end_v(w / 2, h * 3 / 4);
            cv::line(temp, start_h, end_h, cv::Scalar(170, 240, 100), 3);
            cv::line(temp, start_v, end_v, cv::Scalar(170, 240, 100), 3);
        }
    }
    m_qimg = matToQImage(temp);
    ui->rgb_label->setPixmap(QPixmap::fromImage(m_qimg, Qt::AutoColor));
}

void MainWindow::showState(int sta, QString qs)
{
    // -1: 初始化失败, 1: 关闭相机
    //  100: calibrate EyeNeckChest succeed
    //  101: calibrate finished
    //  200: Chest2WaistEnd captured one group data
    //  201: Chest2WaistEnd not enough valid imgs in last group of data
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
    // -125: load calibrations failed
    switch (sta) {
    case -1:
        outEdit(tr("相机初始化失败: ") + qs);
        ui->cam_open_pBtn->setText(tr("打开相机"));
        g_logger->error("Failed to initialize camera {}!", qs);
        break;
    case 1:
        ui->cam_open_pBtn->setText(tr("打开相机"));
        g_logger->info("Camera has been closed.");
        break;
    case 100:
        outEdit(qs + tr("标定成功."));
        g_logger->info("Calibrate {} succeed.", qs);
        break;
    case 101:
        ui->cali_start_pBtn->setText(tr("开始标定"));
        break;
    case 200:
        outEdit(qs);
        qs += tr(", 请变换标定板位姿, 然后点击'OK'按钮继续采集下一组数据！");
        showDownCamAndWarning(qs);
        break;
    case 201:
        outEdit(qs);
        qs += tr(", 请变换标定板位姿, 然后点击'OK'按钮重新采集数据！");
        showDownCamAndWarning(qs);
        break;
    case -100:
        outEdit(tr("打开json文件失败:") + qs);
        g_logger->error("Open json file failed: {}!", qs);
        break;
    case -101:
        outEdit(tr("获取json上下文失败:") + qs);
        g_logger->error("Get json context failed: {}!", qs);
        break;
    case -102:
        outEdit(tr("文件夹不存在:") + qs);
        g_logger->error("Folder does not exist: {}!", qs);
        break;
    case -103:
        outEdit(tr("获取下相机图像标记失败:") + qs);
        g_logger->error("Get down camera tags failed: {}!", qs);
        break;
    case -104:
        outEdit(tr("打开位姿文件失败:") + qs);
        g_logger->error("Get body pose file failed: {}!", qs);
        break;
    case -105:
        outEdit(tr("有效的图像文件不足:") + qs);
        g_logger->error("Not enough valid images: {}!", qs);
        break;
    case -106:
        outEdit(tr("图像数量与位姿数量不相等:") + qs);
        g_logger->error("Image num is not equal to body pose num: {}!", qs);
        break;
    case -107:
        outEdit(tr("地图文件不存在:") + qs);
        g_logger->error("Tag map file does not exist: {}!", qs);
        break;
    case -108:
        outEdit(tr("打开地图文件失败:") + qs);
        g_logger->error("Open tag map failed: {}!", qs);
        break;
    case -109:
        outEdit(tr("位姿文件不存在:") + qs);
        g_logger->error("Body pose file does not exist: {}!", qs);
        break;
    case -110:
        outEdit(tr("下相机图像文件不存在:") + qs);
        g_logger->error("Down camera image does not exist: {}!", qs);
        break;
    case -111:
        outEdit(tr("机械臂位姿文件不存在:") + qs);
        g_logger->error("Arm pose file does not exist: {}!", qs);
        break;
    case -112:
        outEdit(tr("打开机械臂位姿文件失败:") + qs);
        g_logger->error("Open arm pose file failed: {}!", qs);
        break;
    case -113:
        outEdit(tr("图像数量与机械臂位姿数量不相等:") + qs);
        g_logger->error("Image num is not equal to arm pose num: {}!", qs);
        break;
    case -114:
        outEdit(tr("有效的图像和机械臂位姿不足:") + qs);
        g_logger->error("Not enough valid images and arm poses: {}!", qs);
        break;
    case -115:
        outEdit(tr("实时获取相机参数失败:") + qs);
        g_logger->error("Get camera parameter live failed: {}!", qs);
        break;
    case -116:
        outEdit(tr("手动停止标定"));
        g_logger->warn("Calibrate manually stopped!");
        break;
    case -117:
        outEdit(tr("识别标定板失败:") + qs);
        g_logger->error("Get board2img failed: {}!", qs);
        break;
    case -118:
        outEdit(tr("控制底盘动作失败:") + qs);
        g_logger->error("Set vehicle redis failed: {}!", qs);
        break;
    case -119:
        outEdit(tr("检测底盘动作位姿失败:") + qs);
        g_logger->error("Check vehicle redis failed: {}!", qs);
        break;
    case -120:
        outEdit(tr("控制机械臂动作失败:") + qs);
        g_logger->error("Set arm redis failed: {}!", qs);
        break;
    case -121:
        outEdit(tr("检测机械臂位姿失败:") + qs);
        g_logger->error("Check arm redis failed: {}!", qs);
        break;
    case -122:
        outEdit(tr("标定后左之前，需先标定左前！"));
        g_logger->error("need calibrate left2front before back2left!");
        break;
    case -123:
        outEdit(tr("标定后右之前，需先标定右前！"));
        g_logger->error("need calibrate right2front before back2right!");
        break;
    case -125:
        outEdit(tr("读取标定文件失败！"));
        g_logger->error("Read calibration file failed!");
        break;
    }
}

void MainWindow::showDownCamAndWarning(QString qs)
{
    QString search_text;
    if(g_cal_type == CalibrateType::EyeNeckChest)
        search_text = m_cam_names_zh["chest"];
    else if(g_cal_type == CalibrateType::ChestWaistBase)
        search_text = m_cam_names_zh["Bfront"];
    else return;
    for (int i = 0; i < ui->cam_list_cbBox->count(); ++i)
    {
        QString text = ui->cam_list_cbBox->itemText(i);
        if (text.contains(search_text))
        {
            ui->cam_list_cbBox->setCurrentIndex(i);
            break;
        }
    }

    QMessageBox::StandardButton reply;
    reply = QMessageBox::warning(this, tr("警告"), qs,
        QMessageBox::Ok | QMessageBox::Cancel);
    if (reply == QMessageBox::Ok)
        g_cal_start.store(true);
}

void MainWindow::showCalibrate(std::vector<Pose3D> poses, std::vector<TransformType> tts)
{
    if(poses.size() != tts.size())
    {
        outEdit(tr("标定结果与名称数量不匹配!"));
        return;
    }
    QString qs;
    for(uint i = 0; i < poses.size(); ++i)
    {
        qs += QString("%1:\n  translation: %2, %3, %4\n  euler_degree: %5, %6, %7\n  quaternion: %8, %9, %10, %11\n")
                .arg(transformType2String(tts[i]))
                .arg(poses[i].translation().x())
                .arg(poses[i].translation().y())
                .arg(poses[i].translation().z())
                .arg(poses[i].eulerAngles().x() * 180 / M_PI)
                .arg(poses[i].eulerAngles().y() * 180 / M_PI)
                .arg(poses[i].eulerAngles().z() * 180 / M_PI)
                .arg(poses[i].quaternion().w())
                .arg(poses[i].quaternion().x())
                .arg(poses[i].quaternion().y())
                .arg(poses[i].quaternion().z());
    }
    qs += tr("是否保存？");
    QMessageBox::StandardButton reply;
    reply = QMessageBox::question(this, "标定结果", qs,
                                QMessageBox::Save | QMessageBox::Cancel);
    if (reply == QMessageBox::Save)
        for(uint i = 0; i < poses.size(); ++i)
            saveCalibrateYaml(poses[i], tts[i]);
}

void MainWindow::captureSlot(uint ind, QString qs)
{
    if(ind == 100) ui->cam_open_pBtn->setText(tr("关闭相机"));
    else
    {
        ui->cam_open_pBtn->setText(tr("采集图像"));
        outEdit(tr("准备采集第") + QString::number(ind + 1) +
                tr("/20张-") + tr(ind % 2 == 0 ? "远" : "近"));
    }
}

void MainWindow::armSlot(int type, QString qs)
{
    QString qstr;
    switch (type) {
    case -1: qstr = tr("机器人初始化失败！"); break;
    case -2: qstr = tr("设置机器人拖动模式失败！"); break;
    case -3: qstr = tr("设置机器人位置模式失败！"); break;
    case -4: qstr = tr("获取机器人笛卡尔坐标失败！"); break;
    }
    if(type < 0)
        QMessageBox::warning(this, tr("错误"), qstr,
            QMessageBox::Ok, QMessageBox::Ok);
    else if(type == 0)
    {
        QMessageBox *msgBox = new QMessageBox(QMessageBox::Information,
            tr("提示"), qs, QMessageBox::NoButton, this);
        msgBox->addButton(tr("使用保存的点标定"), QMessageBox::AcceptRole);
        msgBox->addButton(tr("重新示教标定点"), QMessageBox::AcceptRole);
        // 设置为独立窗口
        msgBox->setWindowFlags(Qt::Window);
        connect(msgBox, &QMessageBox::buttonClicked, this, [this, msgBox](QAbstractButton *button)
        {
            QString buttonText = button->text();
            if (buttonText == tr("使用保存的点标定"))
            {
                g_arm_win_choice.store(1);
                g_logger->info("Using saved points to calibrate.");
            }
            else if (buttonText == tr("重新示教标定点"))
            {
                g_arm_win_choice.store(2);
                g_logger->info("Reteach points to calibrate.");
            }
            msgBox->close();
        });
        msgBox->setAttribute(Qt::WA_DeleteOnClose);
        msgBox->show();
    }
    else if(type == 2)
    {
        QMessageBox *msgBox = new QMessageBox(QMessageBox::Information,
            tr("提示"), qs, QMessageBox::Ok | QMessageBox::Cancel, this);
        msgBox->setWindowFlags(Qt::Window);
        connect(msgBox, &QMessageBox::finished, this, [this](int result)
        {
            if (result == QMessageBox::Ok)
            {
                g_arm_drag_done.store(true);
                g_logger->info("Draged arm done.");
            }
            else
            {
                g_cal_start.store(false);
                g_logger->info("Canceled drag, exiting current calibration...");
            }
        });
        msgBox->setAttribute(Qt::WA_DeleteOnClose);
        msgBox->show();
    }
}

void MainWindow::recvOpened(QString id)
{
    g_logger->info("Receive camera {}'s opened state.", id);
    setCamLight(id, true);
}

void MainWindow::setCamLight(QString id, bool flag)
{
    QPixmap qp;
    if(flag) qp = QPixmap(":/Icons/icons/green_light.png").scaled(22, 22);
    else qp = QPixmap(":/Icons/icons/grey_light.png").scaled(22, 22);

    if(id == "eye")         ui->cam_head_label->setPixmap(qp);
    else if(id == "chest")  ui->cam_chest_label->setPixmap(qp);
    else if(id == "Aleft")  ui->cam_Aleft_label->setPixmap(qp);
    else if(id == "Aright") ui->cam_Aright_label->setPixmap(qp);
    else if(id == "Bfront") ui->cam_Bfront_label->setPixmap(qp);
    else if(id == "Bback")  ui->cam_Bback_label->setPixmap(qp);
    else if(id == "Bleft")  ui->cam_Bleft_label->setPixmap(qp);
    else if(id == "Bright") ui->cam_Bright_label->setPixmap(qp);
}

void MainWindow::outEdit(QString qs)
{
    ui->out_tEdt->insertPlainText(qs + tr("\n"));
    ui->out_tEdt->moveCursor(QTextCursor::End);
}

void MainWindow::on_cam_list_cbBox_currentIndexChanged(const QString &arg1)
{
    for (auto it = m_cam_names_zh.constBegin(); it != m_cam_names_zh.constEnd(); ++it)
        if (it.value() == arg1)
        {
            m_curr_cam_id = it.key();
            break;
        }
}

void MainWindow::on_show_cBox_stateChanged(int arg1)
{
    if(arg1 == Qt::Checked) g_cal_show_img = true;
    else g_cal_show_img = false;
    g_logger->info("{} showing images.", (g_cal_show_img ? "Enable" : "Disable"));
}

void MainWindow::on_online_cBox_stateChanged(int arg1)
{
    if(arg1 == Qt::Checked) g_cal_online = true;
    else g_cal_online = false;
    g_logger->info("Set {} calibration.", (g_cal_online ? "Online" : "Offline"));
}

void MainWindow::on_cam_open_pBtn_clicked()
{
    if(ui->cam_open_pBtn->text() == tr("打开相机"))
    {
        g_logger->info("Opening berxel camera ...");
        for(auto &cam : m_berxel_cams)
            if(cam) cam->start();
        g_logger->info("Opening angstrong camera ...");
        if(m_has_angstrong && m_angstrong_cams)
            m_angstrong_cams->start();
        ui->cam_open_pBtn->setText(tr("关闭相机"));
    }
    else if(ui->cam_open_pBtn->text() == tr("关闭相机"))
    {
        g_logger->info("Closing berxel camera ...");
        for(auto &cam : m_berxel_cams)
        {
            if(cam && cam->isRunning())
                cam->stop();
        }
        g_logger->info("Closing angstrong camera ...");
        if(m_has_angstrong && m_angstrong_cams)
            m_angstrong_cams->stop();
        ui->cam_open_pBtn->setText(tr("打开相机"));
        for(auto &cfg : m_cam_configs)
            setCamLight(cfg.name, false);
    }
    else if(ui->cam_open_pBtn->text() == tr("采集图像"))
    {
        g_cal_capture.store(true);
    }
}

void MainWindow::on_cali_start_pBtn_clicked()
{
    if(ui->cali_start_pBtn->text() == tr("开始标定"))
    {
        if(!m_calibrate || m_calibrate->isRunning() == false)
        {
            QMessageBox::information(this, tr("错误"), tr("标定线程未启动"), QMessageBox::Ok, QMessageBox::Ok);
            g_logger->error("Calibrate thread not started!");
            return;
        }
        g_cal_type = CalibrateType(ui->cali_type_cbBox->currentIndex());
        if(g_cal_type == CalibrateType::BaseFrontBody ||
                g_cal_type == CalibrateType::BodyArm)
        {
            QString qs;
            if(g_cal_type == CalibrateType::BaseFrontBody) qs = tr("复合眼躯干");
            if(g_cal_type == CalibrateType::BodyArm) qs = tr("复合前躯干和复合前臂");
            qs = tr("当前标定将使用上次的\"") + qs + tr("\"标定参数");
            QMessageBox::StandardButton reply;
            reply = QMessageBox::warning(this, tr("警告"), qs,
                QMessageBox::Ok | QMessageBox::Cancel);
            if (reply == QMessageBox::Cancel) return;
        }
        cv::Size board_size;
        double board_step;
        int board_ind = ui->board_config_cbBox->currentIndex();
        if(board_ind == 0)
        {
            board_size.width = 11;
            board_size.height = 8;
            board_step = 0.015;
        }
        else if(board_ind == 1)
        {
            board_size.width = 9;
            board_size.height = 6;
            board_step = 0.08425;
        }
        double tag_size   = ui->tag_size_sBox->value() * 0.001;
        QString tag_type  = ui->tag_type_cbBox->currentText();
        m_calibrate->setBoardType(board_size, board_step, tag_type, tag_size);
        if(!g_cal_online && g_cal_type != CalibrateType::BodyArm)
        {
            m_path = QFileDialog::getExistingDirectory(this, tr("选择文件夹"), m_path,
                                        QFileDialog::ShowDirsOnly|QFileDialog::DontUseNativeDialog);
            if(m_path == "")
            {
                ui->out_tEdt->insertPlainText(tr("必须指定文件夹！"));
                return;
            }
            m_calibrate->setOfflinePath(m_path);
        }
        g_cal_start.store(true);
        ui->cali_start_pBtn->setText(tr("结束标定"));
        g_logger->info("Start {} calibrating {}...", g_cal_online ? "online" : "offline",
                        calibrateType2String(g_cal_type));
    }
    else
    {
        g_cal_start.store(false);
        g_logger->info("Stop {} calibrating {}...", g_cal_online ? "online" : "offline",
                        calibrateType2String(g_cal_type));
    }
}

void MainWindow::loadBasicInfos()
{
    QString config_file = m_config_path + "basic_info.yaml";
    g_logger->info("Loading basic config from '{}'...", config_file);
    if (!QFile::exists(config_file))
    {
        m_init_ret = -1;
        g_logger->error("Config file '{}' not found!", config_file);
        return;
    }
    g_cal_tags_map = m_config_path + "tags_map.txt";
    if (!QFile::exists(g_cal_tags_map))
    {
        g_logger->error("Tag map file not exist: {}!", g_cal_tags_map);
        m_init_ret = -2;
    }

    // 加载YAML配置文件
    try
    {
        YAML::Node config = YAML::LoadFile(config_file.toStdString());
        if(!config["CalibrationLimits"] || !config["RedisInfo"])
        {
            m_init_ret = -1;
            g_logger->error("No 'CalibrationLimits' or 'RedisInfo' section in '{}'!",
                config_file);
            return;
        }

        YAML::Node node = config["RedisInfo"];
        g_redis_body_addr = node["body_addr"].as<std::string>();
        g_redis_body_pw   = node["body_pw"].as<std::string>();
        g_redis_body_port = node["body_port"].as<int>();

        node = config["CalibrationLimits"];
        g_cal_waist_x_max = node["waist_x_max"].as<float>();
        g_cal_waist_x_min = node["waist_x_min"].as<float>();
        g_cal_waist_z_max = node["waist_z_max"].as<float>();
        g_cal_waist_z_min = node["waist_z_min"].as<float>();
        g_cal_waist_p_max = node["waist_p_max"].as<float>();
        g_cal_waist_p_min = node["waist_p_min"].as<float>();
        g_cal_head_p_max  = node["head_p_max"].as<float>();
        g_cal_head_p_min  = node["head_p_min"].as<float>();
        g_cal_head_y_max  = node["head_y_max"].as<float>();
        g_cal_head_y_min  = node["head_y_min"].as<float>();

        node = config["CalibrationPoints"];
        g_arm_l_joints = node["LeftArm"].as<std::vector<std::vector<double>>>();
        g_arm_r_joints = node["RightArm"].as<std::vector<std::vector<double>>>();
        if(g_arm_l_joints.empty() || g_arm_l_joints.size() < 15 || g_arm_l_joints[0].size() != 7)
            g_arm_l_joints.clear();
        if(g_arm_r_joints.empty() || g_arm_r_joints.size() < 15 || g_arm_r_joints[0].size() != 7)
            g_arm_r_joints.clear();

        std::cout<<"  LeftArm:"<<std::endl;
        for(uint i = 0; i < g_arm_l_joints.size(); ++i)
        {
            std::cout<<"    - [";
            for (uint j = 0; j < 6; ++j)
                std::cout<<g_arm_l_joints[i][j]<<", ";
            std::cout<<g_arm_l_joints[i][6]<<"]"<<std::endl;
        }
        std::cout<<"  RightArm:"<<std::endl;
        for(uint i = 0; i < g_arm_r_joints.size(); ++i)
        {
            std::cout<<"    - [";
            for (uint j = 0; j < 6; ++j)
                std::cout<<g_arm_r_joints[i][j]<<", ";
            std::cout<<g_arm_r_joints[i][6]<<"]"<<std::endl;
        }

        g_logger->info("Loaded basic info succeed from '{}'!", config_file);
    }
    catch (const YAML::Exception& e)
    {
        m_init_ret = -1;
        g_logger->error("Load file '{}' error: {}!", config_file, e.what());
    }
    catch (const std::exception& e)
    {
        m_init_ret = -1;
        g_logger->error("Faild to load file '{}': {}!", config_file, e.what());
    }
}

void MainWindow::loadCameraConfigs()
{
    m_cam_names<<"eye"<<"chest"<<"Bfront"<<"Bback"<<"Bleft"<<"Bright";
    m_cam_names_zh.insert("eye",    "眼部");
    m_cam_names_zh.insert("chest",  "胸部");
    m_cam_names_zh.insert("Bfront", "底盘前");
    m_cam_names_zh.insert("Bback",  "底盘后");
    m_cam_names_zh.insert("Bleft",  "底盘左");
    m_cam_names_zh.insert("Bright", "底盘右");

    QString config_file = m_config_path + "camera_config.yaml";
    g_logger->info("Loading camera config from '{}'...", config_file);
    if (!QFile::exists(config_file))
    {
        g_logger->error("Config file '{}' not found!", config_file);
        setupDefaultCameraConfigs();
        return;
    }
    g_angstrong_config = m_config_path + "hp60c.json";
    if (!QFile::exists(g_angstrong_config))
    {
        g_logger->error("Angstrong config file not exist: {}!", g_angstrong_config);
        m_init_ret = -4;
    }

    try
    {
        YAML::Node config = YAML::LoadFile(config_file.toStdString());
        if(!config["cameras"])
        {
            g_logger->error("No 'cameras' section in config file!");
            setupDefaultCameraConfigs();
            return;
        }
        for(auto &name : m_cam_names)
        {
            std::string name_str = name.toStdString();
            if(!config["cameras"][name_str])
            {
                g_logger->error("[{}] Camera name not found in config file!", name);
                setupDefaultCameraConfigs();
                return;
            }

            YAML::Node camera_node = config["cameras"][name_str];
            if(getYamlValue(camera_node, "enabled", false))
            {
                CameraConfig cfg;
                cfg.name = name;
                cfg.id   = QString::fromStdString(config["cameras"][name_str]["id"].as<std::string>());
                cfg.type = QString::fromStdString(config["cameras"][name_str]["type"].as<std::string>());
                cfg.use_param_from_file = config["cameras"][name_str]["param_in_file"].as<bool>();
                if(cfg.type != "berxel" && cfg.type != "angstrong")
                {
                    g_logger->error("[{}] Wrong camera type: {}!", name, cfg.type);
                    setupDefaultCameraConfigs();
                    return;
                }
                g_logger->info("[{}] id: {}, type: {}, param in file: {}.",
                    name, cfg.id, cfg.type, cfg.use_param_from_file ? "true" : "false");
                m_cam_configs[name] = cfg;
            }
        }
        m_init_ret = 0;
        g_logger->info("Loaded camera configurations succeed from '{}'.", config_file);
        g_logger->info("Loaded total {} camera configurations.", m_cam_configs.size());
    }
    catch (const YAML::Exception& e)
    {
        g_logger->error("Load file '{}' error: {}!", config_file, e.what());
        setupDefaultCameraConfigs();
    }
    catch (const std::exception& e)
    {
        g_logger->error("Faild to load file '{}': {}!", config_file, e.what());
        setupDefaultCameraConfigs();
    }
}

void MainWindow::loadCameraParameters()
{
    for(auto cfg : m_cam_configs)
    {
        if(!cfg.use_param_from_file) continue;
        QString path = m_config_path + "camera_" + cfg.name + ".json";
        g_logger->info("[{}] Loading camera parameter from '{}'...", cfg.name, path);
        if (!QFile::exists(path))
        {
            m_init_ret = -6;
            g_logger->error("[{}] Parameter file '{}' not found!", cfg.name, path);
            return;
        }
        QJsonObject jo;
        if(!loadJson(path, jo))
        {
            m_init_ret = -6;
            return;
        }
        g_cam_params[cfg.name] = jo;
        g_logger->info("[{}] Loaded camera parameters from '{}'.", cfg.name, path);
    }
}

void MainWindow::setupDefaultCameraConfigs()
{
    m_init_ret = -3;
    g_logger->warn("Setting up default camera configurations...");
    m_cam_configs.clear();
    for(auto &name : m_cam_names)
    {
        CameraConfig cfg;
        cfg.name = name;
        if(name == "eye")         cfg.id = "192.168.3.179";
        else if(name == "chest")  cfg.id = "192.168.3.199";
        else if(name == "Bfront") cfg.id = "2.4.2";
        else if(name == "Bback")  cfg.id = "2.3.4";
        else if(name == "Bleft")  cfg.id = "2.4.5";
        else if(name == "Bright") cfg.id = "2.4.4";
        if(name == "eye" || name == "chest")
        {
            cfg.type = "berxel";
        }
        else if(name == "Bfront" || name == "Bback" || name == "Bleft" || name == "Bright")
        {
            cfg.type = "angstrong";
        }
        cfg.use_param_from_file = true;
        m_cam_configs[name] = cfg;
    }
}


