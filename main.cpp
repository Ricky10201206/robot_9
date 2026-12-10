#include "mainwindow.h"
#include <QApplication>
#include <opencv2/opencv.hpp>
#include <QFile>
#include <QFontDatabase>

int main(int argc, char *argv[])
{
    CustomLogger::Config config;
    config.base_path = "/var/tmp/AGILogs";
    CustomLogger& cl = CustomLogger::instance();
    cl.initialize(config);
    g_logger = cl.getLogger("Calibration");

    QApplication a(argc, argv);

    QFontDatabase fontDatabase;
    // 尝试加载 Noto Sans CJK SC
    int id = fontDatabase.addApplicationFont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc");
    if (id != -1)
    {
        QStringList families = fontDatabase.applicationFontFamilies(id);
        if (!families.isEmpty())
        {
            QString family = families.at(0);
            QFont font(family);
            a.setFont(font);
//            qDebug() << "Successfully loaded font family:" << family;
        }
        else
        {
            g_logger->warn("No families found for the specified font!");
        }
    }
    else
    {
        g_logger->warn("Failed to load font file!");
    }

    MainWindow w;
    w.show();
    return a.exec();
}
