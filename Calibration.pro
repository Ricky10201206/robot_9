QT       += core gui
#QMAKE_CC+= -g
#QMAKE_CXX+= -g
#QMAKE_LINK+= -g

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++17

# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    angstrongcam.cpp \
    armcontrol.cpp \
    berxelcam.cpp \
    calibrate.cpp \
    custom_log.cpp \
    deltaobscalib.cpp \
    main.cpp \
    mainwindow.cpp \
    param.cpp \
    pose3d.cpp \
    rediswrapper.cpp \
    tianji_robot.cpp

HEADERS += \
    angstrongcam.h \
    armcontrol.h \
    berxelcam.h \
    calibrate.h \
    custom_log.h \
    deltaobscalib.h \
    mainwindow.h \
    param.h \
    pose3d.h \
    rediswrapper.h \
    tianji_robot.h

FORMS += \
    mainwindow.ui

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target

QMAKE_CXXFLAGS += -fno-sized-deallocation

system(uname -m) {
    ARCH = $$system(uname -m)
    equals(ARCH, aarch64): CONFIG += arm64_build
    equals(ARCH, x86_64): CONFIG += x86_build
}

arm64_build {
    # ARM64设备本地编译
    message("Compiling natively on ARM64")

    # berxel
    INCLUDEPATH += /home/niic/Programs/CameraDriver/BerxelSDK/Include
    INCLUDEPATH += /home/niic/Programs/CameraDriver/BerxelSDK/samples/src/Common
    LIBS += -L/home/niic/Programs/CameraDriver/BerxelSDK/libs -lBerxelHawk -lBerxelInterface
    # angstrong
    INCLUDEPATH += /home/niic/Programs/CameraDriver/AngstrongSDK/include
    LIBS += -L/home/niic/Programs/CameraDriver/AngstrongSDK/libs -lAngstrongCameraSdk -lalg_kunlun -lAngKondyorArith \
            -lasusb -lasuvc -lFilt -lturbojpeg -lzmq
    # tianji
    INCLUDEPATH += /home/niic/Programs/Calibration/TianjiSDK/include
    LIBS += -L/home/niic/Programs/Calibration/TianjiSDK/libs/arm64 -lKine -lMarvinSDK
    #INCLUDEPATH += /home/niic/Programs/DualArmControl/ArmLib/HcRobotSDK/include
    #LIBS += -L/home/niic/Programs/DualArmControl/ArmLib/HcRobotSDK/lib -lKine -lMarvinSDK
    # opencv
    INCLUDEPATH += /usr/include/opencv4
    LIBS += -L/usr/lib -lopencv_core -lopencv_imgproc -lopencv_highgui -lopencv_imgcodecs -lopencv_features2d -lopencv_calib3d
    # apriltag
    INCLUDEPATH += /usr/local/include/apriltag
    LIBS += -L/usr/local/lib -lapriltag
    # g2o
    INCLUDEPATH += /usr/local/include/g2o
    LIBS += -L/usr/local/lib -lg2o_core -lg2o_types_slam3d -lg2o_solver_dense -lg2o_types_sba -lg2o_stuff
    # yaml-cpp
    INCLUDEPATH += /usr/include/yaml-cpp
    LIBS += /usr/local/lib/libyaml-cpp.a
    # hiredis
    LIBS += -L/usr/local/lib -lhiredis
    # redis++
    INCLUDEPATH += /usr/local/include/sw
    LIBS += -L/usr/local/lib -lredis++
    # fmt
    LIBS += -lfmt
}
else {
    # x86编译配置
    message("Compiling natively or crossing on x86")
    # common include for x86 or cross complile arm64
    # berxel
    INCLUDEPATH += /home/sung/Programs/BerxelSDK/Include
    INCLUDEPATH += /home/sung/Programs/BerxelSDK/samples/src/Common
    # angstrong
    INCLUDEPATH += /home/sung/Programs/AngstrongSDK/include
    # tianji
    INCLUDEPATH += /home/sung/Programs/TianjiSDK/include
    # opencv
    INCLUDEPATH += /usr/local/include/opencv4

    # linux x86
    INCLUDEPATH += /usr/local/include
    # berxel
    LIBS += -L/home/sung/Programs/BerxelSDK/libs/x86 -lBerxelHawk -lBerxelInterface
    # angstrong
    LIBS += -L/home/sung/Programs/AngstrongSDK/libs/x86 -lAngstrongCameraSdk -lalg_kunlun -lAngKondyorArith \
            -lasusb -lasuvc -lFilt -lturbojpeg -lzmq
    # tianji
    LIBS += -L/home/sung/Programs/TianjiSDK/libs/x86 -lKine -lMarvinSDK
    # opencv
    LIBS += -L/usr/local/lib -lopencv_core -lopencv_imgproc -lopencv_highgui -lopencv_imgcodecs -lopencv_features2d -lopencv_calib3d
    # apriltag
    LIBS += -L/usr/local/lib -lapriltag
    # g2o
    LIBS += -L/usr/local/lib -lg2o_core -lg2o_types_slam3d -lg2o_solver_dense -lg2o_types_sba -lg2o_stuff
    # yaml-cpp
    LIBS += /usr/local/lib/libyaml-cpp.a
    # hiredis
    LIBS += -L/usr/local/lib -lhiredis
    # redis++
    LIBS += -L/usr/local/lib -lredis++
    # fmt
    LIBS += -lfmt

    # linux arm64
#    INCLUDEPATH += /usr/local/arm64/include
#    # berxel
#    LIBS += -L/home/sung/Programs/BerxelSDK/libs/arm64 -lBerxelHawk -lBerxelInterface
#    # angstrong
#    LIBS += -L/home/sung/Programs/AngstrongSDK/libs/arm64 -lAngstrongCameraSdk -lalg_kunlun -lAngKondyorArith \
#            -lasusb -lasuvc -lFilt -lturbojpeg -lzmq
#    # tianji
#    LIBS += -L/home/sung/Programs/TianjiSDK/libs/arm64 -lKine -lMarvinSDK
#    # opencv
#    LIBS += -L/usr/local/arm64/lib -lopencv_core -lopencv_imgproc -lopencv_highgui -lopencv_imgcodecs -lopencv_features2d -lopencv_calib3d
#    # apriltag
#    LIBS += -L/usr/local/arm64/lib -lapriltag
#    # g2o
#    LIBS += -L/usr/local/arm64/lib -lg2o_core -lg2o_types_slam3d -lg2o_solver_dense -lg2o_types_sba -lg2o_stuff
#    # yaml-cpp
#    LIBS += /usr/local/arm64/lib/libyaml-cpp.a
#    # hiredis
#    LIBS += -L/usr/local/arm64/lib -lhiredis
#    # redis++
#    LIBS += -L/usr/local/arm64/lib -lredis++
#    # fmt
#    LIBS += -L/usr/lib/aarch64-linux-gnu -lfmt
}

# linux
INCLUDEPATH += /usr/include/eigen3
INCLUDEPATH += /usr/include/nlohmann

RESOURCES += \
    icons.qrc

