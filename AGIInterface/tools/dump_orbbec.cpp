// 读取 Orbbec Gemini 305 内参/畸变/D2C 外参（OrbbecSDK v2）
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <libobsensor/ObSensor.hpp>

int main(int argc, char** argv)
{
    const uint32_t W = (argc > 1) ? (uint32_t)atoi(argv[1]) : 640;
    const uint32_t H = (argc > 2) ? (uint32_t)atoi(argv[2]) : 480;
    const char* wantSn = (argc > 3) ? argv[3] : nullptr;

    ob::Context ctx;
    auto devList = ctx.queryDeviceList();
    uint32_t n = devList->getCount();
    fprintf(stderr, "found %u orbbec device(s)\n", n);

    for (uint32_t i = 0; i < n; ++i) {
        auto dev = devList->getDevice(i);
        auto info = dev->getDeviceInfo();
        std::string sn = info->getSerialNumber();
        std::string name = info->getName();
        fprintf(stderr, "  [%u] sn=%s name=%s\n", i, sn.c_str(), name.c_str());
        if (wantSn && sn != wantSn) continue;

        ob::Pipeline pipe(dev);
        OBCameraParam p = pipe.getCameraParamWithProfile(W, H, W, H);

        printf("{\n");
        printf("  \"serial\": \"%s\",\n", sn.c_str());
        printf("  \"name\": \"%s\",\n", name.c_str());
        printf("  \"width\": %u, \"height\": %u,\n", W, H);
        printf("  \"RGB_Sensor_Intrinsic\": {\"fx\": %.6f, \"fy\": %.6f, \"cx\": %.6f, \"cy\": %.6f},\n",
               p.rgbIntrinsic.fx, p.rgbIntrinsic.fy, p.rgbIntrinsic.cx, p.rgbIntrinsic.cy);
        printf("  \"RGB_Distortion\": {\"k1\": %.6f, \"k2\": %.6f, \"k3\": %.6f, \"k4\": %.6f, \"k5\": %.6f, \"k6\": %.6f, \"p1\": %.6f, \"p2\": %.6f, \"model\": %d},\n",
               p.rgbDistortion.k1, p.rgbDistortion.k2, p.rgbDistortion.k3,
               p.rgbDistortion.k4, p.rgbDistortion.k5, p.rgbDistortion.k6,
               p.rgbDistortion.p1, p.rgbDistortion.p2, (int)p.rgbDistortion.model);
        printf("  \"TOF_Sensor_Intrinsic\": {\"fx\": %.6f, \"fy\": %.6f, \"cx\": %.6f, \"cy\": %.6f},\n",
               p.depthIntrinsic.fx, p.depthIntrinsic.fy, p.depthIntrinsic.cx, p.depthIntrinsic.cy);
        printf("  \"TOF_Distortion\": {\"k1\": %.6f, \"k2\": %.6f, \"k3\": %.6f, \"k4\": %.6f, \"k5\": %.6f, \"k6\": %.6f, \"p1\": %.6f, \"p2\": %.6f, \"model\": %d},\n",
               p.depthDistortion.k1, p.depthDistortion.k2, p.depthDistortion.k3,
               p.depthDistortion.k4, p.depthDistortion.k5, p.depthDistortion.k6,
               p.depthDistortion.p1, p.depthDistortion.p2, (int)p.depthDistortion.model);
        printf("  \"Camera_Rotation\": [%.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f],\n",
               p.transform.rot[0], p.transform.rot[1], p.transform.rot[2],
               p.transform.rot[3], p.transform.rot[4], p.transform.rot[5],
               p.transform.rot[6], p.transform.rot[7], p.transform.rot[8]);
        printf("  \"Camera_Translation\": [%.6f, %.6f, %.6f]\n",
               p.transform.trans[0], p.transform.trans[1], p.transform.trans[2]);
        printf("}\n");

    }
    return 0;
}
