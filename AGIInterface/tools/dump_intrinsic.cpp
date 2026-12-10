// 读取 Berxel 相机内参（按 SDK 文档 3.2.17 / 3.4.6 / 3.4.7 / 4.11 章节）
#include <cstdio>
#include <cstring>
#include <cstdlib>

#include "BerxelHawkContext.h"
#include "BerxelHawkDevice.h"
#include "BerxelHawkDefines.h"

using namespace berxel;

int main(int argc, char** argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: %s <camera_ip>\n", argv[0]);
        return 1;
    }
    const char* ip = argv[1];

    BerxelHawkContext* ctx = BerxelHawkContext::getBerxelContext();
    if (!ctx) {
        fprintf(stderr, "ERROR: getBerxelContext failed\n");
        return 2;
    }

    BerxelHawkDeviceInfo* list = nullptr;
    uint32_t count = 0;
    ctx->getDeviceList(&list, &count);
    fprintf(stderr, "found %u device(s)\n", count);
    int idx = -1;
    for (uint32_t i = 0; i < count; ++i) {
        fprintf(stderr, "  [%u] address=%s\n", i, list[i].deviceAddress);
        if (strcmp(list[i].deviceAddress, ip) == 0) idx = (int)i;
    }
    if (idx < 0) {
        fprintf(stderr, "ERROR: camera %s not found\n", ip);
        return 3;
    }

    BerxelHawkDevice* dev = ctx->openDevice(list[idx]);
    if (!dev) {
        fprintf(stderr, "ERROR: openDevice failed\n");
        return 4;
    }

    BerxelHawkDeviceIntrinsicParams p;
    memset(&p, 0, sizeof(p));
    int ret = dev->getDeviceIntriscParams(&p);
    fprintf(stderr, "getDeviceIntriscParams ret=%d\n", ret);
    if (ret != 0) {
        ctx->closeDevice(dev);
        return 5;
    }

    BerxelHawkCameraIntrinsic color, ir;
    float rot[9] = {0}, trans[3] = {0};
    memset(&color, 0, sizeof(color));
    memset(&ir, 0, sizeof(ir));
    memcpy(&color, p.colorIntrinsicParams, sizeof(color));
    memcpy(&ir,    p.liteIrIntrinsicParams, sizeof(ir));
    memcpy(rot,    p.rotateIntrinsicParams, sizeof(rot));
    memcpy(trans,  p.translationIntrinsicParams, sizeof(trans));

    printf("{\n");
    printf("  \"RGB_Sensor_Intrinsic\": {\"fx\": %.10g, \"fy\": %.10g, \"cx\": %.10g, \"cy\": %.10g},\n",
           color.fxParam, color.fyParam, color.cxParam, color.cyParam);
    printf("  \"RGB_Distortion\": {\"k1\": %.10g, \"k2\": %.10g, \"k3\": %.10g, \"p1\": %.10g, \"p2\": %.10g},\n",
           color.k1Param, color.k2Param, color.k3Param, color.p1Param, color.p2Param);
    printf("  \"IR_Sensor_Intrinsic\": {\"fx\": %.10g, \"fy\": %.10g, \"cx\": %.10g, \"cy\": %.10g},\n",
           ir.fxParam, ir.fyParam, ir.cxParam, ir.cyParam);
    printf("  \"IR_Distortion\": {\"k1\": %.10g, \"k2\": %.10g, \"k3\": %.10g, \"p1\": %.10g, \"p2\": %.10g},\n",
           ir.k1Param, ir.k2Param, ir.k3Param, ir.p1Param, ir.p2Param);
    printf("  \"Camera_Rotation\": [%.10g, %.10g, %.10g, %.10g, %.10g, %.10g, %.10g, %.10g, %.10g],\n",
           rot[0], rot[1], rot[2], rot[3], rot[4], rot[5], rot[6], rot[7], rot[8]);
    printf("  \"Camera_Translation\": [%.10g, %.10g, %.10g]\n", trans[0], trans[1], trans[2]);
    printf("}\n");

    ctx->closeDevice(dev);
    return 0;
}
