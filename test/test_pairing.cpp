#include "discover.hpp"
#include "rate_stamp.hpp"
#include <fstream>
#include <gtest/gtest.h>
#include <unistd.h>

TEST(WristCapture, FollowsBudgetNotOtherCameraEnableState) {
    fsensors::Options opt;
    EXPECT_EQ(opt.wrist_uvc_bytes("left"), 0);
    opt.right_wrist_uvc_bytes = 1600;
    EXPECT_EQ(opt.wrist_uvc_bytes("right"), 1600);
    EXPECT_EQ(opt.wrist_uvc_bytes("left"), 1600);
    opt.right_wrist_uvc_bytes = 1280;
    opt.right_wrist_with_tactile = false;  // left still independently enabled
    EXPECT_EQ(opt.wrist_uvc_bytes("left"), 1280);
    opt.left_wrist_follows_right = false;
    EXPECT_EQ(opt.wrist_uvc_bytes("left"), 0);
    EXPECT_EQ(opt.wrist_uvc_bytes("right"), 1280);
    opt.wrist = false;
    EXPECT_EQ(opt.wrist_uvc_bytes("right"), 0);
}

TEST(RateMeasurement, CountsOnlyValidHeaderTimestamps) {
    uint8_t le[] = {0,1,0,0, 5,0,0,0, 7,0,0,0};
    uint8_t be[] = {0,0,0,0, 0,0,0,5, 0,0,0,7};
    EXPECT_EQ(fsensors::cdr_header_stamp(le,sizeof(le)), 5000000007ULL);
    EXPECT_EQ(fsensors::cdr_header_stamp(be,sizeof(be)), 5000000007ULL);
    EXPECT_FALSE(fsensors::cdr_header_stamp(le,11));
    be[8]=255;
    EXPECT_FALSE(fsensors::cdr_header_stamp(be,sizeof(be)));
}

TEST(HubPairing, SeparateWristControllerRequiresFullFactoryIdentity) {
    EXPECT_TRUE(fsensors::matching_wrist("TCGU01A46A0006s", "XCA46A0006S"));
    EXPECT_FALSE(fsensors::matching_wrist("TCGU01A46A0006s", "XCA46A0008s"));
    EXPECT_FALSE(fsensors::matching_wrist("TCGU01A46A0006s", "XCA46A0006m"));
    EXPECT_FALSE(fsensors::matching_wrist("TCGU01A46A0006s", "XCA47A0006s"));
}

TEST(HubPairing, VideoAndSerialCompositeInterfacesShareTheSamePhysicalParent) {
    char name[] = "/tmp/taccap-hubs-XXXXXX";
    ASSERT_TRUE(mkdtemp(name));
    namespace fs = std::filesystem;
    fs::path root(name);
    auto mk = [&](const std::string& hub, const std::string& child) {
        auto dev = root / hub / child;
        fs::create_directories(dev / "interface");
        std::ofstream(dev / "idVendor") << "1234";
        std::ofstream(dev / "idProduct") << "5678";
        return dev / "interface";
    };
    auto tty = mk("1-1", "1-1.1");
    auto video = mk("1-1", "1-1.2");
    auto other_bus = mk("5-3", "5-3.2");
    EXPECT_EQ(fsensors::hub_for(tty), fsensors::hub_for(video));
    EXPECT_NE(fsensors::hub_for(tty), fsensors::hub_for(other_bus));
    EXPECT_TRUE(fsensors::hub_for(root / "absent").empty());
    fs::remove_all(root);
}
