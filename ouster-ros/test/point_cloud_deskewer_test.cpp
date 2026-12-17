#include <gtest/gtest.h>
#include <ouster/lidar_scan.h>

// prevent clang-format from altering the location of "ouster_ros/os_ros.h", the
// header file needs to be the first include due to PCL_NO_PRECOMPILE flag
// clang-format off
#include "ouster_ros/os_ros.h"
// clang-format on
#include "../src/point_cloud_deskewer.h"

using namespace ouster_ros;

namespace {

constexpr int W = 4;
constexpr int H = 2;
constexpr uint64_t T0 = 1'000'000'000'000ULL;  // scan start [ns]
constexpr uint64_t DT = 10'000'000ULL;          // column spacing [ns]

// the lidar moves along x of the world by 1 m per column
geometry_msgs::msg::TransformStamped world_to_lidar(uint64_t ts) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = rclcpp::Time(ts);
    tf.header.frame_id = "world";
    tf.child_frame_id = "lidar";
    tf.transform.translation.x = static_cast<double>(ts - T0) / DT;
    tf.transform.rotation.w = 1.0;
    return tf;
}

}  // namespace

class PointCloudDeskewerTest : public ::testing::Test {
   protected:
    void SetUp() override {
        clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
        tf_buffer = std::make_shared<tf2_ros::Buffer>(clock);
        ls = ouster::LidarScan(W, H);
        for (int col = 0; col < W; ++col) ls.timestamp()(col) = T0 + col * DT;
    }

    PointCloudProcessor_DeskewFn create(bool publish_raw_fallback) {
        return PointCloudDeskewer::create(
            tf_buffer, rclcpp::get_logger("deskewer_test"), clock,
            std::string("lidar"), std::string("world"), rclcpp::Duration(0, 0),
            publish_raw_fallback);
    }

    void add_tfs(uint64_t from, uint64_t until) {
        for (uint64_t ts = from; ts <= until; ts += DT)
            tf_buffer->setTransform(world_to_lidar(ts), "test");
    }

    // x of the origin of the lidar at the time of column col in the lidar
    // frame at the time of the scan
    double deskewed_x(int col) const {
        EXPECT_TRUE(col_tfs[col].has_value());
        if (!col_tfs[col]) return std::nan("");
        const Eigen::Vector3f pt = *col_tfs[col] * Eigen::Vector3f::Zero();
        EXPECT_NEAR(pt.y(), 0.0, 1e-5);
        EXPECT_NEAR(pt.z(), 0.0, 1e-5);
        return pt.x();
    }

    rclcpp::Clock::SharedPtr clock;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer;
    ouster::LidarScan ls;
    ColumnTransforms col_tfs;
};

TEST_F(PointCloudDeskewerTest, DeskewsColumnsToScanTime) {
    add_tfs(T0, T0 + (W - 1) * DT);

    ASSERT_TRUE(create(false)(ls, T0, col_tfs));
    ASSERT_EQ(col_tfs.size(), static_cast<size_t>(W));
    // a point at the origin of the lidar at the time of column col is col
    // meters ahead of the lidar at the start of the scan
    for (int col = 0; col < W; ++col) EXPECT_NEAR(deskewed_x(col), col, 1e-5);
}

TEST_F(PointCloudDeskewerTest, SkipsDroppedColumns) {
    add_tfs(T0, T0 + (W - 1) * DT);
    ls.timestamp()(2) = 0;

    ASSERT_TRUE(create(false)(ls, T0, col_tfs));
    EXPECT_FALSE(col_tfs[2].has_value());
    EXPECT_NEAR(deskewed_x(3), 3.0, 1e-5);
}

TEST_F(PointCloudDeskewerTest, UsesNearestColumnWithoutTf) {
    // no TF for column 0
    add_tfs(T0 + DT, T0 + (W - 1) * DT);

    ASSERT_TRUE(create(false)(ls, T0 + DT, col_tfs));
    EXPECT_NEAR(deskewed_x(0), 0.0, 1e-5);
    EXPECT_NEAR(deskewed_x(1), 0.0, 1e-5);
    EXPECT_NEAR(deskewed_x(3), 2.0, 1e-5);
}

TEST_F(PointCloudDeskewerTest, MissingTfToScanEnd) {
    add_tfs(T0, T0 + (W - 2) * DT);

    EXPECT_FALSE(create(false)(ls, T0, col_tfs));

    // the raw points are published
    EXPECT_TRUE(create(true)(ls, T0, col_tfs));
    EXPECT_TRUE(col_tfs.empty());
}

TEST_F(PointCloudDeskewerTest, NoColumnTimestamps) {
    add_tfs(T0, T0 + (W - 1) * DT);
    ls.timestamp().setZero();

    EXPECT_FALSE(create(false)(ls, T0, col_tfs));
    EXPECT_TRUE(create(true)(ls, T0, col_tfs));
    EXPECT_TRUE(col_tfs.empty());
}
