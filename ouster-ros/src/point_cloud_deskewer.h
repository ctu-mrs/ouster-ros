/**
 * @file point_cloud_deskewer.h
 * @brief motion compensation (deskewing) of the points of a LidarScan using TF
 *
 * Each column of a LidarScan is measured at a different time. The points of
 * each column are transformed from the point cloud frame at the time of the
 * column to the point cloud frame at the time of the scan (the stamp of the
 * point cloud message) through a world-fixed frame, so that the motion of the
 * sensor during the scan is compensated.
 */

#pragma once

// prevent clang-format from altering the location of "ouster_ros/os_ros.h", the
// header file needs to be the first include due to PCL_NO_PRECOMPILE flag
// clang-format off
#include "ouster_ros/os_ros.h"
// clang-format on

#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "point_cloud_processor.h"

namespace ouster_ros {

class PointCloudDeskewer {
   public:
    /**
     * @param[in] tf_buffer the TF buffer for looking up transforms, it has to
     * be filled by a TF listener with a dedicated thread for lookup_timeout to
     * be used
     * @param[in] logger logger to report deskewing problems to
     * @param[in] clock clock used for throttling the reports
     * @param[in] cloud_frame name of the frame of the point cloud, used both as
     * the source and the target frame of the TF
     * @param[in] fixed_frame name of a world-fixed frame to be used as the
     * middle frame for the TF
     * @param[in] lookup_timeout how long to wait for the transformation to the
     * end of the scan to become available
     * @param[in] publish_raw_fallback publish the raw (not deskewed) cloud when
     * deskewing fails
     */
    PointCloudDeskewer(std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                       const rclcpp::Logger& logger,
                       rclcpp::Clock::SharedPtr clock,
                       const std::string& cloud_frame,
                       const std::string& fixed_frame,
                       const rclcpp::Duration& lookup_timeout,
                       bool publish_raw_fallback)
        : tf_buffer_(std::move(tf_buffer)),
          logger_(logger),
          clock_(std::move(clock)),
          cloud_frame_(cloud_frame),
          fixed_frame_(fixed_frame),
          lookup_timeout_(lookup_timeout),
          publish_raw_fallback_(publish_raw_fallback) {}

    template <typename... Args>
    static PointCloudProcessor_DeskewFn create(Args&&... args) {
        auto deskewer =
            std::make_shared<PointCloudDeskewer>(std::forward<Args>(args)...);
        return [deskewer](const ouster::LidarScan& ls, uint64_t scan_ts,
                          ColumnTransforms& col_tfs) {
            return deskewer->column_transforms(ls, scan_ts, col_tfs);
        };
    }

    /**
     * Look up the transformations deskewing each column of a scan
     * @param[in] ls the LidarScan to deskew
     * @param[in] scan_ts the time of the scan (and the stamp of the point
     * cloud message) to deskew the points to
     * @param[out] col_tfs the transformation of each column, empty for dropped
     * columns; empty if the points are to be published raw
     * @return true if the points should be published: they can be deskewed,
     * or deskewing is not possible (no valid column timestamps or the
     * transformation is not available within lookup_timeout) and
     * publish_raw_fallback is set
     */
    bool column_transforms(const ouster::LidarScan& ls, uint64_t scan_ts,
                           ColumnTransforms& col_tfs) {
        if (lookup_column_transforms(ls, scan_ts, col_tfs)) return true;

        col_tfs.clear();
        if (publish_raw_fallback_) return true;
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                             "Deskewing failed and publish_raw_fallback is "
                             "false, not publishing.");
        return false;
    }

   private:
    // transformation of the point cloud frame to the fixed frame at time ts;
    // no waiting for the transformation, unlike the rclcpp::Time overload
    Eigen::Isometry3f fixed_from_cloud(uint64_t ts) const {
        const auto tf = tf_buffer_->lookupTransform(
            fixed_frame_, cloud_frame_,
            tf2::TimePoint(std::chrono::nanoseconds(ts)));
        return tf2::transformToEigen(tf.transform).cast<float>();
    }

    bool lookup_column_transforms(const ouster::LidarScan& ls,
                                  uint64_t scan_ts, ColumnTransforms& col_tfs) {
        const auto ts_raw = ls.timestamp();

        int last_col = ls.w - 1;
        while (last_col >= 0 && ts_raw(last_col) == 0) last_col--;
        if (last_col < 0) {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                                 "Cloud has no timestamps! Not deskewing.");
            return false;
        }

        Eigen::Isometry3f cloud_from_fixed_at_scan;
        try {
            // wait for the transformation to the end of the scan to become
            // available
            tf_buffer_->lookupTransform(fixed_frame_, cloud_frame_,
                                        rclcpp::Time(static_cast<int64_t>(ts_raw(last_col))),
                                        lookup_timeout_);
            cloud_from_fixed_at_scan = fixed_from_cloud(scan_ts).inverse();
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_STREAM_THROTTLE(logger_, *clock_, 1000,
                                        "Cannot deskew: " << ex.what());
            return false;
        }

        col_tfs.assign(ls.w, std::nullopt);
        std::vector<int> valid_cols;
        std::vector<int> invalid_cols;
        int dropped_cols = 0;
        for (auto col_it = 0; col_it < ls.w; col_it++) {
            const auto col_ts = ts_raw(col_it);
            // check for dropped packets
            if (col_ts == 0) {
                dropped_cols++;
                continue;
            }

            try {
                col_tfs[col_it] =
                    cloud_from_fixed_at_scan * fixed_from_cloud(col_ts);
                valid_cols.push_back(col_it);
            } catch (const tf2::TransformException&) {
                invalid_cols.push_back(col_it);
            }
        }

        if (valid_cols.empty()) {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                                 "Cannot deskew: no column has a transform.");
            return false;
        }

        if (!invalid_cols.empty()) {
            // use the transformation of the nearest column, which has one
            for (const auto col_it : invalid_cols) {
                const auto next = std::lower_bound(valid_cols.begin(),
                                                   valid_cols.end(), col_it);
                const bool use_prev =
                    next == valid_cols.end() ||
                    (next != valid_cols.begin() &&
                     col_it - *std::prev(next) <= *next - col_it);
                col_tfs[col_it] = col_tfs[use_prev ? *std::prev(next) : *next];
            }
            RCLCPP_WARN_STREAM_THROTTLE(
                logger_, *clock_, 1000,
                "Could not estimate motion of \""
                    << cloud_frame_ << "\" through fixed frame \""
                    << fixed_frame_ << "\" for some points ("
                    << invalid_cols.size() * ls.h << "/" << ls.w * ls.h
                    << "), they are corrected using the motion of the "
                       "nearest column.");
        }

        if (dropped_cols > 0) {
            RCLCPP_WARN_STREAM_THROTTLE(
                logger_, *clock_, 1000,
                "Some packets were lost ("
                    << dropped_cols << " columns are missing) - some points ("
                    << dropped_cols * ls.h << "/" << ls.w * ls.h
                    << ") are missing.");
        }

        return true;
    }

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::Logger logger_;
    rclcpp::Clock::SharedPtr clock_;
    std::string cloud_frame_;
    std::string fixed_frame_;
    rclcpp::Duration lookup_timeout_;
    bool publish_raw_fallback_;
};

}  // namespace ouster_ros
