// Timing hooks for the physical RTAB-Map RGB-D odometry process.
// This library observes calls, then forwards them with the original arguments.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <utility>

#include <dlfcn.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl/publisher.h>
#include <rcl/subscription.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/SensorData.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

namespace
{
using Nanoseconds = std::int64_t;
constexpr Nanoseconds gap_threshold = 350'000'000;
constexpr Nanoseconds stamp_tolerance = 5'000;
constexpr Nanoseconds depth_tolerance = 20'000'000;
constexpr std::size_t history_size = 24;

enum Stage { rgb, depth, camera_info, synchronized, handoff, compute_begin, compute_end, stage_count };

struct Sample
{
    Nanoseconds stamp;
    Nanoseconds time;
    Nanoseconds rgb_stamp = 0;
    Nanoseconds depth_stamp = 0;
    Nanoseconds info_stamp = 0;
};

using History = std::array<std::deque<Sample>, stage_count>;

template<class Clock>
Nanoseconds now_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count();
}

Nanoseconds stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
    return stamp.sec * 1'000'000'000LL + stamp.nanosec;
}

double ms(Nanoseconds duration) { return duration / 1'000'000.0; }

template<typename Function>
Function original(const char * name)
{
    auto * address = dlsym(RTLD_NEXT, name);
    if (!address) {
        std::fprintf(stderr, "VO_DIAGNOSTICS incompatible library symbol: %s\n", name);
        std::abort();
    }
    return reinterpret_cast<Function>(address);
}

const Sample * find_sample(
    const History & history, Stage stage, Nanoseconds stamp, Nanoseconds tolerance = 0)
{
    const Sample * nearest = nullptr;
    for (const auto & sample : history[stage]) {
        const auto delta = std::abs(sample.stamp - stamp);
        if (delta <= tolerance && (!nearest || delta < std::abs(nearest->stamp - stamp))) {
            nearest = &sample;
        }
    }
    return nearest;
}

void append_duration(
    std::ostringstream & line, const char * label, Nanoseconds end, Nanoseconds start)
{
    line << ' ' << label << '=';
    if (end && start && end >= start) {
        line << ms(end - start);
    } else {
        line << "na";
    }
}

class Diagnostics
{
public:
    void record(Stage stage, Sample sample)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        auto & queue = history_[stage];
        queue.push_back(sample);
        if (queue.size() > history_size) {
            queue.pop_front();
        }
    }

    void output(Nanoseconds stamp, Nanoseconds time, Nanoseconds wall)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto * sync = find_sample(history_, synchronized, stamp);
        const auto * sent = find_sample(history_, handoff, stamp);
        const auto * begin = find_sample(history_, compute_begin, stamp, stamp_tolerance);
        const auto * end = find_sample(history_, compute_end, stamp, stamp_tolerance);
        Nanoseconds last_input_time = 0;
        if (sync) {
            const auto * image = find_sample(history_, rgb, sync->rgb_stamp);
            const auto * depth_image = find_sample(history_, depth, sync->depth_stamp);
            const auto * info = find_sample(history_, camera_info, sync->info_stamp);
            if (image && depth_image && info) {
                last_input_time = std::max({image->time, depth_image->time, info->time});
            }
        }
        const bool full_hooks = last_input_time && sync && sent && begin && end;
        if (full_hooks && !full_hooks_reported_) {
            std::fprintf(stderr, "VO_DIAGNOSTICS active gap_threshold_ms=350 hooks=take,sync,handoff,compute,publish\n");
            full_hooks_reported_ = true;
        } else if (!output_stamp_ && !full_hooks) {
            std::fprintf(stderr, "VO_DIAGNOSTICS incomplete hooks take=%d sync=%d handoff=%d compute=%d\n",
                last_input_time != 0, sync != nullptr, sent != nullptr, begin && end);
        }
        if (output_time_ && time - output_time_ >= gap_threshold) {
            std::ostringstream line;
            line << std::fixed << std::setprecision(3)
                 << "VO_GAP output_gap_ms=" << ms(time - output_time_)
                 << " stamp_gap_ms=" << ms(stamp - output_stamp_)
                 << " output_stamp_ns=" << stamp
                 << " previous_stamp_ns=" << output_stamp_
                 << " previous_age_ms=" << ms(output_age_)
                 << " current_age_ms=" << ms(wall - stamp);
            append_duration(line, "stamp_to_last_input_ms",
                last_input_time ? wall - (time - last_input_time) : 0, stamp);
            append_duration(line, "last_input_to_sync_ms", sync ? sync->time : 0, last_input_time);
            append_duration(line, "sync_to_handoff_ms", sent ? sent->time : 0, sync ? sync->time : 0);
            append_duration(line, "handoff_to_compute_ms", begin ? begin->time : 0, sent ? sent->time : 0);
            append_duration(line, "compute_ms", end ? end->time : 0, begin ? begin->time : 0);
            append_duration(line, "compute_to_publish_ms", time, end ? end->time : 0);
            line << " intervening_rgb=[";
            bool separator = false;
            for (const auto & frame : history_[rgb]) {
                if (frame.stamp <= output_stamp_ || frame.stamp >= (sync ? sync->rgb_stamp : stamp)) {
                    continue;
                }
                if (separator) {
                    line << ';';
                }
                separator = true;
                describe_frame(line, frame.stamp);
            }
            line << ']';
            std::fprintf(stderr, "%s\n", line.str().c_str());
        }
        output_stamp_ = stamp;
        output_time_ = time;
        output_age_ = wall - stamp;
    }

private:
    void describe_frame(std::ostringstream & line, Nanoseconds stamp) const
    {
        const auto & pairs = history_[synchronized];
        const auto pair = std::find_if(pairs.begin(), pairs.end(),
            [stamp](const Sample & sample) { return sample.rgb_stamp == stamp; });
        const auto * sync = pair != pairs.end() ? &*pair : nullptr;
        const auto * depth_image = sync ? find_sample(history_, depth, sync->depth_stamp) :
            find_sample(history_, depth, stamp, depth_tolerance);
        const auto * info = find_sample(history_, camera_info, sync ? sync->info_stamp : stamp);
        line << "{rgb_stamp_ns=" << stamp << " since_previous_ms=" << ms(stamp - output_stamp_)
             << " depth=" << (depth_image ? (sync ? "matched" : "near") : "not_seen")
             << " camera_info=" << (info ? "received" : "not_seen")
             << " sync=" << (sync != nullptr);
        if (sync) {
            line << " selected_stamp_ns=" << sync->stamp
                 << " selected_since_previous_ms=" << ms(sync->stamp - output_stamp_)
                 << " handoff=" << (find_sample(history_, handoff, sync->stamp) != nullptr)
                 << " computed=" << (find_sample(history_, compute_begin, sync->stamp, stamp_tolerance) != nullptr);
        }
        line << '}';
    }

    History history_;
    std::mutex mutex_;
    Nanoseconds output_stamp_ = 0;
    Nanoseconds output_time_ = 0;
    Nanoseconds output_age_ = 0;
    bool full_hooks_reported_ = false;
};

Diagnostics & diagnostics()
{
    static Diagnostics instance;
    return instance;
}
}  // namespace

rcl_ret_t rcl_take(const rcl_subscription_t * subscription, void * message,
    rmw_message_info_t * metadata, rmw_subscription_allocation_t * allocation)
{
    static const auto call = original<decltype(&rcl_take)>("rcl_take");
    const auto result = call(subscription, message, metadata, allocation);
    const char * topic = result == RCL_RET_OK ? rcl_subscription_get_topic_name(subscription) : nullptr;
    if (!topic || !message) {
        return result;
    }
    if (!std::strcmp(topic, "/oak/rgb/camera_info")) {
        const auto & info = *static_cast<const sensor_msgs::msg::CameraInfo *>(message);
        diagnostics().record(camera_info, {stamp_ns(info.header.stamp), now_ns<std::chrono::steady_clock>()});
    } else if (!std::strcmp(topic, "/oak/rgb/image_rect") || !std::strcmp(topic, "/oak/stereo/image_raw")) {
        const auto & image = *static_cast<const sensor_msgs::msg::Image *>(message);
        const auto stage = !std::strcmp(topic, "/oak/rgb/image_rect") ? rgb : depth;
        diagnostics().record(stage, {stamp_ns(image.header.stamp), now_ns<std::chrono::steady_clock>()});
    }
    return result;
}

rcl_ret_t rcl_publish(const rcl_publisher_t * publisher, const void * message,
    rmw_publisher_allocation_t * allocation)
{
    static const auto call = original<decltype(&rcl_publish)>("rcl_publish");
    const auto result = call(publisher, message, allocation);
    const char * topic = result == RCL_RET_OK ? rcl_publisher_get_topic_name(publisher) : nullptr;
    if (topic && message && !std::strcmp(topic, "/visual_odom")) {
        const auto & odom = *static_cast<const nav_msgs::msg::Odometry *>(message);
        diagnostics().output(stamp_ns(odom.header.stamp), now_ns<std::chrono::steady_clock>(),
            now_ns<std::chrono::system_clock>());
    }
    return result;
}

// These two symbols match the verified native RTAB-Map ROS build on the Pi.
#define RGBD_CALLBACK "_ZN12rtabmap_odom12RGBDOdometry8callbackESt10shared_ptrIKN11sensor_msgs3msg6Image_ISaIvEEEES8_S1_IKNS3_11CameraInfo_IS5_EEE"
#define ODOM_HANDOFF "_ZN12rtabmap_odom11OdometryROS11processDataERN7rtabmap10SensorDataERKN8std_msgs3msg7Header_ISaIvEEE"

using Image = sensor_msgs::msg::Image::ConstSharedPtr;
using CameraInfo = sensor_msgs::msg::CameraInfo::ConstSharedPtr;

extern "C" void rgbd_callback(void *, Image, Image, CameraInfo) asm(RGBD_CALLBACK);
extern "C" void rgbd_callback(void * self, Image image, Image depth_image, CameraInfo info)
{
    static const auto call = original<decltype(&rgbd_callback)>(RGBD_CALLBACK);
    const auto image_stamp = stamp_ns(image->header.stamp);
    const auto depth_stamp = stamp_ns(depth_image->header.stamp);
    diagnostics().record(synchronized, {std::max(image_stamp, depth_stamp), now_ns<std::chrono::steady_clock>(),
        image_stamp, depth_stamp, stamp_ns(info->header.stamp)});
    call(self, std::move(image), std::move(depth_image), std::move(info));
}

extern "C" void odom_handoff(void *, rtabmap::SensorData &, const std_msgs::msg::Header &) asm(ODOM_HANDOFF);
extern "C" void odom_handoff(void * self, rtabmap::SensorData & data, const std_msgs::msg::Header & header)
{
    static const auto call = original<decltype(&odom_handoff)>(ODOM_HANDOFF);
    diagnostics().record(handoff, {stamp_ns(header.stamp), now_ns<std::chrono::steady_clock>()});
    call(self, data, header);
}

rtabmap::Transform rtabmap::Odometry::process(SensorData & data, const Transform & guess, OdometryInfo * info)
{
    using Function = Transform (*)(Odometry *, SensorData &, const Transform &, OdometryInfo *);
    static const auto call = original<Function>(
        "_ZN7rtabmap8Odometry7processERNS_10SensorDataERKNS_9TransformEPNS_12OdometryInfoE");
    const auto stamp = static_cast<Nanoseconds>(std::llround(data.stamp() * 1'000'000'000.0));
    diagnostics().record(compute_begin, {stamp, now_ns<std::chrono::steady_clock>()});
    auto result = call(this, data, guess, info);
    diagnostics().record(compute_end, {stamp, now_ns<std::chrono::steady_clock>()});
    return result;
}
