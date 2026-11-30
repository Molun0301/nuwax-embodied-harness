#include "online_owner.h"

#include <nuwax_msgs/NativePgoRequest.hpp>
#include <nuwax_msgs/NativePgoResult.hpp>
#include <nuwax_msgs/NativePgoStatus.hpp>

#include <lcm/lcm-cpp.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>

#include <Eigen/Geometry>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace {

using Point = pcl::PointXYZ;
using PointCloud = pcl::PointCloud<Point>;
using Request = nuwax_msgs::NativePgoRequest;
using Result = nuwax_msgs::NativePgoResult;
using Status = nuwax_msgs::NativePgoStatus;

#ifdef NUWAX_NATIVE_PGO_OWNER_TEST
// The isolated fixture supplies a socket-free transport before including this file.
using OwnerTransport = OnlinePgoRecordingTransport;
#else
using OwnerTransport = lcm::LCM;
#endif

constexpr std::size_t kMaxIdentityBytes = 255;
constexpr std::size_t kMaxIcpCloudPoints =
    static_cast<std::size_t>(Result::MAX_LOOP_INLIERS);
constexpr std::size_t kMaxSubmapPoints = 100'000;
constexpr std::size_t kMaxGraphNodes =
    static_cast<std::size_t>(Result::MAX_GRAPH_NODES);
constexpr int kIcpIterationLimit = 50;
// 关键帧按 0.1 米体素采样，对应距离取约三倍体素，避免非重叠几何拉偏配准。
constexpr double kIcpMaxCorrespondenceDistanceM = 0.3;
// 宽配准只为 0.3 米精配准提供独立初值。
constexpr double kLoopReviewCoarseDistanceM = 0.6;
// 比较两种配准作用到当前关键帧中心后的三维位置。
constexpr double kLoopReviewWideAgreementM = 0.06;
// 水平网格初值的间距。
constexpr double kLoopReviewGridStepM = 0.20;
// 搜索圆盘和比较解使用同一位移半径。
constexpr double kLoopReviewGridRadiusM = 1.0;
// 截断近邻距离，限制非重叠点对网格评分的影响。
constexpr double kLoopReviewGridScoreDistanceM = 0.15;
// 评分更好的网格解超出此距离才否决直接配准。
constexpr double kLoopReviewGridAgreementM = 0.10;
constexpr double kIcpStatisticsRangeM = 10.0;
constexpr std::size_t kMinIcpInliers = 20;
constexpr std::size_t kStatusFixedWireBytes = 337;
constexpr std::size_t kStatusStringCount = 7;
constexpr std::size_t kMaxStatusWireBytes =
    kStatusFixedWireBytes +
    kStatusStringCount * (sizeof(int32_t) + kMaxIdentityBytes + 1);
constexpr double kQuaternionNormTolerance = 1.0e-6;
constexpr double kMaxTranslationAbsM = 1'000'000.0;
constexpr auto kHealthPeriod = std::chrono::seconds(1);
constexpr auto kWorkerShutdownBound = std::chrono::milliseconds(300);

static_assert(Result::MAX_GRAPH_NODES == 2'000);
static_assert(Result::MAX_GRAPH_LOOP_EDGES == Result::MAX_GRAPH_NODES - 2);
static_assert(Result::MAX_GRAPH_EDGES ==
              (Result::MAX_GRAPH_NODES - 1) + Result::MAX_GRAPH_LOOP_EDGES);
static_assert(Result::MAX_LOOP_INLIERS == 20'000);
static_assert(Result::MAX_OPTIMIZATION_ITERATIONS == 300);
static_assert(Request::MAX_REGISTERED_BODY_POINT_COUNT >= Result::MAX_LOOP_INLIERS);
static_assert(kMaxStatusWireBytes == 2'157);

template <std::size_t N>
bool allZero(const uint8_t (&value)[N]) {
    return std::all_of(std::begin(value), std::end(value),
                       [](uint8_t byte) { return byte == 0; });
}

template <std::size_t N>
bool equalBytes(const uint8_t (&left)[N], const uint8_t (&right)[N]) {
    return std::equal(std::begin(left), std::end(left), std::begin(right));
}

template <std::size_t N>
void copyBytes(const uint8_t (&source)[N], uint8_t (&target)[N]) {
    std::copy(std::begin(source), std::end(source), std::begin(target));
}

uint64_t doubleBits(double value) {
    static_assert(sizeof(double) == sizeof(uint64_t));
    uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

template <std::size_t N>
bool equalDoubleBits(const double (&left)[N], const double (&right)[N]) {
    for (std::size_t index = 0; index < N; ++index) {
        if (doubleBits(left[index]) != doubleBits(right[index])) return false;
    }
    return true;
}

bool equalDoubleBits(const std::vector<double>& left, const std::vector<double>& right) {
    if (left.size() != right.size()) return false;
    for (std::size_t index = 0; index < left.size(); ++index) {
        if (doubleBits(left[index]) != doubleBits(right[index])) return false;
    }
    return true;
}

std::array<uint64_t, 7> frozenOdomPoseBits(const Request& request) {
    std::array<uint64_t, 7> bits{};
    for (std::size_t index = 0; index < 3; ++index) {
        bits[index] = doubleBits(request.frozen_odom_translation_m[index]);
    }
    for (std::size_t index = 0; index < 4; ++index) {
        bits[index + 3] = doubleBits(request.frozen_odom_rotation_xyzw[index]);
    }
    return bits;
}

bool validIdentityString(const std::string& value) {
    if (value.empty() || value.size() > kMaxIdentityBytes ||
        value.find('\0') != std::string::npos) {
        return false;
    }
    const auto whitespace = [](unsigned char byte) { return std::isspace(byte) != 0; };
    return !whitespace(static_cast<unsigned char>(value.front())) &&
           !whitespace(static_cast<unsigned char>(value.back()));
}

bool parsePositiveInt64(const std::string& text, int64_t& value) {
    if (text.empty()) return false;
    const char* begin = text.data();
    const char* end = text.data() + text.size();
    const auto parsed = std::from_chars(begin, end, value);
    return parsed.ec == std::errc{} && parsed.ptr == end && value > 0;
}

bool parseNonnegativeDouble(const std::string& text, double& value) {
    if (text.empty()) return false;
    errno = 0;
    char* end = nullptr;
    value = std::strtod(text.c_str(), &end);
    return errno == 0 && end == text.c_str() + text.size() && std::isfinite(value) &&
           value >= 0.0;
}

bool parsePositiveDouble(const std::string& text, double& value) {
    return parseNonnegativeDouble(text, value) && value > 0.0;
}

bool parseNonnegativeInt(const std::string& text, int& value) {
    if (text.empty()) return false;
    int64_t parsed = 0;
    const char* begin = text.data();
    const char* end = text.data() + text.size();
    const auto converted = std::from_chars(begin, end, parsed);
    if (converted.ec != std::errc{} || converted.ptr != end || parsed < 0 ||
        parsed > std::numeric_limits<int>::max()) {
        return false;
    }
    value = static_cast<int>(parsed);
    return true;
}

std::string expectedTypedChannel(uint64_t runtime_generation, uint64_t backend_generation,
                                 const std::string& leaf, const std::string& type) {
    // 与 Rust 保持相同的定长无损编码；取消与状态同类型，需要独立后缀。
    std::ostringstream channel;
    channel << "/p" << std::hex << std::setfill('0') << std::setw(16)
            << runtime_generation << std::setw(16) << backend_generation;
    if (leaf == "cancel") channel << "/c";
    channel << "#" << type;
    return channel.str();
}

int64_t timestampNowNs() {
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    return std::max<int64_t>(0, nanoseconds);
}

bool finiteQuaternion(const double (&rotation)[4]) {
    double norm_squared = 0.0;
    for (double value : rotation) {
        if (!std::isfinite(value)) return false;
        norm_squared += value * value;
    }
    return std::isfinite(norm_squared) &&
           std::abs(norm_squared - 1.0) <= kQuaternionNormTolerance;
}

bool finiteTranslation(const double (&translation)[3]) {
    for (double value : translation) {
        if (!std::isfinite(value) || std::abs(value) > kMaxTranslationAbsM) return false;
    }
    return true;
}

class RequestWireCursor {
public:
    RequestWireCursor(const void* data, std::size_t size)
        : data_(static_cast<const uint8_t*>(data)), size_(size) {}

    std::optional<int32_t> readI32() {
        const auto value = readUnsigned<4>();
        if (!value) return std::nullopt;
        return static_cast<int32_t>(static_cast<uint32_t>(*value));
    }

    std::optional<int8_t> readI8() {
        const auto value = readUnsigned<1>();
        if (!value) return std::nullopt;
        return static_cast<int8_t>(static_cast<uint8_t>(*value));
    }

    std::optional<int64_t> readI64() {
        const auto value = readUnsigned<8>();
        if (!value) return std::nullopt;
        return static_cast<int64_t>(*value);
    }

    bool skip(std::size_t count) {
        if (count > size_ - position_) return false;
        position_ += count;
        return true;
    }

    bool skipBoundedString() {
        const auto encoded_length = readI32();
        if (!encoded_length || *encoded_length <= 0 ||
            *encoded_length > static_cast<int32_t>(kMaxIdentityBytes + 1) ||
            static_cast<std::size_t>(*encoded_length) > size_ - position_ ||
            data_[position_ + static_cast<std::size_t>(*encoded_length) - 1] != 0 ||
            std::find(data_ + position_,
                      data_ + position_ + static_cast<std::size_t>(*encoded_length) - 1,
                      uint8_t{0}) !=
                data_ + position_ + static_cast<std::size_t>(*encoded_length) - 1) {
            return false;
        }
        return skip(static_cast<std::size_t>(*encoded_length));
    }

    bool finished() const { return position_ == size_; }

private:
    template <std::size_t Width>
    std::optional<uint64_t> readUnsigned() {
        static_assert(Width <= sizeof(uint64_t));
        if (Width > size_ - position_) return std::nullopt;
        uint64_t value = 0;
        for (std::size_t index = 0; index < Width; ++index) {
            value = (value << 8U) | data_[position_++];
        }
        return value;
    }

    const uint8_t* data_;
    std::size_t size_;
    std::size_t position_{0};
};

bool preflightRequestWire(const void* data, std::size_t size) {
    RequestWireCursor cursor(data, size);
    const auto fingerprint = cursor.readI64();
    const auto schema_version = cursor.readI32();
    const auto backend = cursor.readI32();
    if (!fingerprint || *fingerprint != Request::getHash() || !schema_version || !backend ||
        !cursor.skip(3 * sizeof(int64_t)) || !cursor.skipBoundedString() ||
        !cursor.skip(sizeof(int64_t)) || !cursor.skipBoundedString() ||
        !cursor.skip(2 * sizeof(int64_t) + 16 + 4 * sizeof(int64_t)) ||
        !cursor.skip(sizeof(int32_t) + 3 * sizeof(int64_t))) {
        return false;
    }
    const auto original_point_count = cursor.readI64();
    const auto point_count = cursor.readI64();
    const auto coordinate_count = cursor.readI32();
    if (!original_point_count || !point_count || !coordinate_count ||
        *original_point_count <= 0 ||
        *original_point_count > Request::MAX_REGISTERED_BODY_POINT_COUNT ||
        *point_count <= 0 || *point_count > *original_point_count || *coordinate_count <= 0 ||
        *coordinate_count > Request::MAX_REGISTERED_BODY_COORDINATE_COUNT ||
        *coordinate_count != *point_count * 3 ||
        !cursor.skip(static_cast<std::size_t>(*coordinate_count) * sizeof(double)) ||
        !cursor.skip(2 * sizeof(int64_t) + 7 * sizeof(double))) {
        return false;
    }
    const auto map_width = cursor.readI64();
    const auto map_height = cursor.readI64();
    if (!map_width || !map_height || *map_width <= 0 || *map_height <= 0 ||
        *map_width > std::numeric_limits<int32_t>::max() ||
        *map_height > std::numeric_limits<int32_t>::max() ||
        *map_width > std::numeric_limits<int64_t>::max() / *map_height ||
        *map_width * *map_height > Request::MAX_COMMITTED_MAP_CELL_COUNT ||
        !cursor.skip(3 * sizeof(double) + sizeof(int64_t)) ||
        !cursor.skipBoundedString() || !cursor.skipBoundedString() ||
        !cursor.skipBoundedString() || !cursor.skipBoundedString() ||
        !cursor.skip(16 + sizeof(int64_t))) {
        return false;
    }
    return cursor.finished();
}

bool preflightStatusWire(const void* data, std::size_t size) {
    RequestWireCursor cursor(data, size);
    const auto fingerprint = cursor.readI64();
    if (!fingerprint || *fingerprint != Status::getHash() ||
        !cursor.skip(2 * sizeof(int32_t) + 4 * sizeof(int64_t))) {
        return false;
    }
    const auto identity_present = cursor.readI8();
    if (!identity_present || *identity_present != 1 ||
        !cursor.skip(sizeof(int64_t)) || !cursor.skipBoundedString() ||
        !cursor.skip(sizeof(int64_t)) || !cursor.skipBoundedString() ||
        !cursor.skip(2 * sizeof(int64_t) + 16 + 4 * sizeof(int64_t)) ||
        !cursor.skip(sizeof(int32_t) + 7 * sizeof(int64_t) + 7 * sizeof(double)) ||
        !cursor.skip(2 * sizeof(int64_t) + 3 * sizeof(double) + sizeof(int64_t)) ||
        !cursor.skipBoundedString() || !cursor.skipBoundedString() ||
        !cursor.skipBoundedString() || !cursor.skipBoundedString() ||
        !cursor.skip(16 + sizeof(int64_t) + 5 * sizeof(int32_t)) ||
        !cursor.skipBoundedString()) {
        return false;
    }
    return cursor.finished();
}

struct RequestValidationError {
    int32_t reason_code{Status::REASON_INVALID_REQUEST};
    std::string reason;
};

std::optional<RequestValidationError> validateRequest(const Request& request,
                                                       const OnlinePgoOptions& options) {
    const auto invalid = [](std::string reason) {
        return std::optional<RequestValidationError>(
            RequestValidationError{Status::REASON_INVALID_REQUEST, std::move(reason)});
    };
    if (request.schema_version != Request::SCHEMA_VERSION_V3 ||
        request.backend != Request::BACKEND_NATIVE_PGO) {
        return invalid("unsupported request schema or backend");
    }
    if (request.runtime_generation != options.runtime_generation ||
        request.backend_generation != options.backend_generation) {
        return RequestValidationError{Status::REASON_PROTOCOL_IDENTITY_MISMATCH,
                                      "owner generation mismatch"};
    }
    // The mapping kind is an opaque provenance label here, not a backend selector.
    // Geometry owns its typed value; this boundary validates and echoes it exactly.
    if (request.request_sequence <= 0 || !validIdentityString(request.mapping_session_id) ||
        request.mapping_session_generation <= 0 ||
        !validIdentityString(request.mapping_backend_kind) ||
        request.mapping_backend_generation <= 0 || request.map_frame_generation <= 0 ||
        allZero(request.mapping_commit_boot_nonce) || request.mapping_commit_sequence <= 0 ||
        request.occupancy_revision <= 0 || request.cloud_revision <= 0) {
        return invalid("incomplete request identity");
    }
    if (request.registered_cloud_backend < 1 || request.registered_cloud_backend > 3 ||
        request.registered_cloud_runtime_generation <= 0 ||
        request.committed_map_source_timestamp_ns < 0 ||
        request.registered_cloud_source_sequence <= 0 ||
        request.registered_cloud_source_timestamp_ns < 0 ||
        request.correlated_odom_source_sequence <= 0 ||
        request.correlated_odom_source_timestamp_ns < 0 || request.source_timestamp_ns < 0) {
        return invalid("invalid source sequence or timestamp");
    }
    if (request.committed_map_source_timestamp_ns != request.source_timestamp_ns ||
        request.registered_cloud_source_timestamp_ns != request.source_timestamp_ns ||
        request.correlated_odom_source_timestamp_ns > request.source_timestamp_ns) {
        return invalid("uncorrelated source timestamps");
    }
    if (request.registered_cloud_point_count <= 0 ||
        request.registered_cloud_point_count > Request::MAX_REGISTERED_BODY_POINT_COUNT ||
        request.registered_body_point_count > request.registered_cloud_point_count ||
        request.registered_body_point_count <= 0 ||
        request.registered_body_point_count > Request::MAX_REGISTERED_BODY_POINT_COUNT ||
        request.registered_body_coordinate_count <= 0 ||
        request.registered_body_coordinate_count > Request::MAX_REGISTERED_BODY_COORDINATE_COUNT ||
        request.registered_body_point_count > std::numeric_limits<int32_t>::max() / 3 ||
        request.registered_body_coordinate_count != request.registered_body_point_count * 3 ||
        request.registered_body_points_xyz.size() !=
            static_cast<std::size_t>(request.registered_body_coordinate_count)) {
        return invalid("registered body cloud dimensions are inconsistent");
    }
    for (double coordinate : request.registered_body_points_xyz) {
        if (!std::isfinite(coordinate) || std::abs(coordinate) > kMaxTranslationAbsM) {
            return invalid("registered body cloud contains invalid coordinate");
        }
    }
    if (!finiteTranslation(request.frozen_odom_translation_m) ||
        !finiteQuaternion(request.frozen_odom_rotation_xyzw) ||
        allZero(request.correction_lease_boot_nonce) ||
        request.correction_lease_generation <= 0) {
        return invalid("frozen odometry or correction lease is invalid");
    }
    if (request.committed_map_width <= 0 || request.committed_map_height <= 0 ||
        request.committed_map_width > std::numeric_limits<int32_t>::max() ||
        request.committed_map_height > std::numeric_limits<int32_t>::max() ||
        request.committed_map_width >
            std::numeric_limits<int64_t>::max() / request.committed_map_height ||
        request.committed_map_width * request.committed_map_height >
            Request::MAX_COMMITTED_MAP_CELL_COUNT ||
        !std::isfinite(request.committed_map_resolution_m) ||
        request.committed_map_resolution_m <= 0.0 ||
        !std::isfinite(request.committed_map_origin_x_m) ||
        !std::isfinite(request.committed_map_origin_y_m)) {
        return invalid("committed map geometry is invalid");
    }
    if (!validIdentityString(request.map_frame_id) ||
        !validIdentityString(request.odom_frame_id) ||
        !validIdentityString(request.body_frame_id) ||
        !validIdentityString(request.points_frame_id) ||
        request.map_frame_id == request.odom_frame_id ||
        request.map_frame_id == request.body_frame_id ||
        request.odom_frame_id == request.body_frame_id ||
        request.points_frame_id != request.body_frame_id) {
        return invalid("request frame contract is invalid");
    }
    return std::nullopt;
}

}  // namespace

bool parseOnlinePgoOptions(int argc, char** argv, OnlinePgoOptions& options,
                           std::string& error) {
    std::unordered_map<std::string, std::string> values;
    const std::unordered_set<std::string> allowed = {
        "--mode",          "--lcm-url",          "--runtime-generation",
        "--backend-generation", "--request-channel", "--cancel-channel", "--key_pose_delta_deg",
        "--key_pose_delta_trans", "--loop_search_radius", "--loop_time_thresh",
        "--loop_score_thresh", "--loop_submap_half_range", "--submap_resolution",
        "--min_loop_detect_duration", "--debug",
    };
    for (int index = 1; index < argc; ++index) {
        const std::string option = argv[index];
        if (allowed.find(option) == allowed.end()) {
            error = "unknown online option: " + option;
            return false;
        }
        if (!values.emplace(option, std::string{}).second) {
            error = "duplicate online option: " + option;
            return false;
        }
        if (index + 1 >= argc) {
            error = "online option requires a value: " + option;
            return false;
        }
        const std::string value = argv[++index];
        if (value.empty() || value.rfind("--", 0) == 0) {
            error = "online option requires a non-option value: " + option;
            return false;
        }
        values[option] = value;
    }
    const auto required = [&](const std::string& option, std::string& target) {
        const auto found = values.find(option);
        if (found == values.end()) {
            error = "missing required online option: " + option;
            return false;
        }
        target = found->second;
        return true;
    };
    std::string mode;
    std::string runtime_generation;
    std::string backend_generation;
    if (!required("--mode", mode) || mode != "online" ||
        !required("--lcm-url", options.lcm_url) ||
        !required("--runtime-generation", runtime_generation) ||
        !required("--backend-generation", backend_generation) ||
        !required("--request-channel", options.request_channel) ||
        !required("--cancel-channel", options.cancel_channel)) {
        if (error.empty()) error = "--mode must be online";
        return false;
    }
    if (!validIdentityString(options.lcm_url) ||
        !parsePositiveInt64(runtime_generation, options.runtime_generation) ||
        !parsePositiveInt64(backend_generation, options.backend_generation)) {
        error = "invalid online LCM URL or generation";
        return false;
    }
    const auto expect_channel = [&](const std::string& actual, const std::string& leaf,
                                    const std::string& type) {
        return actual == expectedTypedChannel(options.runtime_generation,
                                              options.backend_generation, leaf, type);
    };
    if (!expect_channel(options.request_channel, "request", "nuwax_msgs.NativePgoRequest") ||
        !expect_channel(options.cancel_channel, "cancel", "nuwax_msgs.NativePgoStatus")) {
        error = "online channels do not match the runtime/backend generation-private contract";
        return false;
    }
    const auto optional_double = [&](const std::string& option, double& target, bool positive) {
        const auto found = values.find(option);
        if (found == values.end()) return true;
        return positive ? parsePositiveDouble(found->second, target)
                        : parseNonnegativeDouble(found->second, target);
    };
    if (!optional_double("--key_pose_delta_deg", options.graph.key_pose_delta_deg, false) ||
        !optional_double("--key_pose_delta_trans", options.graph.key_pose_delta_trans, false) ||
        !optional_double("--loop_search_radius", options.loop_search_radius_m, true) ||
        !optional_double("--loop_time_thresh", options.loop_time_threshold_s, false) ||
        !optional_double("--loop_score_thresh", options.loop_score_threshold, true) ||
        !optional_double("--submap_resolution", options.submap_resolution_m, true) ||
        !optional_double("--min_loop_detect_duration", options.min_loop_detect_duration_s,
                         false)) {
        error = "invalid online floating-point algorithm option";
        return false;
    }
    const auto half_range = values.find("--loop_submap_half_range");
    if (half_range != values.end() &&
        !parseNonnegativeInt(half_range->second, options.loop_submap_half_range)) {
        error = "invalid --loop_submap_half_range";
        return false;
    }
    const auto debug = values.find("--debug");
    if (debug != values.end() && debug->second != "0" && debug->second != "1" &&
        debug->second != "false" && debug->second != "true") {
        error = "invalid --debug value";
        return false;
    }
    if (options.loop_submap_half_range > 100 || options.loop_search_radius_m > 10'000.0 ||
        options.loop_time_threshold_s > 1.0e9 || options.loop_score_threshold > 1.0e6 ||
        options.submap_resolution_m > 1'000.0 ||
        options.min_loop_detect_duration_s > 1.0e9 ||
        options.graph.optimizer_iterations != Result::MAX_OPTIMIZATION_ITERATIONS) {
        error = "online algorithm option exceeds resource bounds";
        return false;
    }
    return true;
}

namespace {

template <typename Receipt>
bool sameRequestReceipt(const Receipt& receipt, const Request& request) {
    return receipt.schema_version == request.schema_version &&
           receipt.backend == request.backend &&
           receipt.runtime_generation == request.runtime_generation &&
           receipt.backend_generation == request.backend_generation &&
           receipt.request_sequence == request.request_sequence &&
           receipt.mapping_session_id == request.mapping_session_id &&
           receipt.mapping_session_generation == request.mapping_session_generation &&
           receipt.mapping_backend_kind == request.mapping_backend_kind &&
           receipt.mapping_backend_generation == request.mapping_backend_generation &&
           receipt.map_frame_generation == request.map_frame_generation &&
           equalBytes(receipt.mapping_commit_boot_nonce, request.mapping_commit_boot_nonce) &&
           receipt.mapping_commit_sequence == request.mapping_commit_sequence &&
           receipt.occupancy_revision == request.occupancy_revision &&
           receipt.cloud_revision == request.cloud_revision &&
           receipt.committed_map_source_timestamp_ns ==
               request.committed_map_source_timestamp_ns &&
           receipt.registered_cloud_backend == request.registered_cloud_backend &&
           receipt.registered_cloud_runtime_generation ==
               request.registered_cloud_runtime_generation &&
           receipt.registered_cloud_source_sequence == request.registered_cloud_source_sequence &&
           receipt.registered_cloud_source_timestamp_ns ==
               request.registered_cloud_source_timestamp_ns &&
           receipt.registered_cloud_point_count == request.registered_cloud_point_count &&
           receipt.registered_body_point_count == request.registered_body_point_count &&
           receipt.correlated_odom_source_sequence == request.correlated_odom_source_sequence &&
           receipt.correlated_odom_source_timestamp_ns ==
               request.correlated_odom_source_timestamp_ns &&
           equalDoubleBits(receipt.frozen_odom_translation_m, request.frozen_odom_translation_m) &&
           equalDoubleBits(receipt.frozen_odom_rotation_xyzw, request.frozen_odom_rotation_xyzw) &&
           receipt.committed_map_width == request.committed_map_width &&
           receipt.committed_map_height == request.committed_map_height &&
           doubleBits(receipt.committed_map_resolution_m) ==
               doubleBits(request.committed_map_resolution_m) &&
           doubleBits(receipt.committed_map_origin_x_m) ==
               doubleBits(request.committed_map_origin_x_m) &&
           doubleBits(receipt.committed_map_origin_y_m) ==
               doubleBits(request.committed_map_origin_y_m) &&
           receipt.source_timestamp_ns == request.source_timestamp_ns &&
           receipt.map_frame_id == request.map_frame_id &&
           receipt.odom_frame_id == request.odom_frame_id &&
           receipt.body_frame_id == request.body_frame_id &&
           receipt.points_frame_id == request.points_frame_id &&
           equalBytes(receipt.correction_lease_boot_nonce, request.correction_lease_boot_nonce) &&
           receipt.correction_lease_generation == request.correction_lease_generation;
}

template <typename Target>
void copyRequestIdentity(const Request& request, Target& target) {
    target.runtime_generation = request.runtime_generation;
    target.backend_generation = request.backend_generation;
    target.request_sequence = request.request_sequence;
    target.mapping_session_id = request.mapping_session_id;
    target.mapping_session_generation = request.mapping_session_generation;
    target.mapping_backend_kind = request.mapping_backend_kind;
    target.mapping_backend_generation = request.mapping_backend_generation;
    target.map_frame_generation = request.map_frame_generation;
    copyBytes(request.mapping_commit_boot_nonce, target.mapping_commit_boot_nonce);
    target.mapping_commit_sequence = request.mapping_commit_sequence;
    target.occupancy_revision = request.occupancy_revision;
    target.cloud_revision = request.cloud_revision;
    target.committed_map_source_timestamp_ns = request.committed_map_source_timestamp_ns;
    target.registered_cloud_backend = request.registered_cloud_backend;
    target.registered_cloud_runtime_generation = request.registered_cloud_runtime_generation;
    target.registered_cloud_source_sequence = request.registered_cloud_source_sequence;
    target.registered_cloud_source_timestamp_ns = request.registered_cloud_source_timestamp_ns;
    target.registered_cloud_point_count = request.registered_cloud_point_count;
    target.registered_body_point_count = request.registered_body_point_count;
    target.correlated_odom_source_sequence = request.correlated_odom_source_sequence;
    target.correlated_odom_source_timestamp_ns = request.correlated_odom_source_timestamp_ns;
    std::copy(std::begin(request.frozen_odom_translation_m),
              std::end(request.frozen_odom_translation_m),
              std::begin(target.frozen_odom_translation_m));
    std::copy(std::begin(request.frozen_odom_rotation_xyzw),
              std::end(request.frozen_odom_rotation_xyzw),
              std::begin(target.frozen_odom_rotation_xyzw));
    target.committed_map_width = request.committed_map_width;
    target.committed_map_height = request.committed_map_height;
    target.committed_map_resolution_m = request.committed_map_resolution_m;
    target.committed_map_origin_x_m = request.committed_map_origin_x_m;
    target.committed_map_origin_y_m = request.committed_map_origin_y_m;
    target.source_timestamp_ns = request.source_timestamp_ns;
    target.map_frame_id = request.map_frame_id;
    target.odom_frame_id = request.odom_frame_id;
    target.body_frame_id = request.body_frame_id;
    target.points_frame_id = request.points_frame_id;
    copyBytes(request.correction_lease_boot_nonce, target.correction_lease_boot_nonce);
    target.correction_lease_generation = request.correction_lease_generation;
}

Result resultBase(const Request& request) {
    Result result{};
    result.schema_version = Result::SCHEMA_VERSION_V3;
    result.backend = Result::BACKEND_NATIVE_PGO;
    copyRequestIdentity(request, result);
    result.result_timestamp_ns = timestampNowNs();
    return result;
}

Result noCandidateResult(const Request& request) {
    Result result = resultBase(request);
    result.result_disposition = Result::DISPOSITION_NO_CANDIDATE;
    result.rejection_reason_code = Result::REJECTION_NONE;
    return result;
}

Result rejectedResult(const Request& request, int32_t rejection_code,
                      const std::string& reason) {
    Result result = resultBase(request);
    result.result_disposition = Result::DISPOSITION_REJECTED;
    result.rejection_reason_code = rejection_code;
    result.rejection_reason = reason.substr(0, kMaxIdentityBytes);
    return result;
}

bool graphShapeWithinLimits(const SimplePGO& graph, bool correction_required) {
    const std::size_t nodes = graph.keyPosesSe3().size();
    const std::size_t edges = graph.constraintCountSe3();
    const std::size_t loop_edges = graph.loopConstraintCountSe3();
    if (nodes > static_cast<std::size_t>(Result::MAX_GRAPH_NODES) ||
        edges > static_cast<std::size_t>(Result::MAX_GRAPH_EDGES) ||
        loop_edges > static_cast<std::size_t>(Result::MAX_GRAPH_LOOP_EDGES)) {
        return false;
    }
    if (nodes == 0) return !correction_required && edges == 0 && loop_edges == 0;
    const std::size_t maximum_loops_for_nodes = nodes >= 2 ? nodes - 2 : 0;
    if (loop_edges > maximum_loops_for_nodes || edges != (nodes - 1) + loop_edges) {
        return false;
    }
    return !correction_required || (nodes >= 3 && loop_edges >= 1 && edges >= nodes);
}

bool correctionProofWithinLimits(const Result& result) {
    if (result.trajectory_count!=result.optimized_graph_node_count || result.trajectory_count<3
        || result.trajectory_timestamp_ns.size()!=static_cast<std::size_t>(result.trajectory_count)
        || result.trajectory_translation_m.size()!=static_cast<std::size_t>(result.trajectory_count)
        || result.trajectory_rotation_xyzw.size()!=static_cast<std::size_t>(result.trajectory_count)) return false;
    int64_t previous=-1;
    for (int32_t i=0;i<result.trajectory_count;++i) {
        const auto stamp=result.trajectory_timestamp_ns[i];
        if (stamp<=previous || stamp>result.source_timestamp_ns
            || result.trajectory_translation_m[i].size()!=3
            || result.trajectory_rotation_xyzw[i].size()!=4) return false;
        previous=stamp;
        double norm=0;
        for (double value:result.trajectory_translation_m[i]) if (!std::isfinite(value)) return false;
        for (double value:result.trajectory_rotation_xyzw[i]) { if (!std::isfinite(value)) return false; norm+=value*value; }
        if (std::abs(norm-1.0)>1e-6) return false;
    }
    if (previous!=result.source_timestamp_ns) return false;
    if (result.result_disposition != Result::DISPOSITION_CORRECTION ||
        result.transform_semantics != Result::TRANSFORM_ABSOLUTE_LEFT_CORRECTION_SE3 ||
        result.optimized_graph_node_count < 3 ||
        result.optimized_graph_node_count > Result::MAX_GRAPH_NODES ||
        result.optimized_graph_edge_count < result.optimized_graph_node_count ||
        result.optimized_graph_edge_count > Result::MAX_GRAPH_EDGES ||
        result.optimized_graph_loop_edge_count < 1 ||
        result.optimized_graph_loop_edge_count > Result::MAX_GRAPH_LOOP_EDGES ||
        result.optimized_graph_loop_edge_count > result.optimized_graph_node_count - 2 ||
        result.optimized_graph_edge_count !=
            (result.optimized_graph_node_count - 1) +
                result.optimized_graph_loop_edge_count ||
        result.loop_source_node_id < 0 || result.loop_target_node_id < 0 ||
        result.loop_source_node_id == result.loop_target_node_id ||
        result.loop_source_node_id >= result.optimized_graph_node_count ||
        result.loop_target_node_id >= result.optimized_graph_node_count ||
        result.loop_inlier_count < 1 ||
        result.loop_inlier_count > Result::MAX_LOOP_INLIERS ||
        result.optimization_iterations < 1 ||
        result.optimization_iterations > Result::MAX_OPTIMIZATION_ITERATIONS ||
        result.optimization_converged != 1 || !std::isfinite(result.fitness_score) ||
        result.fitness_score < 0.0 || !std::isfinite(result.inlier_rmse_m) ||
        result.inlier_rmse_m < 0.0 || !std::isfinite(result.optimization_initial_cost) ||
        result.optimization_initial_cost < 0.0 ||
        !std::isfinite(result.optimization_final_cost) ||
        result.optimization_final_cost < 0.0 ||
        result.optimization_final_cost > result.optimization_initial_cost ||
        !finiteTranslation(result.translation_m) ||
        !finiteQuaternion(result.rotation_xyzw) ||
        result.rejection_reason_code != Result::REJECTION_NONE ||
        !result.rejection_reason.empty()) {
        return false;
    }
    return true;
}

bool correctionResultIsValid(const Request& request, const Result& result) {
    return sameRequestReceipt(result, request) && correctionProofWithinLimits(result);
}

std::optional<Result> correctionResult(const Request& request, const RigidPose& correction,
                                       double fitness_score, double inlier_rmse_m,
                                       int64_t source_node, int64_t target_node,
                                       int64_t inlier_count, const SimplePGO& graph,
                                       const Se3OptimizationSummary& optimization) {
    Result result = resultBase(request);
    result.result_disposition = Result::DISPOSITION_CORRECTION;
    result.transform_semantics = Result::TRANSFORM_ABSOLUTE_LEFT_CORRECTION_SE3;
    result.translation_m[0] = correction.t.x;
    result.translation_m[1] = correction.t.y;
    result.translation_m[2] = correction.t.z;
    result.rotation_xyzw[0] = correction.q.x;
    result.rotation_xyzw[1] = correction.q.y;
    result.rotation_xyzw[2] = correction.q.z;
    result.rotation_xyzw[3] = correction.q.w;
    result.fitness_score = fitness_score;
    result.inlier_rmse_m = inlier_rmse_m;
    result.loop_source_node_id = source_node;
    result.loop_target_node_id = target_node;
    result.loop_inlier_count = inlier_count;
    result.optimized_graph_node_count = static_cast<int64_t>(graph.keyPosesSe3().size());
    result.trajectory_count=static_cast<int32_t>(graph.keyPosesSe3().size());
    for (const auto& node:graph.keyPosesSe3()) {
        result.trajectory_timestamp_ns.push_back(static_cast<int64_t>(node.local.sec)*1'000'000'000+node.local.nsec);
        result.trajectory_translation_m.push_back({node.global.t.x,node.global.t.y,node.global.t.z});
        result.trajectory_rotation_xyzw.push_back({node.global.q.x,node.global.q.y,node.global.q.z,node.global.q.w});
    }
    result.optimized_graph_edge_count = static_cast<int64_t>(graph.constraintCountSe3());
    result.optimized_graph_loop_edge_count =
        static_cast<int64_t>(graph.loopConstraintCountSe3());
    result.optimization_iterations = optimization.iterations;
    result.optimization_converged = optimization.converged ? 1 : 0;
    result.optimization_initial_cost = optimization.cost_before;
    result.optimization_final_cost = optimization.cost_after;
    result.rejection_reason_code = Result::REJECTION_NONE;
    if (!correctionResultIsValid(request, result)) return std::nullopt;
    return result;
}

Status ownerStatus(const OnlinePgoOptions& options, int64_t status_sequence,
                   int32_t event_kind, int32_t health_state, int32_t terminal_state,
                   int32_t reason_code, const std::string& reason) {
    Status status{};
    status.schema_version = Status::SCHEMA_VERSION_V3;
    status.backend = Status::BACKEND_NATIVE_PGO;
    status.runtime_generation = options.runtime_generation;
    status.backend_generation = options.backend_generation;
    status.status_sequence = status_sequence;
    status.status_timestamp_ns = timestampNowNs();
    status.event_kind = event_kind;
    status.health_state = health_state;
    status.terminal_state = terminal_state;
    status.reason_code = reason_code;
    status.reason = reason.substr(0, kMaxIdentityBytes);
    return status;
}

Status requestStatus(const Request& request, int64_t status_sequence, int32_t event_kind,
                     int32_t health_state, int32_t terminal_state, int32_t cancel_state,
                     int32_t reason_code, const std::string& reason) {
    Status status{};
    status.schema_version = Status::SCHEMA_VERSION_V3;
    status.backend = Status::BACKEND_NATIVE_PGO;
    status.runtime_generation = request.runtime_generation;
    status.backend_generation = request.backend_generation;
    status.status_sequence = status_sequence;
    status.status_timestamp_ns = timestampNowNs();
    status.identity_present = 1;
    copyRequestIdentity(request, status);
    status.event_kind = event_kind;
    status.health_state = health_state;
    status.terminal_state = terminal_state;
    status.cancel_state = cancel_state;
    status.reason_code = reason_code;
    status.reason = reason.substr(0, kMaxIdentityBytes);
    return status;
}

bool sameRequestIdentity(const Status& status, const Request& request) {
    return status.identity_present == 1 && sameRequestReceipt(status, request);
}

bool sameRequestIdentity(const Request& left, const Request& right) {
    // The receipt alone cannot detect a mutation of the current request's selected XYZ.
    // The one retained immutable request keeps these exact bytes through its terminal.
    return sameRequestReceipt(left, right) &&
           left.registered_body_coordinate_count == right.registered_body_coordinate_count &&
           equalDoubleBits(left.registered_body_points_xyz, right.registered_body_points_xyz);
}

bool validateCancelMessage(const Status& status, const OnlinePgoOptions& options) {
    if (status.schema_version != Status::SCHEMA_VERSION_V3 ||
        status.backend != Status::BACKEND_NATIVE_PGO ||
        status.runtime_generation != options.runtime_generation ||
        status.backend_generation != options.backend_generation || status.status_sequence <= 0 ||
        status.status_timestamp_ns < 0 || status.identity_present != 1 ||
        status.event_kind != Status::EVENT_CANCEL_REQUESTED ||
        status.health_state != Status::HEALTH_UNKNOWN ||
        status.terminal_state != Status::TERMINAL_NONE ||
        status.cancel_state != Status::CANCEL_REQUESTED ||
        status.reason_code != Status::REASON_CANCEL_REQUESTED ||
        !validIdentityString(status.mapping_session_id) ||
        !validIdentityString(status.mapping_backend_kind) ||
        !validIdentityString(status.map_frame_id) ||
        !validIdentityString(status.odom_frame_id) ||
        !validIdentityString(status.body_frame_id) ||
        !validIdentityString(status.points_frame_id) ||
        status.reason != "cancel_requested") {
        return false;
    }
    return true;
}

}  // namespace

namespace {

Eigen::Isometry3d requestOdomPose(const Request& request) {
    Eigen::Quaterniond rotation(request.frozen_odom_rotation_xyzw[3],
                                request.frozen_odom_rotation_xyzw[0],
                                request.frozen_odom_rotation_xyzw[1],
                                request.frozen_odom_rotation_xyzw[2]);
    rotation.normalize();
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = rotation.toRotationMatrix();
    pose.translation() = Eigen::Vector3d(request.frozen_odom_translation_m[0],
                                         request.frozen_odom_translation_m[1],
                                         request.frozen_odom_translation_m[2]);
    return pose;
}

RigidPose rigidPoseFromIsometry(const Eigen::Isometry3d& pose) {
    Eigen::Quaterniond rotation(pose.linear());
    rotation.normalize();
    return {{pose.translation().x(), pose.translation().y(), pose.translation().z()},
            {rotation.x(), rotation.y(), rotation.z(), rotation.w()}};
}

Eigen::Isometry3d isometryFromRigidPose(const RigidPose& pose) {
    Eigen::Quaterniond rotation(pose.q.w, pose.q.x, pose.q.y, pose.q.z);
    rotation.normalize();
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.linear() = rotation.toRotationMatrix();
    result.translation() = Eigen::Vector3d(pose.t.x, pose.t.y, pose.t.z);
    return result;
}

PointCloud::Ptr deterministicPointCap(const PointCloud::ConstPtr& input, std::size_t limit) {
    PointCloud::Ptr output(new PointCloud);
    if (input->size() <= limit) {
        *output = *input;
        return output;
    }
    output->reserve(limit);
    for (std::size_t index = 0; index < limit; ++index) {
        const std::size_t source = index * input->size() / limit;
        output->push_back((*input)[source]);
    }
    output->width = static_cast<uint32_t>(output->size());
    output->height = 1;
    output->is_dense = true;
    return output;
}

PointCloud::Ptr voxelizedCloud(const PointCloud::ConstPtr& input, double resolution_m,
                               std::size_t limit) {
    PointCloud::Ptr filtered(new PointCloud);
    pcl::VoxelGrid<Point> voxel;
    const float leaf = static_cast<float>(resolution_m);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.setInputCloud(input);
    voxel.filter(*filtered);
    return deterministicPointCap(filtered, limit);
}

PointCloud::Ptr requestBodyCloud(const Request& request, double resolution_m) {
    PointCloud::Ptr cloud(new PointCloud);
    cloud->reserve(static_cast<std::size_t>(request.registered_body_point_count));
    for (std::size_t point_index = 0;
         point_index < static_cast<std::size_t>(request.registered_body_point_count);
         ++point_index) {
        const std::size_t coordinate = point_index * 3;
        cloud->emplace_back(static_cast<float>(request.registered_body_points_xyz[coordinate]),
                            static_cast<float>(request.registered_body_points_xyz[coordinate + 1]),
                            static_cast<float>(request.registered_body_points_xyz[coordinate + 2]));
    }
    cloud->width = static_cast<uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return voxelizedCloud(cloud, resolution_m, kMaxIcpCloudPoints);
}

struct StoredKeyframe {
    PointCloud::Ptr body_cloud;
    int64_t source_timestamp_ns{0};
};

struct GraphState {
    explicit GraphState(const Config& config) : graph(config) {}

    SimplePGO graph;
    std::vector<StoredKeyframe> keyframes;
    std::vector<std::pair<std::size_t, std::size_t>> loop_pairs;
    std::optional<int64_t> last_loop_timestamp_ns;
    bool initialized{false};
    std::string mapping_session_id;
    int64_t mapping_session_generation{0};
    int64_t map_frame_generation{0};
    std::array<uint8_t, 16> mapping_commit_boot_nonce{};
    int64_t last_mapping_commit_sequence{0};
    int64_t last_occupancy_revision{0};
    int64_t last_cloud_revision{0};
    int64_t last_registered_cloud_sequence{0};
    int64_t last_source_timestamp_ns{-1};
    std::string map_frame_id;
    std::string odom_frame_id;
    std::string body_frame_id;
    std::array<uint8_t, 16> correction_lease_boot_nonce{};
    int64_t correction_lease_generation{0};
};

struct RetainedOdomFence {
    bool initialized{false};
    std::string mapping_session_id;
    int64_t mapping_session_generation{0};
    int64_t map_frame_generation{0};
    std::array<uint8_t, 16> mapping_commit_boot_nonce{};
    std::string map_frame_id;
    std::string odom_frame_id;
    std::string body_frame_id;
    std::array<uint8_t, 16> correction_lease_boot_nonce{};
    int64_t correction_lease_generation{0};
    int32_t source_backend{0};
    int64_t source_runtime_generation{0};
    int64_t source_sequence{0};
    int64_t source_timestamp_ns{0};
    std::array<uint64_t, 7> pose_bits{};
};

template <std::size_t N>
bool arrayEquals(const std::array<uint8_t, N>& left, const uint8_t (&right)[N]) {
    return std::equal(left.begin(), left.end(), std::begin(right));
}

template <std::size_t N>
void copyArray(const uint8_t (&source)[N], std::array<uint8_t, N>& target) {
    std::copy(std::begin(source), std::end(source), target.begin());
}

std::optional<std::string> validateAndAdvanceRetainedOdomFence(
    RetainedOdomFence& fence, const Request& request) {
    const bool first_session = !fence.initialized;
    const bool newer_session = fence.initialized &&
                               request.mapping_session_generation >
                                   fence.mapping_session_generation;
    if (fence.initialized &&
        request.mapping_session_generation < fence.mapping_session_generation) {
        return "mapping session generation regressed";
    }
    if (!first_session && !newer_session &&
        (request.mapping_session_id != fence.mapping_session_id ||
         request.mapping_session_generation != fence.mapping_session_generation ||
         request.map_frame_generation != fence.map_frame_generation ||
         !arrayEquals(fence.mapping_commit_boot_nonce,
                      request.mapping_commit_boot_nonce) ||
         request.map_frame_id != fence.map_frame_id ||
         request.odom_frame_id != fence.odom_frame_id ||
         request.body_frame_id != fence.body_frame_id ||
         !arrayEquals(fence.correction_lease_boot_nonce,
                      request.correction_lease_boot_nonce) ||
         request.correction_lease_generation != fence.correction_lease_generation)) {
        return "same-generation session, frame, commit, or lease identity changed";
    }
    // Source sequence numbers belong to the admitted LIO domain. A domain restart
    // does not authorize changing coordinate frames; the existing boundary above
    // still applies, and GraphState retains its session/frame transition policy.
    const bool same_source_domain =
        fence.source_backend == request.registered_cloud_backend &&
        fence.source_runtime_generation == request.registered_cloud_runtime_generation;
    if (!first_session && !newer_session && same_source_domain) {
        if (request.correlated_odom_source_sequence < fence.source_sequence ||
            request.correlated_odom_source_timestamp_ns < fence.source_timestamp_ns) {
            return "frozen odom sequence or timestamp regressed";
        }
        if (request.correlated_odom_source_sequence == fence.source_sequence &&
            (request.correlated_odom_source_timestamp_ns != fence.source_timestamp_ns ||
             fence.pose_bits != frozenOdomPoseBits(request))) {
            return "same frozen odom sequence changed timestamp or exact pose";
        }
    }
    if (first_session || newer_session) {
        fence.initialized = true;
        fence.mapping_session_id = request.mapping_session_id;
        fence.mapping_session_generation = request.mapping_session_generation;
        fence.map_frame_generation = request.map_frame_generation;
        copyArray(request.mapping_commit_boot_nonce, fence.mapping_commit_boot_nonce);
        fence.map_frame_id = request.map_frame_id;
        fence.odom_frame_id = request.odom_frame_id;
        fence.body_frame_id = request.body_frame_id;
        copyArray(request.correction_lease_boot_nonce,
                  fence.correction_lease_boot_nonce);
        fence.correction_lease_generation = request.correction_lease_generation;
    }
    fence.source_backend = request.registered_cloud_backend;
    fence.source_runtime_generation = request.registered_cloud_runtime_generation;
    fence.source_sequence = request.correlated_odom_source_sequence;
    fence.source_timestamp_ns = request.correlated_odom_source_timestamp_ns;
    fence.pose_bits = frozenOdomPoseBits(request);
    return std::nullopt;
}

std::optional<std::string> validateSessionBoundary(const GraphState& state,
                                                   const Request& request) {
    const bool first_session = !state.initialized;
    const bool newer_session = state.initialized &&
                               request.mapping_session_generation >
                                   state.mapping_session_generation;
    if (state.initialized &&
        request.mapping_session_generation < state.mapping_session_generation) {
        return "mapping session generation regressed";
    }
    if (!first_session && !newer_session &&
        (request.mapping_session_id != state.mapping_session_id ||
               request.mapping_session_generation != state.mapping_session_generation ||
               request.map_frame_generation != state.map_frame_generation ||
               !arrayEquals(state.mapping_commit_boot_nonce,
                            request.mapping_commit_boot_nonce) ||
               request.map_frame_id != state.map_frame_id ||
               request.odom_frame_id != state.odom_frame_id ||
               request.body_frame_id != state.body_frame_id ||
               !arrayEquals(state.correction_lease_boot_nonce,
                            request.correction_lease_boot_nonce) ||
               request.correction_lease_generation != state.correction_lease_generation)) {
        return "same-generation session, frame, commit, or lease identity changed";
    }

    const int64_t last_mapping_commit_sequence =
        first_session || newer_session ? 0 : state.last_mapping_commit_sequence;
    const int64_t last_occupancy_revision =
        first_session || newer_session ? 0 : state.last_occupancy_revision;
    const int64_t last_cloud_revision =
        first_session || newer_session ? 0 : state.last_cloud_revision;
    const int64_t last_registered_cloud_sequence =
        first_session || newer_session ? 0 : state.last_registered_cloud_sequence;
    const int64_t last_source_timestamp_ns =
        first_session || newer_session ? -1 : state.last_source_timestamp_ns;
    if (request.mapping_commit_sequence <= last_mapping_commit_sequence ||
        request.occupancy_revision <= last_occupancy_revision ||
        request.cloud_revision <= last_cloud_revision ||
        request.registered_cloud_source_sequence <= last_registered_cloud_sequence ||
        request.source_timestamp_ns <= last_source_timestamp_ns) {
        return "request revision, source, or mapping commit did not advance";
    }

    return std::nullopt;
}

std::optional<std::string> advanceSessionBoundary(GraphState& state, const Request& request,
                                                  const Config& graph_config) {
    if (const auto validation = validateSessionBoundary(state, request)) {
        return validation;
    }
    const bool first_session = !state.initialized;
    const bool newer_session = state.initialized &&
                               request.mapping_session_generation >
                                   state.mapping_session_generation;
    if (first_session || newer_session) {
        state = GraphState(graph_config);
        state.initialized = true;
        state.mapping_session_id = request.mapping_session_id;
        state.mapping_session_generation = request.mapping_session_generation;
        state.map_frame_generation = request.map_frame_generation;
        copyArray(request.mapping_commit_boot_nonce, state.mapping_commit_boot_nonce);
        state.map_frame_id = request.map_frame_id;
        state.odom_frame_id = request.odom_frame_id;
        state.body_frame_id = request.body_frame_id;
        copyArray(request.correction_lease_boot_nonce, state.correction_lease_boot_nonce);
        state.correction_lease_generation = request.correction_lease_generation;
    }
    state.last_mapping_commit_sequence = request.mapping_commit_sequence;
    state.last_occupancy_revision = request.occupancy_revision;
    state.last_cloud_revision = request.cloud_revision;
    state.last_registered_cloud_sequence = request.registered_cloud_source_sequence;
    state.last_source_timestamp_ns = request.source_timestamp_ns;
    return std::nullopt;
}

PointCloud::Ptr globalCloudForNode(const GraphState& state, std::size_t index) {
    PointCloud::Ptr transformed(new PointCloud);
    const Eigen::Matrix4f transform =
        isometryFromRigidPose(state.graph.keyPosesSe3()[index].global).matrix().cast<float>();
    pcl::transformPointCloud(*state.keyframes[index].body_cloud, *transformed, transform);
    return transformed;
}

PointCloud::Ptr loopTargetSubmap(const GraphState& state, std::size_t target_index,
                                 std::size_t current_index, int half_range,
                                 double resolution_m) {
    PointCloud::Ptr accumulated(new PointCloud);
    const std::size_t begin = target_index > static_cast<std::size_t>(half_range)
                                  ? target_index - static_cast<std::size_t>(half_range)
                                  : 0;
    const std::size_t end = std::min(current_index - 1,
                                     target_index + static_cast<std::size_t>(half_range));
    for (std::size_t index = begin; index <= end; ++index) {
        const PointCloud::Ptr transformed = globalCloudForNode(state, index);
        *accumulated += *transformed;
        if (accumulated->size() > kMaxSubmapPoints * 2) {
            accumulated = deterministicPointCap(accumulated, kMaxSubmapPoints);
        }
    }
    return voxelizedCloud(accumulated, resolution_m, kMaxSubmapPoints);
}

std::optional<std::size_t> findLoopTarget(const GraphState& state,
                                          const OnlinePgoOptions& options) {
    const std::size_t node_count = state.graph.keyPosesSe3().size();
    if (node_count < 3) return std::nullopt;
    const std::size_t current_index = node_count - 1;
    const auto& current = state.graph.keyPosesSe3()[current_index];
    if (state.last_loop_timestamp_ns &&
        static_cast<double>(state.keyframes.back().source_timestamp_ns -
                            *state.last_loop_timestamp_ns) <
            options.min_loop_detect_duration_s * 1.0e9) {
        return std::nullopt;
    }
    std::optional<std::size_t> selected;
    double selected_distance = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index + 1 < current_index; ++index) {
        const auto& candidate = state.graph.keyPosesSe3()[index];
        if (std::abs(current.local.second - candidate.local.second) <
            options.loop_time_threshold_s) {
            continue;
        }
        if (std::find(state.loop_pairs.begin(), state.loop_pairs.end(),
                      std::pair<std::size_t, std::size_t>{current_index, index}) !=
            state.loop_pairs.end()) {
            continue;
        }
        const double dx = current.global.t.x - candidate.global.t.x;
        const double dy = current.global.t.y - candidate.global.t.y;
        const double dz = current.global.t.z - candidate.global.t.z;
        const double distance_m = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (std::isfinite(distance_m) && distance_m <= options.loop_search_radius_m &&
            distance_m < selected_distance) {
            selected = index;
            selected_distance = distance_m;
        }
    }
    return selected;
}

enum class IcpDisposition { NoCandidate, Correction, Cancelled, Failure };

struct IcpResult {
    IcpDisposition disposition{IcpDisposition::NoCandidate};
    Eigen::Matrix4f source_correction{Eigen::Matrix4f::Identity()};
    double fitness_score{0.0};
    double inlier_rmse_m{0.0};
    int64_t inlier_count{0};
    std::string error;
};

IcpResult fitLoop(const PointCloud::ConstPtr& source, const PointCloud::ConstPtr& target,
                  double correspondence_distance_m, const Eigen::Matrix4f& initial,
                  std::optional<double> score_threshold,
                  const std::shared_ptr<std::atomic<bool>>& cancelled) {
    pcl::IterativeClosestPoint<Point, Point> icp;
    icp.setInputSource(source);
    icp.setInputTarget(target);
    icp.setMaximumIterations(1);
    icp.setMaxCorrespondenceDistance(correspondence_distance_m);
    icp.setTransformationEpsilon(1.0e-7);
    icp.setEuclideanFitnessEpsilon(1.0e-7);
    icp.setRANSACIterations(0);
    Eigen::Matrix4f estimate = initial;
    bool converged = false;
    for (int iteration = 0; iteration < kIcpIterationLimit; ++iteration) {
        if (cancelled->load(std::memory_order_acquire)) {
            IcpResult result;
            result.disposition = IcpDisposition::Cancelled;
            return result;
        }
        PointCloud aligned;
        icp.align(aligned, estimate);
        const Eigen::Matrix4f next = icp.getFinalTransformation();
        if (!next.allFinite()) {
            IcpResult result;
            result.disposition = IcpDisposition::Failure;
            result.error = "ICP produced a non-finite transform";
            return result;
        }
        const Eigen::Matrix4f delta = next * estimate.inverse();
        const double translation_delta = delta.block<3, 1>(0, 3).cast<double>().norm();
        const Eigen::Matrix3d delta_rotation = delta.block<3, 3>(0, 0).cast<double>();
        const Eigen::AngleAxisd angle_axis(delta_rotation);
        estimate = next;
        if (translation_delta <= 1.0e-5 && std::abs(angle_axis.angle()) <= 1.0e-5) {
            converged = true;
            break;
        }
    }
    if (cancelled->load(std::memory_order_acquire)) {
        IcpResult result;
        result.disposition = IcpDisposition::Cancelled;
        return result;
    }
    IcpResult result;
    result.disposition = IcpDisposition::Correction;
    result.source_correction = estimate;
    // 粗配准只提供初值，沿用直接配准的条件筛选两种精配准结果。
    if (score_threshold) {
        const double fitness = icp.getFitnessScore(kIcpStatisticsRangeM);
        if ((!converged && !icp.hasConverged()) || !std::isfinite(fitness) ||
            fitness > *score_threshold) {
            return {};
        }
        result.fitness_score = fitness;
    }
    return result;
}

IcpResult registerLoop(const PointCloud::ConstPtr& source, const PointCloud::ConstPtr& target,
                       double score_threshold,
                       const std::shared_ptr<std::atomic<bool>>& cancelled) {
    if (source->size() > static_cast<std::size_t>(Result::MAX_LOOP_INLIERS) ||
        target->size() > kMaxSubmapPoints) {
        IcpResult result;
        result.disposition = IcpDisposition::Failure;
        result.error = "ICP cloud exceeds the frozen V3 proof limits";
        return result;
    }
    if (source->size() < kMinIcpInliers || target->size() < kMinIcpInliers) {
        return {};
    }
    IcpResult result = fitLoop(source, target, kIcpMaxCorrespondenceDistanceM,
                               Eigen::Matrix4f::Identity(), score_threshold, cancelled);
    if (result.disposition != IcpDisposition::Correction) return result;
    PointCloud::Ptr transformed(new PointCloud);
    pcl::transformPointCloud(*source, *transformed, result.source_correction);
    pcl::KdTreeFLANN<Point> nearest;
    nearest.setInputCloud(target);
    long double squared_error = 0.0;
    int64_t inlier_count = 0;
    std::vector<int> indices(1);
    std::vector<float> distances(1);
    const double max_squared =
        kIcpStatisticsRangeM * kIcpStatisticsRangeM;
    for (const Point& point : *transformed) {
        if (cancelled->load(std::memory_order_acquire)) {
            IcpResult result;
            result.disposition = IcpDisposition::Cancelled;
            return result;
        }
        if (nearest.nearestKSearch(point, 1, indices, distances) == 1 &&
            distances[0] <= max_squared) {
            squared_error += distances[0];
            ++inlier_count;
            if (inlier_count > Result::MAX_LOOP_INLIERS) {
                IcpResult result;
                result.disposition = IcpDisposition::Failure;
                result.error = "ICP inlier proof exceeds the frozen V3 limit";
                return result;
            }
        }
    }
    if (inlier_count < static_cast<int64_t>(kMinIcpInliers)) return {};
    const double rmse = std::sqrt(static_cast<double>(squared_error / inlier_count));
    if (!std::isfinite(rmse)) {
        IcpResult result;
        result.disposition = IcpDisposition::Failure;
        result.error = "ICP inlier proof is non-finite";
        return result;
    }
    result.inlier_rmse_m = rmse;
    result.inlier_count = inlier_count;
    return result;
}

Eigen::Vector3d correctedLoopCenter(const Eigen::Matrix4f& correction,
                                    const Eigen::Vector3d& center) {
    return correction.block<3, 3>(0, 0).cast<double>() * center +
           correction.block<3, 1>(0, 3).cast<double>();
}

bool wideLoopAgrees(const PointCloud::ConstPtr& source, const PointCloud::ConstPtr& target,
                    double score_threshold, const Eigen::Vector3d& center,
                    const IcpResult& registration,
                    const std::shared_ptr<std::atomic<bool>>& cancelled) {
    const auto coarse = fitLoop(source, target, kLoopReviewCoarseDistanceM,
                                Eigen::Matrix4f::Identity(), std::nullopt, cancelled);
    if (coarse.disposition != IcpDisposition::Correction) return false;
    const auto fine = fitLoop(source, target, kIcpMaxCorrespondenceDistanceM,
                              coarse.source_correction, score_threshold, cancelled);
    return fine.disposition == IcpDisposition::Correction &&
           (correctedLoopCenter(fine.source_correction, center) -
            correctedLoopCenter(registration.source_correction, center)).norm() <=
               kLoopReviewWideAgreementM;
}

double truncatedLoopScore(const PointCloud& source, const pcl::KdTreeFLANN<Point>& nearest,
                          const Eigen::Matrix4f& correction, std::size_t stride) {
    constexpr double limit_squared =
        kLoopReviewGridScoreDistanceM * kLoopReviewGridScoreDistanceM;
    std::vector<int> indices(1);
    std::vector<float> distances(1);
    double sum = 0.0;
    for (std::size_t index = 0; index < source.size(); index += stride) {
        const auto& point = source[index];
        const Eigen::Vector3f moved = correction.block<3, 3>(0, 0) * point.getVector3fMap() +
                                      correction.block<3, 1>(0, 3);
        nearest.nearestKSearch(Point(moved.x(), moved.y(), moved.z()), 1, indices, distances);
        sum += std::min(static_cast<double>(distances[0]), limit_squared);
    }
    return sum / ((source.size() + stride - 1) / stride);
}

bool gridLoopAgrees(const PointCloud::ConstPtr& source, const PointCloud::ConstPtr& target,
                    double score_threshold, const Eigen::Vector3d& center,
                    const IcpResult& registration,
                    const std::shared_ptr<std::atomic<bool>>& cancelled) {
    constexpr int radius_steps = static_cast<int>(kLoopReviewGridRadiusM / kLoopReviewGridStepM);
    pcl::KdTreeFLANN<Point> nearest;
    nearest.setInputCloud(target);
    auto best_score = std::numeric_limits<double>::infinity();
    Eigen::Matrix4f seed = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f translation = Eigen::Matrix4f::Identity();
    for (int x = -radius_steps; x <= radius_steps; ++x) {
        for (int y = -radius_steps; y <= radius_steps; ++y) {
            if ((x == 0 && y == 0) || x * x + y * y > radius_steps * radius_steps) continue;
            if (cancelled->load(std::memory_order_acquire)) return false;
            translation(0, 3) = x * kLoopReviewGridStepM;
            translation(1, 3) = y * kLoopReviewGridStepM;
            // 固定隔点取样，格点同分时保留第一个。
            const double score = truncatedLoopScore(*source, nearest, translation, 2);
            if (score < best_score) {
                best_score = score;
                seed = translation;
            }
        }
    }
    const auto alternate = fitLoop(source, target, kIcpMaxCorrespondenceDistanceM,
                                   seed, score_threshold, cancelled);
    const auto original_center = correctedLoopCenter(registration.source_correction, center);
    const auto alternate_center = correctedLoopCenter(alternate.source_correction, center);
    // 只在网格解合格且严格优于原解时，用它的分歧否决原解。
    const bool better_alternate =
        alternate.disposition == IcpDisposition::Correction &&
        (alternate_center - center).norm() <= kLoopReviewGridRadiusM &&
        ((original_center - center).norm() > kLoopReviewGridRadiusM ||
         truncatedLoopScore(*source, nearest, alternate.source_correction, 1) <
             truncatedLoopScore(*source, nearest, registration.source_correction, 1));
    return !better_alternate ||
           (alternate_center - original_center).norm() <= kLoopReviewGridAgreementM;
}

enum class TerminalKind { Succeeded, Rejected, Cancelled };

struct ProcessedRequest {
    ProcessedRequest(Result result_value, TerminalKind terminal_kind_value,
                     int32_t reason_code_value, std::string reason_value)
        : result(std::move(result_value)),
          terminal_kind(terminal_kind_value),
          reason_code(reason_code_value),
          reason(std::move(reason_value)) {}

    Result result;
    TerminalKind terminal_kind{TerminalKind::Succeeded};
    int32_t reason_code{Status::REASON_NONE};
    std::string reason;
    std::optional<GraphState> proposed_state;
    bool consumes_request_sequence{true};
    bool accepted_keyframe{false};
};

ProcessedRequest cancelledRequest(const Request& request) {
    return {rejectedResult(request, Result::REJECTION_CANCELLED, "cancelled"),
            TerminalKind::Cancelled, Status::REASON_CANCELLED, "cancelled"};
}

ProcessedRequest shutdownInterruptedRequest(const Request& request) {
    return {rejectedResult(request, Result::REJECTION_RESOURCE_LIMIT,
                           "shutdown_requested"),
            TerminalKind::Rejected, Status::REASON_INVALID_REQUEST,
            "shutdown_requested"};
}

ProcessedRequest processRequest(const GraphState& state, int64_t last_request_sequence,
                                const Request& request, const OnlinePgoOptions& options,
                                const std::shared_ptr<std::atomic<bool>>& cancelled) {
    if (request.request_sequence <= last_request_sequence) {
        ProcessedRequest rejected{
            rejectedResult(request, Result::REJECTION_INVALID_GRAPH,
                           "request sequence did not advance"),
            TerminalKind::Rejected, Status::REASON_INVALID_REQUEST,
            "request sequence did not advance"};
        rejected.consumes_request_sequence = false;
        return rejected;
    }
    if (cancelled->load()) return cancelledRequest(request);

    if (const auto boundary_error = validateSessionBoundary(state, request)) {
        return {rejectedResult(request, Result::REJECTION_INVALID_GRAPH, *boundary_error),
                TerminalKind::Rejected, Status::REASON_INVALID_REQUEST, *boundary_error};
    }
    if (cancelled->load()) return cancelledRequest(request);
    GraphState trial = state;
    if (const auto boundary_error = advanceSessionBoundary(trial, request, options.graph)) {
        return {rejectedResult(request, Result::REJECTION_INVALID_GRAPH, *boundary_error),
                TerminalKind::Rejected, Status::REASON_INVALID_REQUEST, *boundary_error};
    }
    if (!graphShapeWithinLimits(trial.graph, false)) {
        return {rejectedResult(request, Result::REJECTION_RESOURCE_LIMIT,
                               "pose graph violates the frozen V3 limits"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "pose graph violates the frozen V3 limits"};
    }
    if (trial.graph.keyPosesSe3().size() >= kMaxGraphNodes) {
        return {rejectedResult(request, Result::REJECTION_RESOURCE_LIMIT,
                               "pose graph node limit reached"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "pose graph node limit reached"};
    }
    const int64_t seconds = request.source_timestamp_ns / 1'000'000'000LL;
    const int64_t nanoseconds = request.source_timestamp_ns % 1'000'000'000LL;
    if (seconds > std::numeric_limits<int32_t>::max()) {
        return {rejectedResult(request, Result::REJECTION_INVALID_GRAPH,
                               "source timestamp exceeds pose graph time range"),
                TerminalKind::Rejected, Status::REASON_INVALID_REQUEST,
                "source timestamp exceeds pose graph time range"};
    }
    PoseWithTimeSe3 pose;
    pose.pose = rigidPoseFromIsometry(requestOdomPose(request));
    pose.setTime(static_cast<int32_t>(seconds), static_cast<uint32_t>(nanoseconds));
    if (!trial.graph.isKeyPoseSe3(pose)) {
        ProcessedRequest completed{noCandidateResult(request), TerminalKind::Succeeded,
                                   Status::REASON_NONE, "not a keyframe"};
        completed.proposed_state = std::move(trial);
        return completed;
    }
    if (!trial.graph.addKeyPoseSe3(pose)) {
        return {rejectedResult(request, Result::REJECTION_INVALID_GRAPH,
                               "pose graph rejected keyframe"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "pose graph rejected keyframe"};
    }
    if (!graphShapeWithinLimits(trial.graph, false)) {
        return {rejectedResult(request, Result::REJECTION_RESOURCE_LIMIT,
                               "keyframe exceeds the frozen V3 graph limits"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "keyframe exceeds the frozen V3 graph limits"};
    }
    PointCloud::Ptr body_cloud = requestBodyCloud(request, options.submap_resolution_m);
    if (body_cloud->size() < kMinIcpInliers ||
        body_cloud->size() > static_cast<std::size_t>(Result::MAX_LOOP_INLIERS)) {
        return {rejectedResult(request, Result::REJECTION_RESOURCE_LIMIT,
                               "registered cloud has too few filtered points"),
                TerminalKind::Rejected, Status::REASON_INVALID_REQUEST,
                "registered cloud has too few filtered points"};
    }
    trial.keyframes.push_back({std::move(body_cloud), request.source_timestamp_ns});
    if (cancelled->load()) return cancelledRequest(request);

    const auto loop_target = findLoopTarget(trial, options);
    if (!loop_target) {
        ProcessedRequest completed{noCandidateResult(request), TerminalKind::Succeeded,
                                   Status::REASON_NONE, "no loop candidate"};
        completed.accepted_keyframe = true;
        completed.proposed_state = std::move(trial);
        return completed;
    }
    const std::size_t current_index = trial.graph.keyPosesSe3().size() - 1;
    PointCloud::Ptr source = globalCloudForNode(trial, current_index);
    source = voxelizedCloud(source, options.submap_resolution_m, kMaxIcpCloudPoints);
    PointCloud::Ptr target = loopTargetSubmap(
        trial, *loop_target, current_index, options.loop_submap_half_range,
        options.submap_resolution_m);
    IcpResult registration =
        registerLoop(source, target, options.loop_score_threshold, cancelled);
    if (registration.disposition == IcpDisposition::Cancelled) {
        return cancelledRequest(request);
    }
    if (registration.disposition == IcpDisposition::Failure) {
        return {rejectedResult(request, Result::REJECTION_NUMERIC_FAILURE,
                               registration.error),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                registration.error};
    }
    const Eigen::Isometry3d current_global =
        isometryFromRigidPose(trial.graph.keyPosesSe3()[current_index].global);
    if (registration.disposition == IcpDisposition::Correction) {
        const bool agreed =
            wideLoopAgrees(source, target, options.loop_score_threshold,
                           current_global.translation(), registration, cancelled) &&
            gridLoopAgrees(source, target, options.loop_score_threshold,
                           current_global.translation(), registration, cancelled);
        if (cancelled->load()) return cancelledRequest(request);
        if (!agreed) registration.disposition = IcpDisposition::NoCandidate;
    }
    if (registration.disposition == IcpDisposition::NoCandidate) {
        ProcessedRequest completed{noCandidateResult(request), TerminalKind::Succeeded,
                                   Status::REASON_NONE, "ICP did not prove a loop"};
        completed.accepted_keyframe = true;
        completed.proposed_state = std::move(trial);
        return completed;
    }
    const Eigen::Isometry3d target_global =
        isometryFromRigidPose(trial.graph.keyPosesSe3()[*loop_target].global);
    Eigen::Isometry3d icp_correction = Eigen::Isometry3d::Identity();
    icp_correction.matrix() = registration.source_correction.cast<double>();
    const Eigen::Isometry3d refined_current = icp_correction * current_global;
    const RigidPose current_from_target =
        rigidPoseFromIsometry(target_global.inverse() * refined_current);
    const double loop_weight =
        std::clamp(1.0 / std::max(registration.fitness_score, 1.0e-6), 1.0, 100.0);
    if (!trial.graph.addLoopPairSe3(*loop_target, current_index, current_from_target,
                                    loop_weight)) {
        return {rejectedResult(request, Result::REJECTION_INVALID_GRAPH,
                               "pose graph rejected ICP loop edge"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "pose graph rejected ICP loop edge"};
    }
    if (!graphShapeWithinLimits(trial.graph, true)) {
        return {rejectedResult(request, Result::REJECTION_RESOURCE_LIMIT,
                               "loop edge exceeds the frozen V3 graph limits"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "loop edge exceeds the frozen V3 graph limits"};
    }
    const Se3OptimizationSummary optimization =
        trial.graph.smoothAndUpdateSe3(*cancelled);
    if (cancelled->load()) return cancelledRequest(request);
    constexpr double zero_residual_tolerance = 1.0e-18;
    if (optimization.success && optimization.converged &&
        std::isfinite(optimization.cost_before) &&
        std::isfinite(optimization.cost_after) &&
        optimization.cost_before <= zero_residual_tolerance &&
        optimization.cost_after <= zero_residual_tolerance) {
        trial.loop_pairs.emplace_back(current_index, *loop_target);
        trial.last_loop_timestamp_ns = request.source_timestamp_ns;
        ProcessedRequest completed{noCandidateResult(request), TerminalKind::Succeeded,
                                   Status::REASON_NONE, "zero residual loop"};
        completed.accepted_keyframe = true;
        completed.proposed_state = std::move(trial);
        return completed;
    }
    if (!optimization.success || !optimization.converged ||
        !std::isfinite(optimization.cost_before) ||
        !std::isfinite(optimization.cost_after) ||
        !(optimization.cost_after < optimization.cost_before)) {
        return {rejectedResult(request, Result::REJECTION_NUMERIC_FAILURE,
                               "full-SE3 pose graph optimization failed"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "full-SE3 pose graph optimization failed"};
    }
    if (!graphShapeWithinLimits(trial.graph, true) || optimization.iterations < 1 ||
        optimization.iterations > Result::MAX_OPTIMIZATION_ITERATIONS) {
        return {rejectedResult(request, Result::REJECTION_RESOURCE_LIMIT,
                               "optimized proof exceeds the frozen V3 limits"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "optimized proof exceeds the frozen V3 limits"};
    }
    if (cancelled->load()) return cancelledRequest(request);
    const RigidPose correction = trial.graph.offsetSe3();
    const auto result = correctionResult(
        request, correction, registration.fitness_score, registration.inlier_rmse_m,
        static_cast<int64_t>(current_index), static_cast<int64_t>(*loop_target),
        registration.inlier_count, trial.graph, optimization);
    if (!result) {
        return {rejectedResult(request, Result::REJECTION_NUMERIC_FAILURE,
                               "invalid correction receipt or graph proof"),
                TerminalKind::Rejected, Status::REASON_OPTIMIZATION_FAILED,
                "invalid correction receipt or graph proof"};
    }
    trial.loop_pairs.emplace_back(current_index, *loop_target);
    trial.last_loop_timestamp_ns = request.source_timestamp_ns;
    ProcessedRequest completed{*result, TerminalKind::Succeeded, Status::REASON_NONE,
                               "correction"};
    completed.accepted_keyframe = true;
    completed.proposed_state = std::move(trial);
    return completed;
}

}  // namespace

namespace {

struct WorkItem {
    std::shared_ptr<const Request> request;
    std::shared_ptr<std::atomic<bool>> cancelled;
};

enum class RequestPhase { Accepted, Running, CancelAcknowledged, Terminal };

struct RequestLedgerEntry {
    explicit RequestLedgerEntry(std::shared_ptr<const Request> request_value)
        : request(std::move(request_value)) {}

    // This sole current-sequence ledger entry retains exact XYZ after terminal so
    // duplicate requests remain byte-exact. Retirement/shutdown releases ownership.
    std::shared_ptr<const Request> request;
    RequestPhase phase{RequestPhase::Accepted};
    bool cancel_ack_emitted{false};
    bool protocol_cancelled{false};
    bool terminal_committed{false};
};

using OutboundMessage = std::variant<Result, Status>;

// 回执沿同一条本机流发送，地址复用请求通道的会话名。
class ReplyStream {
public:
    ~ReplyStream() {
        if (fd_ >= 0) close(fd_);
    }

    bool connect(const std::string& name) {
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        // 解析入口已限定请求通道的固定格式和长度。
        std::memcpy(address.sun_path + 1, name.data(), name.size());
        fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        return fd_ >= 0 &&
            ::connect(fd_, reinterpret_cast<const sockaddr*>(&address),
                      offsetof(sockaddr_un, sun_path) + 1 + name.size()) == 0;
    }

    template<typename Message>
    bool send(const Message& message) {
        const auto length = static_cast<uint32_t>(message.getEncodedSize());
        std::vector<uint8_t> frame(4 + length);
        frame[0] = length >> 24;
        frame[1] = length >> 16;
        frame[2] = length >> 8;
        frame[3] = length;
        if (message.encode(frame.data(), 4, length) != static_cast<int>(length)) return false;
        std::size_t offset = 0;
        while (offset < frame.size()) {
            const auto count = ::send(fd_, frame.data() + offset, frame.size() - offset,
                                      MSG_NOSIGNAL);
            if (count < 0 && errno == EINTR) continue;
            if (count <= 0) return false;
            offset += static_cast<std::size_t>(count);
        }
        return true;
    }

private:
    int fd_{-1};
};

class OnlinePgoOwnerImpl {
#ifdef NUWAX_NATIVE_PGO_OWNER_TEST
    friend struct OnlinePgoOwnerTestAccess;
#endif

public:
    explicit OnlinePgoOwnerImpl(OnlinePgoOptions options)
        : options_(std::move(options)),
          lcm_(options_.lcm_url),
          request_lcm_channel_(options_.request_channel),
          cancel_lcm_channel_(options_.cancel_channel),
          graph_state_(options_.graph) {}

    int run(const std::atomic<bool>& running) {
        if (!lcm_.good()) {
            std::cerr << "PGO: online LCM initialization failed\n";
            return 20;
        }
        request_subscription_ = lcm_.subscribe(
            request_lcm_channel_, &OnlinePgoOwnerImpl::handleRequestMessage, this);
        cancel_subscription_ = lcm_.subscribe(
            cancel_lcm_channel_, &OnlinePgoOwnerImpl::handleCancelMessage, this);
        if (request_subscription_ == nullptr || cancel_subscription_ == nullptr) {
            std::cerr << "PGO: online subscription setup failed\n";
            unsubscribe();
            return 21;
        }
        request_subscription_->setQueueCapacity(64);
        cancel_subscription_->setQueueCapacity(64);
        if (!replies_.connect(request_lcm_channel_)) {
            std::cerr << "PGO: online reply connection failed\n";
            unsubscribe();
            return 21;
        }
        worker_ = std::thread(&OnlinePgoOwnerImpl::workerLoop, this);

        enqueueOwnerStatus(Status::EVENT_STARTING, Status::HEALTH_UNKNOWN,
                           Status::TERMINAL_NONE, Status::REASON_NONE, "");
        enqueueOwnerStatus(Status::EVENT_READY, Status::HEALTH_HEALTHY,
                           Status::TERMINAL_NONE, Status::REASON_NONE, "");
        drainOutbound();
        auto next_health = std::chrono::steady_clock::now() + kHealthPeriod;
        while (running.load() && !fatal_.load()) {
            const int handled = lcm_.handleTimeout(20);
            if (handled < 0) {
                if (!running.load()) break;
                fatal_.store(true);
                break;
            }
            drainOutbound();
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_health) {
                enqueueOwnerStatus(Status::EVENT_HEALTH, Status::HEALTH_HEALTHY,
                                   Status::TERMINAL_NONE, Status::REASON_NONE, "");
                drainOutbound();
                next_health = now + kHealthPeriod;
            }
        }

        {
            std::lock_guard<std::mutex> lock(work_mutex_);
            stop_requested_ = true;
            if (active_request_ && active_cancel_) {
                if (!current_request_ ||
                    current_request_->request->request_sequence !=
                        active_request_->request_sequence) {
                    protocolError(Status::REASON_INVALID_REQUEST,
                                  "active request is absent from the ledger at shutdown");
                    fatal_.store(true);
                } else {
                    auto& entry = *current_request_;
                    if (entry.phase != RequestPhase::Terminal) {
                        if (entry.phase == RequestPhase::Accepted) {
                            enqueueRequestStatus(
                                *entry.request, Status::EVENT_RUNNING,
                                Status::HEALTH_HEALTHY, Status::TERMINAL_NONE,
                                Status::CANCEL_NONE, Status::REASON_NONE, "");
                            entry.phase = RequestPhase::Running;
                        }
                        active_cancel_->store(true, std::memory_order_release);
                        if (entry.protocol_cancelled) {
                            enqueueResult(cancelledRequest(*entry.request).result);
                        } else {
                            auto interrupted = shutdownInterruptedRequest(*entry.request);
                            enqueueResultAndTerminal(
                                std::move(interrupted.result), *entry.request,
                                Status::TERMINAL_REJECTED, Status::CANCEL_NONE,
                                Status::REASON_INVALID_REQUEST,
                                "shutdown_requested");
                        }
                        entry.phase = RequestPhase::Terminal;
                        entry.terminal_committed = true;
                    }
                }
                pending_work_.reset();
                busy_ = false;
            }
        }
        work_ready_.notify_all();
        drainOutbound();
        {
            std::unique_lock<std::mutex> lock(work_mutex_);
            if (!worker_stopped_.wait_for(
                    lock, kWorkerShutdownBound, [&] { return worker_done_; })) {
                std::cerr << "PGO: worker exceeded the shutdown bound; child exits 24\n"
                          << std::flush;
                std::_Exit(24);
            }
        }
        if (worker_.joinable()) worker_.join();
        {
            std::lock_guard<std::mutex> lock(work_mutex_);
            active_request_.reset();
            active_cancel_.reset();
            pending_work_.reset();
            current_request_.reset();
        }
        drainOutbound();
        enqueueOwnerStatus(Status::EVENT_STOPPING, Status::HEALTH_UNKNOWN,
                           Status::TERMINAL_NONE, Status::REASON_SHUTDOWN_REQUESTED,
                           "shutdown_requested");
        drainOutbound();
        enqueueOwnerStatus(Status::EVENT_STOPPED, Status::HEALTH_UNKNOWN,
                           Status::TERMINAL_NONE, Status::REASON_SHUTDOWN_REQUESTED,
                           "stopped");
        drainOutbound();
        unsubscribe();
        return fatal_.load() ? 22 : 0;
    }

private:
    int64_t nextStatusSequenceLocked() {
        if (status_sequence_ == std::numeric_limits<int64_t>::max()) {
            fatal_.store(true);
            return status_sequence_;
        }
        return ++status_sequence_;
    }

    void enqueueOwnerStatus(int32_t event_kind, int32_t health_state,
                            int32_t terminal_state, int32_t reason_code,
                            const std::string& reason) {
        std::lock_guard<std::mutex> lock(outbound_mutex_);
        outbound_.emplace_back(ownerStatus(options_, nextStatusSequenceLocked(), event_kind,
                                           health_state, terminal_state, reason_code, reason));
    }

    void enqueueRequestStatus(const Request& request, int32_t event_kind,
                              int32_t health_state, int32_t terminal_state,
                              int32_t cancel_state, int32_t reason_code,
                              const std::string& reason) {
        std::lock_guard<std::mutex> lock(outbound_mutex_);
        outbound_.emplace_back(requestStatus(
            request, nextStatusSequenceLocked(), event_kind, health_state, terminal_state,
            cancel_state, reason_code, reason));
    }

    void enqueueResultAndTerminal(Result result, const Request& request,
                                  int32_t terminal_state, int32_t cancel_state,
                                  int32_t reason_code, const std::string& reason) {
        std::lock_guard<std::mutex> lock(outbound_mutex_);
        outbound_.emplace_back(std::move(result));
        outbound_.emplace_back(requestStatus(
            request, nextStatusSequenceLocked(), Status::EVENT_TERMINAL,
            Status::HEALTH_HEALTHY, terminal_state, cancel_state, reason_code, reason));
    }

    void enqueueResult(Result result) {
        std::lock_guard<std::mutex> lock(outbound_mutex_);
        outbound_.emplace_back(std::move(result));
    }

    void drainOutbound() {
        std::deque<OutboundMessage> pending;
        {
            std::lock_guard<std::mutex> lock(outbound_mutex_);
            pending.swap(outbound_);
        }
        for (const auto& message : pending) {
            if (!std::visit([&](const auto& typed) { return replies_.send(typed); }, message)) {
                std::cerr << "PGO: online reply write failed\n";
                fatal_.store(true);
                break;
            }
        }
    }

    void protocolError(int32_t reason_code, const std::string& reason) {
        enqueueOwnerStatus(Status::EVENT_PROTOCOL_ERROR, Status::HEALTH_DEGRADED,
                           Status::TERMINAL_NONE, reason_code, reason);
    }

    void handleRequestMessage(const lcm::ReceiveBuffer* buffer, const std::string&) {
        constexpr std::size_t max_request_wire_bytes =
            304 + 6 * (sizeof(int32_t) + kMaxIdentityBytes + 1) +
            Request::MAX_REGISTERED_BODY_COORDINATE_COUNT * sizeof(double);
        if (buffer == nullptr || buffer->data == nullptr || buffer->data_size <= 0 ||
            static_cast<std::size_t>(buffer->data_size) > max_request_wire_bytes) {
            protocolError(Status::REASON_PROTOCOL_DECODE_FAILED,
                          "request wire size is invalid");
            return;
        }
        if (!preflightRequestWire(buffer->data, buffer->data_size)) {
            protocolError(Status::REASON_PROTOCOL_DECODE_FAILED,
                          "request wire preflight failed");
            return;
        }
        Request decoded{};
        int consumed = -1;
        try {
            consumed = decoded.decode(buffer->data, 0, buffer->data_size);
        } catch (const std::exception&) {
            protocolError(Status::REASON_PROTOCOL_DECODE_FAILED,
                          "request decode raised an exception");
            return;
        }
        if (consumed < 0 || static_cast<uint32_t>(consumed) != buffer->data_size) {
            protocolError(Status::REASON_PROTOCOL_DECODE_FAILED,
                          "request decode failed or left trailing bytes");
            return;
        }
        if (const auto validation = validateRequest(decoded, options_)) {
            protocolError(validation->reason_code, validation->reason);
            return;
        }

        auto request = std::make_shared<const Request>(std::move(decoded));
        std::lock_guard<std::mutex> lock(work_mutex_);
        const int64_t request_sequence = request->request_sequence;
        if (request_sequence <= retired_request_sequence_through_) return;

        if (current_request_) {
            const int64_t current_sequence =
                current_request_->request->request_sequence;
            if (request_sequence == current_sequence) {
                if (sameRequestIdentity(*request, *current_request_->request)) return;
                protocolError(
                    Status::REASON_PROTOCOL_RECEIPT_MISMATCH,
                    "request sequence was replayed with a conflicting receipt or exact body payload");
                fatal_.store(true);
                return;
            }
            if (current_sequence == std::numeric_limits<int64_t>::max() ||
                request_sequence != current_sequence + 1) {
                protocolError(Status::REASON_INVALID_REQUEST,
                              "request sequence skipped the unacknowledged terminal");
                return;
            }
            if (busy_ || active_request_ || pending_work_ ||
                current_request_->phase != RequestPhase::Terminal ||
                !current_request_->terminal_committed) {
                protocolError(Status::REASON_INVALID_REQUEST,
                              "next request arrived before the prior terminal was acknowledged");
                return;
            }
            if (last_request_sequence_ < current_sequence) {
                protocolError(Status::REASON_INVALID_REQUEST,
                              "terminal request was not committed to the sequence fence");
                fatal_.store(true);
                return;
            }
            retired_request_sequence_through_ = current_sequence;
            current_request_.reset();
        } else {
            if (busy_ || active_request_ || pending_work_) {
                protocolError(Status::REASON_INVALID_REQUEST,
                              "request ledger is empty while work remains active");
                fatal_.store(true);
                return;
            }
            if (retired_request_sequence_through_ ==
                    std::numeric_limits<int64_t>::max() ||
                request_sequence != retired_request_sequence_through_ + 1) {
                protocolError(Status::REASON_INVALID_REQUEST,
                              "request sequence did not continue the retired watermark");
                return;
            }
        }
        auto& ledger = current_request_.emplace(request);
        if (stop_requested_) {
            enqueueResultAndTerminal(
                rejectedResult(*request, Result::REJECTION_RESOURCE_LIMIT,
                               "owner is stopping"),
                *request, Status::TERMINAL_REJECTED, Status::CANCEL_NONE,
                Status::REASON_INVALID_REQUEST, "owner is stopping");
            ledger.phase = RequestPhase::Terminal;
            ledger.terminal_committed = true;
            return;
        }
        busy_ = true;
        active_request_ = request;
        active_cancel_ = std::make_shared<std::atomic<bool>>(false);
        pending_work_ = WorkItem{request, active_cancel_};
        enqueueRequestStatus(*request, Status::EVENT_REQUEST_ACCEPTED,
                             Status::HEALTH_HEALTHY, Status::TERMINAL_NONE,
                             Status::CANCEL_NONE, Status::REASON_NONE, "");
        work_ready_.notify_one();
    }

    void handleCancelMessage(const lcm::ReceiveBuffer* buffer, const std::string&) {
        if (buffer == nullptr || buffer->data == nullptr || buffer->data_size <= 0 ||
            static_cast<std::size_t>(buffer->data_size) > kMaxStatusWireBytes ||
            !preflightStatusWire(buffer->data, buffer->data_size)) {
            protocolError(Status::REASON_PROTOCOL_DECODE_FAILED,
                          "cancel wire preflight failed");
            return;
        }
        Status cancel{};
        int consumed = -1;
        try {
            consumed = cancel.decode(buffer->data, 0, buffer->data_size);
        } catch (const std::exception&) {
            protocolError(Status::REASON_PROTOCOL_DECODE_FAILED,
                          "cancel decode raised an exception");
            return;
        }
        if (consumed < 0 || static_cast<uint32_t>(consumed) != buffer->data_size ||
            !validateCancelMessage(cancel, options_)) {
            protocolError(Status::REASON_PROTOCOL_DECODE_FAILED,
                          "cancel message contract is invalid");
            return;
        }
        std::lock_guard<std::mutex> lock(work_mutex_);
        if (cancel.request_sequence <= retired_request_sequence_through_) return;
        if (!current_request_ ||
            current_request_->request->request_sequence != cancel.request_sequence) {
            protocolError(Status::REASON_PROTOCOL_IDENTITY_MISMATCH,
                          "cancel does not match a retained request");
            return;
        }
        auto& entry = *current_request_;
        if (!sameRequestIdentity(cancel, *entry.request)) {
            protocolError(Status::REASON_PROTOCOL_RECEIPT_MISMATCH,
                          "cancel identity conflicts with its request sequence");
            fatal_.store(true);
            return;
        }
        if (entry.cancel_ack_emitted) return;
        if (entry.phase == RequestPhase::Terminal) {
            enqueueRequestStatus(*entry.request,
                                 Status::EVENT_CANCEL_ACKNOWLEDGED,
                                 Status::HEALTH_HEALTHY, Status::TERMINAL_NONE,
                                 Status::CANCEL_TOO_LATE, Status::REASON_CANCEL_TOO_LATE,
                                 "cancel_too_late");
            entry.cancel_ack_emitted = true;
            return;
        }
        if (!active_request_ || !active_cancel_ ||
            active_request_->request_sequence != cancel.request_sequence) {
            protocolError(Status::REASON_PROTOCOL_IDENTITY_MISMATCH,
                          "cancel request is retained but not active");
            fatal_.store(true);
            return;
        }
        if (entry.phase == RequestPhase::Accepted) {
            enqueueRequestStatus(*entry.request, Status::EVENT_RUNNING,
                                 Status::HEALTH_HEALTHY, Status::TERMINAL_NONE,
                                 Status::CANCEL_NONE, Status::REASON_NONE, "");
            entry.phase = RequestPhase::Running;
        }
        active_cancel_->store(true, std::memory_order_release);
        entry.protocol_cancelled = true;
        entry.cancel_ack_emitted = true;
        entry.phase = RequestPhase::CancelAcknowledged;
        enqueueRequestStatus(*entry.request, Status::EVENT_CANCEL_ACKNOWLEDGED,
                             Status::HEALTH_HEALTHY, Status::TERMINAL_CANCELLED,
                             Status::CANCEL_ACKNOWLEDGED, Status::REASON_CANCELLED,
                             "cancel_acknowledged");
    }

    void workerLoop() {
        bool stopping = false;
        while (!stopping) {
            WorkItem work;
            int64_t last_request_sequence = 0;
            std::optional<std::string> retained_odom_error;
            {
                std::unique_lock<std::mutex> lock(work_mutex_);
                work_ready_.wait(lock,
                                 [&] { return stop_requested_ || pending_work_.has_value(); });
                if (!pending_work_) {
                    if (stop_requested_) break;
                    continue;
                }
                work = std::move(*pending_work_);
                pending_work_.reset();
                if (!current_request_ ||
                    current_request_->request->request_sequence !=
                        work.request->request_sequence) {
                    protocolError(Status::REASON_INVALID_REQUEST,
                                  "worker request is absent from the ledger");
                    fatal_.store(true);
                    break;
                }
                auto& entry = *current_request_;
                if (entry.phase == RequestPhase::Terminal) {
                    if (active_request_ &&
                        active_request_->request_sequence ==
                            work.request->request_sequence) {
                        active_request_.reset();
                        active_cancel_.reset();
                    }
                    busy_ = false;
                    if (stop_requested_) break;
                    continue;
                }
                if (entry.phase == RequestPhase::Accepted) {
                    enqueueRequestStatus(*work.request, Status::EVENT_RUNNING,
                                         Status::HEALTH_HEALTHY,
                                         Status::TERMINAL_NONE,
                                         Status::CANCEL_NONE,
                                         Status::REASON_NONE, "");
                    entry.phase = RequestPhase::Running;
                }
                retained_odom_error =
                    validateAndAdvanceRetainedOdomFence(retained_odom_fence_,
                                                        *work.request);
                last_request_sequence = last_request_sequence_;
            }
            ProcessedRequest processed = retained_odom_error
                                             ? ProcessedRequest{
                                                   rejectedResult(
                                                       *work.request,
                                                       Result::REJECTION_INVALID_GRAPH,
                                                       *retained_odom_error),
                                                   TerminalKind::Rejected,
                                                   Status::REASON_INVALID_REQUEST,
                                                   *retained_odom_error}
                                             : processRequest(
                                                   graph_state_, last_request_sequence,
                                                   *work.request, options_, work.cancelled);
            {
                std::lock_guard<std::mutex> lock(work_mutex_);
                if (!current_request_ ||
                    current_request_->request->request_sequence !=
                        work.request->request_sequence) {
                    protocolError(Status::REASON_INVALID_REQUEST,
                                  "completed request is absent from the ledger");
                    fatal_.store(true);
                } else {
                    auto& entry = *current_request_;
                    if (!entry.terminal_committed) {
                        const bool cancelled =
                            work.cancelled->load(std::memory_order_acquire);
                        if (cancelled) {
                            processed = entry.protocol_cancelled
                                            ? cancelledRequest(*work.request)
                                            : shutdownInterruptedRequest(*work.request);
                        }
                        bool graph_committed = false;
                        if (!cancelled && !stop_requested_ &&
                            entry.phase == RequestPhase::Running &&
                            processed.proposed_state) {
                            graph_state_ = std::move(*processed.proposed_state);
                            graph_committed = true;
                        }
                        if (processed.consumes_request_sequence &&
                            work.request->request_sequence > last_request_sequence_) {
                            last_request_sequence_ = work.request->request_sequence;
                        }
                        if (processed.terminal_kind == TerminalKind::Cancelled) {
                            if (!entry.protocol_cancelled ||
                                !entry.cancel_ack_emitted ||
                                entry.phase != RequestPhase::CancelAcknowledged) {
                                protocolError(
                                    Status::REASON_INVALID_REQUEST,
                                    "cancelled result has no linearized protocol ACK");
                                fatal_.store(true);
                            } else {
                                enqueueResult(std::move(processed.result));
                            }
                        } else {
                            int32_t terminal_state = Status::TERMINAL_SUCCEEDED;
                            int32_t reason_code = Status::REASON_NO_KEYFRAME;
                            if (processed.accepted_keyframe && graph_committed) {
                                reason_code = Status::REASON_KEYFRAME_ACCEPTED;
                            }
                            std::string reason;
                            if (processed.terminal_kind == TerminalKind::Rejected) {
                                terminal_state = Status::TERMINAL_REJECTED;
                                reason_code = processed.reason_code;
                                reason = processed.reason;
                            }
                            enqueueResultAndTerminal(
                                std::move(processed.result), *work.request,
                                terminal_state, Status::CANCEL_NONE,
                                reason_code, reason);
                        }
                        entry.phase = RequestPhase::Terminal;
                        entry.terminal_committed = true;
                    }
                }
                if (active_request_ &&
                    active_request_->request_sequence == work.request->request_sequence) {
                    active_request_.reset();
                    active_cancel_.reset();
                }
                busy_ = false;
                stopping = stop_requested_;
            }
        }
        {
            std::lock_guard<std::mutex> lock(work_mutex_);
            worker_done_ = true;
        }
        worker_stopped_.notify_all();
    }

    void unsubscribe() {
        if (request_subscription_ != nullptr) {
            lcm_.unsubscribe(request_subscription_);
            request_subscription_ = nullptr;
        }
        if (cancel_subscription_ != nullptr) {
            lcm_.unsubscribe(cancel_subscription_);
            cancel_subscription_ = nullptr;
        }
    }

    OnlinePgoOptions options_;
    OwnerTransport lcm_;
    std::string request_lcm_channel_;
    std::string cancel_lcm_channel_;
    ReplyStream replies_;
    lcm::Subscription* request_subscription_{nullptr};
    lcm::Subscription* cancel_subscription_{nullptr};
    int64_t status_sequence_{0};
    std::atomic<bool> fatal_{false};
    std::thread worker_;
    std::mutex work_mutex_;
    std::condition_variable work_ready_;
    std::condition_variable worker_stopped_;
    bool stop_requested_{false};
    bool worker_done_{false};
    bool busy_{false};
    std::optional<WorkItem> pending_work_;
    std::shared_ptr<const Request> active_request_;
    std::shared_ptr<std::atomic<bool>> active_cancel_;
    std::optional<RequestLedgerEntry> current_request_;
    int64_t retired_request_sequence_through_{0};
    std::mutex outbound_mutex_;
    std::deque<OutboundMessage> outbound_;
    GraphState graph_state_;
    RetainedOdomFence retained_odom_fence_;
    int64_t last_request_sequence_{0};
};

}  // namespace

int runOnlinePgoOwner(const OnlinePgoOptions& options, const std::atomic<bool>& running) {
    try {
        OnlinePgoOwnerImpl owner(options);
        return owner.run(running);
    } catch (const std::exception& error) {
        std::cerr << "PGO: online owner failed: " << error.what() << '\n';
        return 23;
    }
}
