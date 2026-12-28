#!/usr/bin/env bash
# Usage: bash ros-handlers.sh BUILD OUT INTERFACES
# CDR bytes of the chrono_ros handler messages through the real chrono_ros core codec
# (ChROSCdr, ChROSSchema, ChROSMessageCodec), without ROS. INTERFACES is
# rust/src/ros/interfaces.rs: the generator builds the message schemas from the same
# text as the Rust port. The handlers need a bridge, sensors and bodies, so the
# generator repeats each handler's Tick (the same Set calls in the same order) with
# fixed inputs. The GPS handler also runs the real chrono_sensor GPS2ENU.
# ros-handlers.hex: "case hex" per message. ros-handlers.csv: case,index,bytes.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
iface=$(realpath "${3:?Provide rust/src/ros/interfaces.rs}")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
sensor=$root/src/chrono_ros/handlers/sensor
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/reference.cpp" <<'CPP'
#include "chrono_ros/core/ChROSCdr.cpp"
#include "chrono_ros/core/ChROSSchema.cpp"
#include "chrono_ros/core/ChROSMessageCodec.cpp"
#include "chrono_sensor/utils/ChGPSUtils.cpp"
#include "chrono/core/ChQuaternion.h"
#include <array>
#include <cstring>
#include <limits>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
using namespace chrono::ros::core;

struct Def {
    std::string type, name;
    ArrayKind shape = ArrayKind::None;
    uint32_t size = 0;
};
static std::map<std::string, std::vector<Def>> g_defs;

static void parse(const std::string& path) {
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    std::string text = ss.str();
    size_t a = text.find("r#\"") + 3, b = text.find("\"#;", a);
    std::istringstream lines(text.substr(a, b - a));
    std::string line, current;
    while (std::getline(lines, line)) {
        if (line.find_first_not_of(" \t\r") == std::string::npos)
            continue;
        if (line.rfind("type ", 0) == 0) {
            current = line.substr(5);
            g_defs[current];
            continue;
        }
        std::istringstream f(line);
        Def d;
        f >> d.type >> d.name;
        size_t br = d.type.find('[');
        if (br != std::string::npos) {
            std::string inner = d.type.substr(br + 1, d.type.size() - br - 2);
            d.type = d.type.substr(0, br);
            if (inner.empty()) {
                d.shape = ArrayKind::UnboundedSequence;
            } else if (inner.rfind("<=", 0) == 0) {
                d.shape = ArrayKind::BoundedSequence;
                d.size = std::stoul(inner.substr(2));
            } else {
                d.shape = ArrayKind::FixedArray;
                d.size = std::stoul(inner);
            }
        }
        g_defs[current].push_back(d);
    }
}

static FieldKind kind_of(const std::string& t) {
    static const std::map<std::string, FieldKind> k = {
        {"bool", FieldKind::Bool},     {"byte", FieldKind::Octet},    {"char", FieldKind::Char},
        {"int8", FieldKind::Int8},     {"uint8", FieldKind::UInt8},   {"int16", FieldKind::Int16},
        {"uint16", FieldKind::UInt16}, {"int32", FieldKind::Int32},   {"uint32", FieldKind::UInt32},
        {"int64", FieldKind::Int64},   {"uint64", FieldKind::UInt64}, {"float32", FieldKind::Float32},
        {"float64", FieldKind::Float64}, {"string", FieldKind::String}};
    auto it = k.find(t);
    return it == k.end() ? FieldKind::Message : it->second;
}

static int32_t add(Schema& s, const std::string& name, std::map<std::string, int32_t>& done) {
    auto it = done.find(name);
    if (it != done.end())
        return it->second;
    for (const Def& d : g_defs.at(name))
        if (kind_of(d.type) == FieldKind::Message)
            add(s, d.type, done);
    int32_t index = s.AddType(name);
    done[name] = index;
    for (const Def& d : g_defs.at(name)) {
        FieldKind k = kind_of(d.type);
        s.AddField(index, {d.name, k, d.shape, d.size, k == FieldKind::Message ? done.at(d.type) : -1});
    }
    return index;
}

static std::shared_ptr<Schema> make_schema(const std::string& type) {
    auto schema = std::make_shared<Schema>();
    std::map<std::string, int32_t> done;
    int32_t root = add(*schema, type, done);
    schema->Finalize(root);
    return schema;
}

static MessageBuilder make(const std::string& type) {
    return MessageBuilder(make_schema(type));
}

static std::ofstream g_hex("ros-handlers.hex"), g_csv("ros-handlers.csv");
static std::map<std::string, int> g_index;

static void emit(const std::string& name, const MessageBuilder& m) {
    std::vector<uint8_t> bytes;
    m.SerializeTo(bytes);
    g_hex << name << ' ';
    for (uint8_t b : bytes)
        g_hex << std::hex << std::setw(2) << std::setfill('0') << int(b);
    g_hex << std::dec << "\n";
    g_csv << name << ',' << g_index[name]++ << ',' << bytes.size() << "\n";
}

static void vec3(MessageBuilder& m, const std::string& p, double x, double y, double z) {
    m.SetDouble(p + ".x", x);
    m.SetDouble(p + ".y", y);
    m.SetDouble(p + ".z", z);
}
// Chrono (e0, e1, e2, e3) to ROS (x, y, z, w).
static void quat(MessageBuilder& m, const std::string& p, double e0, double e1, double e2, double e3) {
    m.SetDouble(p + ".x", e1);
    m.SetDouble(p + ".y", e2);
    m.SetDouble(p + ".z", e3);
    m.SetDouble(p + ".w", e0);
}

// ChROSSensorHandlerUtilities::CalculateCovariance and the handlers' running mean.
struct Running {
    std::array<double, 3> mean{0, 0, 0};
    std::array<double, 9> step(const std::array<double, 3>& s, unsigned long ticks) {
        for (int i = 0; i < 3; i++)
            mean[i] += (s[i] - mean[i]) / (ticks + 1);
        unsigned long count = ticks > 1 ? ticks - 1 : 1;
        std::array<double, 9> c;
        std::fill(c.begin(), c.end(), 0.0);
        for (unsigned long i = 0; i < 3; i++)
            for (unsigned long j = 0; j < 3; j++)
                c[i * 3 + j] = (s[i] - mean[i]) * (s[j] - mean[j]) / count;
        return c;
    }
};

// Use the published constants, with no sensors or ROS runtime required.
struct ChROSSensorHandlerUtilities {
CPP
sed -n '/static constexpr.*IMU_UNAVAILABLE/p' "$sensor/ChROSSensorHandlerUtilities.h" >> "$out/reference.cpp"
echo '};' >> "$out/reference.cpp"
sed -n '/static constexpr.*COVARIANCE_TYPE_APPROXIMATED/p' "$sensor/ChROSGPSHandler.cpp" >> "$out/reference.cpp"
cat >> "$out/reference.cpp" <<'CPP'

// Feed retained access buffers to the production Image and PointCloud2 Tick
// bodies. Only the sensor and publisher are stand-ins. Decode the real CDR.
struct PixelRGBA8 { uint8_t rgba[4]; };
struct PixelXYZI { float x, y, z, intensity; };
template<class Pixel> struct Frame {
    unsigned Width, Height, Beam_return_count = 0;
    float TimeStamp = 1.f;
    std::shared_ptr<Pixel[]> Buffer;
};
using UserRGBA8BufferPtr = std::shared_ptr<Frame<PixelRGBA8>>;
using UserXYZIBufferPtr = std::shared_ptr<Frame<PixelXYZI>>;
template<class T> struct Source {
    T sample;
    unsigned factor = 1;
    unsigned GetSampleFactor() const { return factor; }
    std::string GetName() const { return "retained"; }
    template<class P> P GetMostRecentBuffer() { return sample; }
};
struct FramePublisher {
    std::shared_ptr<Schema> schema;
    std::vector<uint8_t> bytes;
    int GetSubscriptionCount() const { return 1; }
    MessageBuilder NewMessage() { return MessageBuilder(schema); }
    void Publish(const MessageBuilder& msg) { bytes.clear(); msg.SerializeTo(bytes); }
    MessageReader Read() const { return MessageReader(schema, bytes.data(), bytes.size()); }
};
struct FrameHandler {
    Source<UserRGBA8BufferPtr>* m_camera;
    Source<UserXYZIBufferPtr>* m_lidar;
    FramePublisher* m_publisher;
    void Tick(double);
    void TickPointCloud2(double);
};
CPP
sed -n '/^void ChROSCameraHandler::Tick(/,/^}/ {s/ChROSCameraHandler::/FrameHandler::/;p;}' \
    "$sensor/ChROSCameraHandler.cpp" >> "$out/reference.cpp"
sed -n '/static constexpr.*POINTFIELD_FLOAT32/p; /^void ChROSLidarHandler::TickPointCloud2(/,/^}/ {
    s/ChROSLidarHandler::/FrameHandler::/
    s/auto field =/auto\& field =/
    p
}' "$sensor/ChROSLidarHandler.cpp" >> "$out/reference.cpp"
cat >> "$out/reference.cpp" <<'CPP'
static bool frames() {
    Source<UserRGBA8BufferPtr> camera{std::make_shared<Frame<PixelRGBA8>>()};
    Source<UserXYZIBufferPtr> lidar{std::make_shared<Frame<PixelXYZI>>()};
    FramePublisher publisher{make_schema("sensor_msgs/msg/Image")};
    FrameHandler handler{&camera, &lidar, &publisher};
    auto& image = *camera.sample;
    for (auto factor : {1u, 2u}) {
        camera.factor = factor;
        for (auto w : {640u, 320u}) {
            image.Width = w;
            image.Height = w * 3 / 4;
            unsigned n = w * image.Height;
            image.Buffer.reset(new PixelRGBA8[n]);
            for (unsigned i = 0; i < n; ++i)
                image.Buffer[i] = {{uint8_t(i % w), uint8_t(i / w), uint8_t(i >> 16), 255}};
            for (double t : {1.10, 1.11}) {
                handler.Tick(t);
                auto msg = publisher.Read();
                auto data = msg.GetBlob("data");
                if (msg.GetUInt("width") != w || msg.GetUInt("height") != image.Height ||
                    msg.GetUInt("step") != 4*w || msg.GetString("encoding") != "rgba8" ||
                    msg.GetUInt("header.stamp.sec") != 1 || msg.GetUInt("header.stamp.nanosec") ||
                    data.count != 4*n || std::memcmp(data.data, image.Buffer.get(), data.count)) return false;
            }
        }
    }
    publisher.schema = make_schema("sensor_msgs/msg/PointCloud2");
    auto& cloud = *lidar.sample;
    cloud.Buffer.reset(new PixelXYZI[8]);
    for (unsigned i = 0; i < 8; ++i)
        cloud.Buffer[i] = {float(i), float(i+1), -float(i), 0.5f};
    for (unsigned n : {8u, 4u, 2u, 0u}) {
        cloud.Beam_return_count = n;
        // Grid dimensions (host renderers) or already compacted dimensions (OptiX).
        for (bool compact : {false, true}) {
            cloud.Width = compact ? n : 2;
            cloud.Height = compact ? 1 : 2;
            handler.TickPointCloud2(compact ? 1.10 : 1.11);
            auto msg = publisher.Read();
            auto data = msg.GetBlob("data");
            if (msg.GetUInt("width") != n || msg.GetUInt("height") != 1 || msg.GetUInt("point_step") != 16 ||
                msg.GetUInt("row_step") != 16*n || msg.GetUInt("header.stamp.sec") != 1 ||
                msg.GetUInt("header.stamp.nanosec") || data.count != 16*n ||
                (n && std::memcmp(data.data, cloud.Buffer.get(), data.count))) return false;
        }
    }
    return true;
}

int main(int argc, char** argv) {
    parse(argv[1]);
    if (!frames()) return 1;
    {  // ChROSClockHandler::Tick
        auto m = make("rosgraph_msgs/msg/Clock");
        m.SetTime("clock", 12.345678901);
        emit("clock", m);
    }
    {  // ChROSBodyHandler::PublishPose, PublishTwist, PublishAccel
        const double t = 3.25;
        auto pose = make("geometry_msgs/msg/PoseStamped");
        pose.SetString("header.frame_id", "world");
        pose.SetTime("header.stamp", t);
        vec3(pose, "pose.position", 1.5, -2.25, 0.75);
        const chrono::ChQuaterniond rotation(0.5, 0.5, -0.5, 0.5);
        quat(pose, "pose.orientation", rotation.e0(), rotation.e1(), rotation.e2(), rotation.e3());
        emit("body_pose", pose);
        auto twist = make("geometry_msgs/msg/TwistStamped");
        twist.SetString("header.frame_id", "chassis");
        twist.SetTime("header.stamp", t);
        const auto velocity = rotation.RotateBack({0.1, 0.2, 0.3});
        vec3(twist, "twist.linear", velocity.x(), velocity.y(), velocity.z());
        vec3(twist, "twist.angular", -0.4, 0.5, -0.6);
        emit("body_twist", twist);
        auto accel = make("geometry_msgs/msg/AccelStamped");
        accel.SetString("header.frame_id", "chassis");
        accel.SetTime("header.stamp", t);
        const auto acceleration = rotation.RotateBack({7, 8, 9});
        vec3(accel, "accel.linear", acceleration.x(), acceleration.y(), acceleration.z());
        vec3(accel, "accel.angular", -1, -2, -3);
        emit("body_accel", accel);
    }
    {  // ChROSTFHandler::Tick
        auto m = make("tf2_msgs/msg/TFMessage");
        struct T { const char *parent, *child; double p[3], q[4]; };
        const T ts[] = {{"base", "wheel_fl", {0.1, 0.2, 0.3}, {1, 0, 0, 0}},
                        {"base", "lidar", {1, 0, 2}, {0.5, -0.5, 0.5, -0.5}}};
        for (const T& t : ts) {
            auto& tf = m.AppendMessage("transforms");
            tf.SetString("header.frame_id", t.parent);
            tf.SetTime("header.stamp", 3.25);
            tf.SetString("child_frame_id", t.child);
            vec3(tf, "transform.translation", t.p[0], t.p[1], t.p[2]);
            quat(tf, "transform.rotation", t.q[0], t.q[1], t.q[2], t.q[3]);
        }
        emit("tf", m);
    }
    {  // ChROSAccelerometerHandler, ChROSGyroscopeHandler, ChROSMagnetometerHandler
        const double samples[3][3][3] = {
            {{0.1, -9.81, 0.3}, {0.2, -9.7, 0.35}, {0.05, -9.9, 0.2}},
            {{0.01, 0.02, -0.03}, {0.015, -0.02, 0.04}, {-0.01, 0.0, 0.05}},
            {{0.305, -0.2, 0.0}, {0.205, -0.1, 0.1}, {0.2, -0.13, 0.39}}};
        const char* names[3] = {"accelerometer", "gyroscope", "magnetometer"};
        for (int s = 0; s < 3; s++) {
            Running run;
            for (unsigned long k = 0; k < 3; k++) {
                struct Sample { double X, Y, Z; } data{samples[s][k][0], samples[s][k][1], samples[s][k][2]};
                if (s == 2) {
CPP
sed -n '/constexpr double gauss_to_tesla/p; /data\.[XYZ] \*= gauss_to_tesla/p' "$sensor/ChROSMagnetometerHandler.cpp" >> "$out/reference.cpp"
cat >> "$out/reference.cpp" <<'CPP'
                }
                auto c = run.step({data.X, data.Y, data.Z}, k);
                auto m = make(s == 2 ? "sensor_msgs/msg/MagneticField" : "sensor_msgs/msg/Imu");
                m.SetString("header.frame_id", "imu_link");
                m.SetTime("header.stamp", 1.0 + 0.1 * k);
                const char* field = s == 0 ? "linear_acceleration" : s == 1 ? "angular_velocity" : "magnetic_field";
                vec3(m, field, data.X, data.Y, data.Z);
                if (s == 0) {
CPP
sed -n '/IMU_UNAVAILABLE.data()/s/msg.SetBlobCopy/m.SetBlobCopy/p' "$sensor/ChROSAccelerometerHandler.cpp" >> "$out/reference.cpp"
echo '                } else if (s == 1) {' >> "$out/reference.cpp"
sed -n '/IMU_UNAVAILABLE.data()/s/msg.SetBlobCopy/m.SetBlobCopy/p' "$sensor/ChROSGyroscopeHandler.cpp" >> "$out/reference.cpp"
cat >> "$out/reference.cpp" <<'CPP'
                }
                m.SetBlobCopy(std::string(field) + "_covariance", c.data(), 9);
                emit(names[s], m);
            }
        }
    }
    {  // ChROSGPSHandler::Tick with the real GPS2ENU
        chrono::ChVector3d reference(-89.4, 43.07, 260.0);
        const double fixes[3][4] = {{43.0701, -89.3999, 261.5, 0.5}, {43.0702, -89.3998, 262.0, 0.6}, {43.0699, -89.4002, 261.0, 0.7}};
        Running run;
        for (unsigned long k = 0; k < 3; k++) {
            struct Fix { double Latitude, Longitude, Altitude; } gps_data{fixes[k][0], fixes[k][1], fixes[k][2]};
CPP
sed -n '/auto gps_coord =/p' "$sensor/ChROSGPSHandler.cpp" >> "$out/reference.cpp"
cat >> "$out/reference.cpp" <<'CPP'
            chrono::sensor::GPS2ENU(gps_coord, reference);
            std::array<double, 3> enu = {gps_coord.x(), gps_coord.y(), gps_coord.z()};
            auto c = run.step(enu, k);
            auto m = make("sensor_msgs/msg/NavSatFix");
            m.SetString("header.frame_id", "gps");
            m.SetTime("header.stamp", fixes[k][3]);
            m.SetDouble("latitude", fixes[k][0]);
            m.SetDouble("longitude", fixes[k][1]);
            m.SetDouble("altitude", fixes[k][2]);
            m.SetBlobCopy("position_covariance", c.data(), 9);
            m.SetUInt("position_covariance_type", COVARIANCE_TYPE_APPROXIMATED);
            emit("gps", m);
        }
    }
    {  // ChROSCameraHandler::Tick
        auto m = make("sensor_msgs/msg/Image");
        uint8_t px[16];
        for (int i = 0; i < 16; i++)
            px[i] = uint8_t(i * 17);
        m.SetString("header.frame_id", "camera");
        m.SetTime("header.stamp", 2.5);
        m.SetUInt("height", 2);
        m.SetUInt("width", 2);
        m.SetString("encoding", "rgba8");
        m.SetUInt("step", 8);
        m.SetBlob("data", px, 16);
        emit("camera", m);
    }
    {  // ChROSLidarHandler::TickPointCloud2
        auto m = make("sensor_msgs/msg/PointCloud2");
        const float xyzi[8] = {1.0f, 2.0f, 3.0f, 0.5f, -1.5f, 0.25f, 8.0f, 1.0f};
        m.SetString("header.frame_id", "lidar");
        m.SetTime("header.stamp", 2.5);
        m.SetUInt("height", 1);
        m.SetUInt("width", 2);
        m.SetBool("is_bigendian", false);
        m.SetBool("is_dense", true);
        m.SetUInt("point_step", 16);
        m.SetUInt("row_step", 32);
        const char* names[4] = {"x", "y", "z", "intensity"};
        for (unsigned i = 0; i < 4; i++) {
            auto& f = m.AppendMessage("fields");
            f.SetString("name", names[i]);
            f.SetUInt("offset", 4 * i);
            f.SetUInt("datatype", 7);
            f.SetUInt("count", 1);
        }
        m.SetBlob("data", xyzi, 32);
        emit("lidar_cloud", m);
    }
    {  // ChROSLidarHandler::TickLaserScan
        auto m = make("sensor_msgs/msg/LaserScan");
        const float hfov = 1.5707964f, rate = 10.0f, max_distance = 25.0f;
        const unsigned width = 4;
        const float ranges[4] = {1.0f, 2.5f, 3.25f, 25.0f}, intensities[4] = {0.1f, 0.2f, 0.3f, 0.4f};
        m.SetString("header.frame_id", "lidar");
        m.SetTime("header.stamp", 2.5);
CPP
sed -n '/msg.SetDouble("angle_/s/msg.SetDouble/m.SetDouble/p' "$sensor/ChROSLidarHandler.cpp" >> "$out/reference.cpp"
cat >> "$out/reference.cpp" <<'CPP'
        m.SetDouble("time_increment", 0.0);
        m.SetDouble("scan_time", 1.0 / rate);
        m.SetDouble("range_min", 0.0);
        m.SetDouble("range_max", max_distance);
        m.SetBlob("ranges", ranges, width);
        m.SetBlob("intensities", intensities, width);
        emit("lidar_scan", m);
    }
    {  // ChROSRobotModelHandler::Tick
        auto m = make("std_msgs/msg/String");
        m.SetString("data", "<robot name=\"r\"><link name=\"a\"/></robot>");
        emit("robot_model", m);
    }
    {  // The messages that a driver and a Viper controller publish (the Rust handlers read them).
        auto m = make("chrono_ros_interfaces/msg/DriverInputs");
        m.SetDouble("steering", 0.25);
        m.SetDouble("throttle", 0.5);
        m.SetDouble("braking", 0.125);
        emit("driver_inputs", m);
        // Every DriverInputs field: stamp, odd-length frame_id and clutch.
        auto f = make("chrono_ros_interfaces/msg/DriverInputs");
        f.SetInt("header.stamp.sec", 7);
        f.SetUInt("header.stamp.nanosec", 250000000);
        f.SetString("header.frame_id", "wheel");
        f.SetDouble("steering", -0.75);
        f.SetDouble("throttle", 1);
        f.SetDouble("braking", 0.0625);
        f.SetDouble("clutch", 0.375);
        emit("driver_inputs_full", f);
        auto v = make("chrono_ros_interfaces/msg/ViperDCMotorControl");
        auto& a = v.AppendMessage("driver_commands.steering_list");
        a.SetDouble("angle", 0.1);
        a.SetUInt("wheel_id", 2);
        auto& b = v.AppendMessage("driver_commands.steering_list");
        b.SetDouble("angle", -0.2);
        b.SetUInt("wheel_id", 4);
        v.SetDouble("driver_commands.lifting", 0.3);
        v.SetDouble("stall_torque.torque", 1.5);
        v.SetUInt("stall_torque.wheel_id", 1);
        v.SetDouble("no_load_speed.speed", 2.5);
        v.SetUInt("no_load_speed.wheel_id", 4);
        emit("viper", v);
    }
    return 0;
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_SENSOR \
    -I"$root/src" -I"$build" -isystem "$inc" reference.cpp -o reference
./reference "$iface"
