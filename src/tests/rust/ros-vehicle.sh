#!/usr/bin/env bash
# bash ros-vehicle.sh BUILD OUT. Compile handler clocks, CDR codec, LaserScan
# field writes, driver callbacks and clamping without ROS middleware or OptiX.
# Rows: case,step,time,dt,online,ready,commands,scan ticks,driver ticks,
# applied steering,throttle,braking, then encapsulated LaserScan CDR bytes.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
ros=$root/src/chrono_ros
sensor=$ros/handlers/sensor
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ros-vehicle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
file=$tmp/reference.cpp
cat > "$file" <<'CPP'
#include "chrono_ros/ChROSHandler.h"
#include "chrono_ros/core/ChROSMessageCodec.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace chrono::ros {
// Expose only the manager's clock call in this middleware-free harness.
class ChROSManager {
  public:
    static void Advance(ChROSHandler& h, double t, double dt) { h.Advance(t, dt); }
};
}
#include "chrono_ros/core/ChROSQoSSpec.h"
using namespace chrono::ros;
using namespace chrono::ros::core;

std::shared_ptr<Schema> scan_schema() {
    using K=FieldKind;
    using A=ArrayKind;
    auto s=std::make_shared<Schema>();
    auto t=s->AddType("builtin_interfaces/msg/Time");
    s->AddField(t, {"sec", K::Int32, A::None, 0, -1});
    s->AddField(t, {"nanosec", K::UInt32, A::None, 0, -1});
    auto h=s->AddType("std_msgs/msg/Header");
    s->AddField(h, {"stamp", K::Message, A::None, 0, t});
    s->AddField(h, {"frame_id", K::String, A::None, 0, -1});
    auto l=s->AddType("sensor_msgs/msg/LaserScan");
    s->AddField(l, {"header",K::Message,A::None,0,h});
    for (auto name : {"angle_min","angle_max","angle_increment","time_increment","scan_time","range_min","range_max"})
        s->AddField(l, {name,K::Float32,A::None,0,-1});
    for (auto name : {"ranges","intensities"})
        s->AddField(l, {name,K::Float32,A::UnboundedSequence,0,-1});
    s->Finalize(l);
    return s;
}

struct PixelDI { float range, intensity; };
struct Scan : ChROSHandler {
    Scan(int id) : ChROSHandler(id ? 0 : 100), name(id ? "μ" : "front/lidar") {}
    bool Initialize(ChROSBridge&) override { return true; }
    std::vector<uint8_t> bytes;
    unsigned m_width = 5;
    PixelDI samples[1024]{};
    bool online, ready;
    std::string name;
    std::string GetName() const {return name;}
    double window = 0;
    double acquisition = -1;
    double GetCollectionWindow() const {return window;}
    float GetHFOV() const {return 2.3f;}
    double GetUpdateRate() const {return 200.;} // sensor rate, not the handler rate
    float GetMaxDistance() const {return 80.5f;}
    void Tick(double time) override {
        if (!online || !ready) return;
        auto m_lidar=this;
        struct {double TimeStamp;} frame{acquisition < 0 ? time : acquisition};
        auto buffer=&frame;
        MessageBuilder msg(scan_schema());
CPP
sed -n '/void ChROSLidarHandler::TickLaserScan/,/^}/{
    /const unsigned int width =/,/const float hfov =/{
        s/buffer->Width/m_width/
        p
    }
    /msg.SetString/,/msg.SetBlob("intensities"/{
        s/const PixelDI\* di = buffer->Buffer.get();/const PixelDI* di = samples;/
        p
    }
}' "$sensor/ChROSLidarHandler.cpp" >> "$file"
cat >> "$file" <<'CPP'
        msg.SerializeTo(bytes);
    }
};

struct ChDriver {
    double m_steering=0, m_throttle=0, m_braking=0;
    void SetSteering(double);
    void SetThrottle(double);
    void SetBraking(double);
};
template<typename T>
CPP
sed -n '/^T ChClamp(/,/^}/p' "$root/src/chrono/utils/ChUtils.h" >> "$file"
sed -n '/^void ChDriver::SetSteering(/,/^void ChDriver::SetClutch(/{ /SetClutch/!p; }' \
    "$root/src/chrono_vehicle/ChDriver.cpp" >> "$file"
driver=$ros/handlers/vehicle/ChROSDriverInputsHandler.cpp
cat >> "$file" <<'CPP'
struct Controls : ChROSHandler {
    Controls(int id) : ChROSHandler(id ? 0 : 75) {}
    bool Initialize(ChROSBridge&) override { return true; }
    ChDriver output;
    double m_steering=0, m_throttle=0, m_braking=0;
    void Receive(double steering, double throttle, double braking) {
        // Only the three callback fields are needed. Use a local schema in
        // arbitrary order, without assuming an external driver IDL layout.
        auto schema=std::make_shared<Schema>();
        auto id=schema->AddType("test/msg/Controls");
        for(auto name: {"throttle","steering","braking"})
            schema->AddField(id,{name,FieldKind::Float64,ArrayKind::None,0,-1});
        schema->Finalize(id);
        MessageBuilder writer(schema);
        writer.SetDouble("steering", steering);
        writer.SetDouble("throttle", throttle);
        writer.SetDouble("braking", braking);
        std::vector<uint8_t> bytes;
        writer.SerializeTo(bytes);
        MessageReader msg(schema,bytes.data(),bytes.size());
CPP
sed -n '/m_steering = msg.GetDouble/,/m_braking = msg.GetDouble/p' "$driver" >> "$file"
cat >> "$file" <<'CPP'
    }
    void Tick(double time) override {
        auto m_driver=&output;
CPP
sed -n '/m_driver->SetSteering/,/m_driver->SetBraking/p' "$driver" >> "$file"
cat >> "$file" <<'CPP'
    }
};

int main() {
    if (QoSSpec::SensorData().depth!=5) return 1;
    Scan retained(1);
    retained.online = retained.ready = true;
    retained.acquisition = 1.0;
    retained.window = 0.0625;
    for (double time : {1.10, 1.11}) {
        retained.bytes.clear();
        retained.Tick(time);
        MessageReader msg(scan_schema(), retained.bytes.data(), retained.bytes.size());
        if (msg.GetUInt("header.stamp.sec") || msg.GetUInt("header.stamp.nanosec") != 937500000) return 7;
    }
    // Reconstruct each ray from the decoded scan and compare to the point-cloud kernel.
    for (unsigned n : {0, 1, 2, 3, 1024}) {
        Scan scan(1);
        scan.online = scan.ready = true;
        scan.m_width = n;
        scan.Tick(2.5);
        if (!n) {
            if (!scan.bytes.empty()) return 2;
            continue;
        }
        MessageReader reader(scan_schema(), scan.bytes.data(), scan.bytes.size());
        const double start = reader.GetDouble("angle_min");
        const double end = reader.GetDouble("angle_max");
        const double step = reader.GetDouble("angle_increment");
        if (reader.GetCount("ranges") != n || reader.GetCount("intensities") != n) return 3;
        if (!(std::abs(start + (n - 1) * step - end) < 5e-7)) return 4;
        if (n == 1 && (step != 0 || start != end)) return 5;
        for (unsigned i = 0; i < n; ++i) {
            float ray = (float(i) / std::max(1u, n - 1)) * scan.GetHFOV() - scan.GetHFOV() / 2.f;
            if (!(std::abs(start + i * step - ray) < 5e-7)) return 6;
        }
    }
    std::cout<<std::setprecision(17);
    for(int id:{0,1}) {
        Scan scan(id);
        Controls driver(id);
        double t=id ? 0.9969999998 : 0.;
        for(int i=1;i<=24;++i) {
            double dt=i%4==0 ? .018 : .003;
            t+=dt;
            scan.online=i<=12 || i>=16;
            scan.ready=i!=2 && i!=4;
            for(unsigned j=0;j<scan.m_width;++j)
                scan.samples[j]={j ? float(.1*i+.25*j) : 0.f, float(j)/8};
            int commands=i%5==0 ? 2 : (i%3==0 ? 1 : 0);
            for(int k=0;k<commands;++k)
                driver.Receive((i-12)*.125+k, (i%6)*.25-k, (i%4)*.5-k);
            scan.bytes.clear();
            ChROSManager::Advance(driver,t,dt);
            ChROSManager::Advance(scan,t,dt);
            auto& x=driver.output;
            std::cout<<id<<','<<i<<','<<t<<','<<dt<<','<<scan.online<<','<<scan.ready<<','<<commands
                     <<','<<scan.GetTickCount()<<','<<driver.GetTickCount()<<','<<x.m_steering
                     <<','<<x.m_throttle<<','<<x.m_braking;
            for(auto b:scan.bytes) std::cout<<','<<static_cast<unsigned>(b);
            std::cout<<'\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -I"$root/src" -I"$build" "$file" "$ros/ChROSHandler.cpp" \
    "$ros/core/ChROSSchema.cpp" "$ros/core/ChROSMessageCodec.cpp" "$ros/core/ChROSCdr.cpp" -o "$tmp/reference"
"$tmp/reference" > "$out/ros-vehicle.csv"
