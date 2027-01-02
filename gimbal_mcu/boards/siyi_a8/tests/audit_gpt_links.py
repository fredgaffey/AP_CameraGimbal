"""Offline A8 interoperability checks. Run with nice -n 10 python3 -B <this file>.

Requires clang and ArduPilot's generated SITL MAVLink headers. Uses the real
A8 profile, MCU Link, Pointing and synthetic plant, with simulated arming and
one configured vehicle. No serial devices, sockets or firmware image.
"""
import ctypes
import os
import re
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[4]
AP = Path(os.environ.get("ARDUPILOT", "/home/fred/AP/ardupilot"))
HEADERS = AP / "build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0"

CPP = r"""
#include <algorithm>
#include <cstdio>
#include <cmath>
#include "boards/siyi_a8/board_profile.h"
#include "protocols/adapter.h"
#include "protocols/link.h"
#include "protocols/a8_units.h"
#include "sim/gimbal_plant.h"
#include "apcam/gimbal_transform.h"
#include <ardupilotmega/mavlink.h>

using namespace Gimbal;
namespace P = Gimbal::Protocol;
constexpr double deg = M_PI / 180;
static int errors;
static void check(bool ok, const char *what) {
    printf("%s %s\n", ok ? "PASS" : "FAIL", what);
    errors += !ok;
}

static void deliver(P::Link &link, const mavlink_message_t &msg, uint64_t us) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const unsigned n = mavlink_msg_to_send_buffer(buf, &msg);
    for (unsigned i = 0; i < n; ++i) link.receive_external(buf[i], us);
}

static void aircraft(P::Link &link, uint64_t us, uint8_t component, uint8_t landed) {
    const float q[] = {1,0,0,0};
    mavlink_message_t m{};
    mavlink_msg_autopilot_state_for_gimbal_device_pack(1,1,&m,1,component,us,q,0,
        0,0,0,0,0,1,landed,0);
    deliver(link,m,us);
}

static P::Config config() {
    P::Config c;
    c.system_id = 1;
    c.stabilised = true;
    for (int i=0; i<3; ++i) {
        c.angle_min_rad[i] = Siyi_A8::board_profile.axis[i].min_rad;
        c.angle_max_rad[i] = Siyi_A8::board_profile.axis[i].max_rad;
    }
    return c;
}

// Use the camera's own conversion and ArduPilot's single-precision quaternion.
@CAMERA@

// Only the in-memory MCU route. The camera encoder runs unchanged.
enum { ROUTE_MCU };
struct route { int kind=ROUTE_MCU; };
struct ca_mavlink_server {
    uint8_t system_id=1, autopilot_system_id=1, autopilot_component_id=1;
    uint8_t camera_component_id=100, gimbal_component_id=154;
    mavlink_status_t encode_status{};
    P::Link link{config()};
};
static int send_message(ca_mavlink_server *server, const route *, mavlink_message_t *m) {
    uint8_t packet[MAVLINK_MAX_PACKET_LEN], frame[P::A8_FRAME_MAX];
    auto n=mavlink_msg_to_send_buffer(packet,m);
    auto size=P::build_a8(frame,sizeof frame,0x0A,1,0x35,packet,n);
    if (!size) return -1;
    std::swap(frame[7],frame[8]); // camera to MCU
    P::put_u16(frame+size-2,P::crc16_xmodem(frame,size-2));
    for (size_t i=0;i<size;++i) server->link.receive_camera(frame[i],100000);
    return 0;
}
@REQUEST@
static void interval_request() {
    ca_mavlink_server camera;
    route uart;
    request_interval(&camera,&uart,286,@INTERVAL@);
    uint8_t wire[128];
    auto n=camera.link.pull_external(wire,sizeof wire,100000);
    mavlink_status_t status{};
    mavlink_message_t m{};
    unsigned complete=0;
    for (size_t i=0;i<n;++i) complete+=mavlink_parse_char(0,wire[i],&m,&status);
    mavlink_command_long_t c{};
    mavlink_msg_command_long_decode(&m,&c);
    check(complete==1 && m.msgid==76 && m.compid==100 && c.command==511 &&
          c.target_system==1 && c.target_component==1 && c.param1==286 &&
          c.param2==@INTERVAL@ && c.param3==0,"camera interval relayed on external UART");
    printf("relayed msg=%g interval=%g us\n",c.param1,c.param2);
}

struct APQuaternion {
    float q1,q2,q3,q4;
    void from_euler(float roll, float pitch, float yaw) {
        @AP@
    }
};
static void target(P::Link &link, uint64_t us, double pitch, double yaw, bool lock) {
    APQuaternion a;
    a.from_euler(0, pitch*deg, yaw*deg);
    float q[] = {a.q1,a.q2,a.q3,a.q4};
    mavlink_message_t m{};
    mavlink_msg_gimbal_device_set_attitude_pack(1,1,&m,1,154,lock?28:0,q,NAN,NAN,NAN);
    deliver(link,m,us);
}

static void angles(double pitch, double yaw) {
    APQuaternion a;
    a.from_euler(0, pitch*deg, yaw*deg);
    float q[] = {a.q1,a.q2,a.q3,a.q4}, r,p,y;
    quaternion_to_euler(q,&r,&p,&y);
    P::Link link(config());
    target(link,100000,pitch,yaw,false);
    P::Motion_Command c{};
    check(link.take_command(100000,c) && c.motion==P::Motion::ANGLE &&
          c.earth_axes==3 && fabs(c.angle_rad[2]/deg-yaw)<0.1 &&
          fabs(c.angle_rad[1]/deg-pitch)<0.1, "direct MCU angle");
    printf("requested pitch/yaw %.1f/%.1f camera %.3f/%.3f MCU %.3f/%.3f\n",
           pitch,yaw,p/deg,y/deg,c.angle_rad[1]/deg,c.angle_rad[2]/deg);
    check(fabs(p/deg-pitch)<0.1 && fabs(y/deg-yaw)<0.1,"camera angle with roll discarded");
}

static void feedback(bool inverted) {
    P::Status s{};
    s.mounting = inverted ? P::Mounting::INVERTED : P::Mounting::UPRIGHT;
    s.angle_rad[0]=0; s.angle_rad[1]=-15*deg; s.angle_rad[2]=30*deg;
    uint8_t buf[12]{};
    for (bool sdk : {false,true}) {
        bool ok = sdk ? P::sdk_pose(s,buf) : P::private_pose(s,buf);
        float v[] = {P::get_i16(buf+4)*0.1f,P::get_i16(buf+2)*0.1f,P::get_i16(buf)*0.1f};
        if (sdk && inverted) {
            // AP_Mount_Siyi::get_attitude_quaternion uses this 312 triple directly.
            double dot=sin(v[1]*deg)*sin(-15*deg)+cos(v[1]*deg)*cos(-15*deg)*cos((-v[2]-30)*deg);
            printf("inverted SDK, AP roll/pitch/yaw %.1f %.1f %.1f, view error %.2f deg\n",
                   v[0],v[1],-v[2],acos(std::clamp(dot,-1.,1.))/deg);
            check(ok && dot>cos(0.1*deg),"AP SIYI reported orientation");
        }
        apcam_transform(sdk ? &apcam_feedback[inverted] : &apcam_private_feedback[inverted],v,v,false);
        check(ok && fabs(v[0])<0.1 && fabs(v[1]+15)<0.1 && fabs(v[2]-30)<0.1,
              sdk ? "camera SDK feedback" : "camera private feedback");
    }
}

static void flight(bool inverted, bool camera_interval) {
    Sim::Gimbal_Plant plant({});
    Sim::Base_Motion base{};
    if (inverted) base.angle_rad[ROLL]=M_PI;
    plant.set_base(base);
    P::Link link(config());
    Pointing pointing;
    Output out{};
    if (!pointing.init(Siyi_A8::board_profile,Siyi_A8::board_gains,
                       Sim::Gimbal_Plant::controller_config(4000))) {
        check(false,"profile"); return;
    }
    // 4 kHz plant, 1 kHz protocol service, 10 Hz angle refresh.
    // Start at 50 Hz and model the camera's 100000 us interval from t=7s.
    unsigned no_heading=0, issued=0, received=0;
    P::Reporter reporter;
    P::Status status{};
    constexpr unsigned interval = @INTERVAL@;
    static_assert(interval%250==0);
    for (unsigned i=1; i<=48000; ++i) {
        uint64_t us=i*250ULL;
        float v[3];
        for (int k=0;k<3;++k) v[k]=Pointing::q_voltage(k,out.axis[k].voltage_v);
        plant.step(v,base);
        if (i==41) check(pointing.arm(Source::VEHICLE),"simulated arm");
        if (i%(i<=28000 || !camera_interval ? 80 : interval/250)==1) {
            aircraft(link,us,0,0);
            received += link.attitude().receipt_us==us;
        }
        if (i>16000 && i%400==1) {
            if (inverted) target(link,us,-60,0,false);
            else target(link,us,0,i<=36000 ? 15 : 40,true);
            ++issued;
        }
        Pointing_Input in{};
        in.time_us=us; in.imu=plant.imu(); in.imu_valid=true;
        in.encoder=plant.encoder(); in.calibrated_axes=ALL_AXES;
        in.aircraft=P::aircraft_attitude(link.attitude());
        P::Motion_Command motion{};
        bool sent=i%4==2 && link.take_command(us,motion);
        Command c=P::controller_command(motion);
        pointing.step(in,sent ? &c : nullptr,out);
        no_heading += out.command_result==Command_Result::NO_HEADING;
        if (i%4==2) {
            status=reporter.report(us,Sample{},sent ? &c : nullptr,out,P::Mounting::UNKNOWN);
            P::add_pointing(pointing.status(),us,status);
            link.update(us,status);
            uint8_t buf[256];
            while (link.pull_external(buf,sizeof buf,us)) {}
            while (link.pull_camera(buf,sizeof buf,us)) {}
        }
        if (i==28000 || i==36000 || i==48000) {
            const auto &s=pointing.status();
            printf("inverted=%d t=%u issued=%u attitude samples=%u NO_HEADING=%u "
                   "heading_valid=%d pitch=%.2f yaw=%.2f limited=%u faults=%u\n",
                   inverted,i/4000,issued,received,no_heading,s.heading_valid,
                   s.angle_rad[1]/deg,s.angle_rad[2]/deg,s.limited_axes,out.fault_bits);
            check(out.state==State::ACTIVE && !out.fault_bits && s.aligned &&
                  out.enabled_axes==ALL_AXES && issued>0 && received>0 &&
                  s.mount==(inverted ? Mount::INVERTED : Mount::UPRIGHT),"active aligned controller with targets");
            if (i==28000 && !inverted)
                check(s.heading_valid && !no_heading && fabs(s.angle_rad[2]/deg-15)<1,"50 Hz heading");
            if (i==48000) {
                mavlink_message_t report{};
                report.len=P::ATTITUDE_STATUS_SIZE;
                P::encode_attitude_status(reinterpret_cast<uint8_t *>(report.payload64),status,12000);
                printf("MAVLink 285 failure flags=%u\n",
                       mavlink_msg_gimbal_device_attitude_status_get_failure_flags(&report));
                if (inverted) {
                    mavlink_message_t info{};
                    info.len=P::DEVICE_INFORMATION_SIZE;
                    P::encode_information(reinterpret_cast<uint8_t *>(info.payload64),config(),12000);
                    double low=mavlink_msg_gimbal_device_information_get_pitch_min(&info)/deg;
                    double high=mavlink_msg_gimbal_device_information_get_pitch_max(&info)/deg;
                    printf("advertised pitch [%.2f,%.2f], measured joint %.2f\n",
                           low,high,plant.joint_rad()[PITCH]/deg);
                    check(!no_heading && (low>-60 || fabs(s.angle_rad[1]/deg+60)<1),
                          "inverted travel agrees with advertised range");
                } else {
                    check(s.heading_valid && !no_heading && fabs(s.angle_rad[2]/deg-40)<1,
                          camera_interval ? "heading after camera interval" : "heading at unchanged 50 Hz");
                }
            }
            issued=received=no_heading=0;
        }
    }
}

extern "C" int audit() {
    errors=0;
    interval_request();
    P::Link link(config());
    aircraft(link,100000,0,0);
    check(link.attitude().receipt_us==100000,"AP default vehicle attitude");
    aircraft(link,120000,154,0);
    check(link.attitude().receipt_us==120000,"component-addressed vehicle attitude");
    aircraft(link,140000,0,MAV_LANDED_STATE_IN_AIR);
    check(link.attitude().receipt_us==140000 && link.external_rx().frames==3,"in-air vehicle attitude");
    feedback(false); feedback(true);
    angles(-45,60); angles(-90,60);
    flight(false,false); flight(false,true); flight(true,false);
    return errors;
}
"""


def main():
    server = (ROOT / "camera_app/src/protocol/mavlink_server.cpp").read_text()
    start = server.index("static void quaternion_to_euler(")
    camera = server[start:server.index("\n}", start)+2]
    start = server.index("static int request_interval(")
    request = server[start:server.index("\n}", start)+2]
    quat = (AP / "libraries/AP_Math/quaternion.cpp").read_text()
    start = quat.index("{", quat.index("::from_euler(T roll, T pitch, T yaw)"))+1
    body = quat[start:quat.index("\n}", start)].replace("const T ", "const float ")
    body = body.replace("cosF(", "cosf(").replace("sinF(", "sinf(")
    interval = re.search(r"{MAVLINK_MSG_ID_AUTOPILOT_STATE_FOR_GIMBAL_DEVICE, (\d+)U}", server)[1]
    mcu = ROOT / "gimbal_mcu"
    core = ("kinematics imu estimator sensor_guard vehicle_aid stabiliser "
            "controller monitor pid_voltage profile trajectory pointing").split()
    with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
        d = Path(tmp)
        probe = d / "check.cpp"
        probe.write_text(CPP.replace("@REQUEST@", request).replace("@INTERVAL@", interval).replace("@CAMERA@", camera).replace("@AP@", body))
        files = [mcu / "axis_pid.c", mcu / "boards/siyi_a8/board_profile.cpp",
                 mcu / "sim/gimbal_plant.cpp", probe]
        files += [mcu / "core" / (name + ".cpp") for name in core]
        files += [mcu / "protocols" / (name + ".cpp") for name in
                  ("link", "a8_units", "frames", "wire", "mavlink_device")]
        objects = []
        for source in files:
            obj = d / (source.stem + ".o")
            objects.append(obj)
            subprocess.run(["/usr/bin/clang", "-fintegrated-cc1", "-c", "-O1", "-fPIC",
                            "-std=c11" if source.suffix == ".c" else "-std=gnu++17",
                            "-DGIMBAL_ALGORITHM_PID_VOLTAGE", "-DAPCAM_TARGET=APCAM_TARGET_A8",
                            "-I", ROOT / "include", "-I", mcu, "-isystem", HEADERS,
                            source, "-o", obj], check=True, env=dict(os.environ, TMPDIR=tmp))
        lib = d / "check.so"
        subprocess.run(["/usr/bin/ld", "-shared", *objects, "-o", lib], check=True)
        ctypes.CDLL("libstdc++.so.6", mode=ctypes.RTLD_GLOBAL)
        return ctypes.CDLL(str(lib)).audit()


if __name__ == "__main__":
    raise SystemExit(main())
