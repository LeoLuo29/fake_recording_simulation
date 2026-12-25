// fake_recording_simulation: writes a fake Flight recording of a space shot,
// in exactly the format a real one has, for trying the Flight summary and
// its decoding without a vehicle.
//
//   fake_recording_simulation [output.raw] [--rate HZ] [--corrupt-every N]
//
//   output.raw        default output/fake_recording_simulation.raw
//   --rate HZ         telemetry packets per second, default 20
//   --corrupt-every N damage every Nth packet's payload, to exercise the
//                     error counters; default 0, none
//
// Every packet is a HamsterCache, ASN.1-encoded by the generated encoder,
// heatshrink-compressed and framed by TinyTransfer, as the firmware sends
// it; the file is a Recording header and then those packets back to back.
// Replay times them by cycleTimestamp (10 us ticks), so it plays in real
// time. The noise is seeded, so every run writes the same file.
//
// The flight, straight up from the placeholder pad in flight_geodesy.h:
//   TERM (the countdown) 5 s from the first packet, then BURNING for BURN_S with thrust rising as
//   propellant burns, BURNOUT coasting to apogee (~100 km), DROGUE_FIRING
//   and DROGUE_FIRED down to MAIN_DEPLOY_AGL, MAIN_FIRING and MAIN_FIRED to
//   the ground, then LANDED for LANDED_S.
// What the sensors do with it:
//   - integrator: ECEF position, velocity and acceleration along the pad's
//     vertical, and an orientation (flight_attitude.h's convention): a
//     3 degree rail leaning east, a gentle gravity turn with roll spinning
//     up in the burn, a tumble after apogee, nose-low swinging under the
//     drogue, about level under the main, flat on landing. The trajectory
//     stays straight up: the attitude is for the ball and the sensors;
//   - KX134, ADIS, BMI323: that upward specific force turned into the body
//     frame, clipped to each sensor's range; gyros feel the roll rate;
//   - ZED-F9P and Mosaic: lose their fix above 18 km while faster than
//     514 m/s, as GPS receivers must (the COCOM limits);
//   - MS5607: pressure from an exponential atmosphere, held at the
//     sensor's 10 mbar floor above ~39 km, so its altitude sticks there.
// Parachutes open over INFLATION_S rather than at once.
// These are placeholders shaped like a space shot, not the vehicle's
// numbers: change the constants below to match it.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>

#include <QFile>
#include <QFileInfo>
#include <QDir>
#include <QJsonObject>

#include "asnCaches.h"
#include "flight_attitude.h"
#include "flight_geodesy.h"
#include "recording.h"
#include "tinyTransfer.h"

using namespace flight_decoding;

namespace {

    // ---- The flight -------------------------------------------------------
    // No time ARMED: the recording opens on the countdown, TERM_S to launch.
    constexpr double ARMED_S = 0;
    constexpr double TERM_S = 5;
    constexpr double BURN_S = 20;
    // Thrust acceleration, in g, at ignition and at burnout.
    constexpr double THRUST_START_G = 7.5;
    constexpr double THRUST_END_G = 16;
    // Mass over drag area times drag coefficient, kg/m^2: the body, and the
    // body under each parachute.
    constexpr double BODY_BALLISTIC = 5000;
    constexpr double DROGUE_BALLISTIC = 60;
    constexpr double MAIN_BALLISTIC = 4;
    // How long a parachute takes to open fully.
    constexpr double INFLATION_S = 2;
    constexpr double MAIN_DEPLOY_AGL = 300;

    // ---- The attitude (degrees, and degrees a second) ---------------------
    // The rail's tilt and the bearing it leans towards, the nose's tilt at
    // burnout and at apogee: a gentle gravity turn.
    constexpr double RAIL_TILT = 3, RAIL_LEAN = 90;
    constexpr double BURNOUT_TILT = 8, APOGEE_TILT = 12;
    // About how long the coast takes, to spread the tilt over it.
    constexpr double COAST_S = 130;
    // Roll spins up over the burn and dies away in the coast.
    constexpr double BURN_ROLL_RATE = 45, COAST_ROLL_RATE = 10;
    // Under the drogue: tumbles over, settles nose-low and swings, turning.
    constexpr double TUMBLE_S = 15, TUMBLE_TILT = 160, DROGUE_TILT = 120;
    constexpr double DROGUE_TURN_RATE = 10, DROGUE_ROLL_RATE = 15;
    // Under the main: hangs about level and sways; on the ground, lies flat.
    constexpr double MAIN_TILT = 95, MAIN_TURN_RATE = 5, MAIN_ROLL_RATE = 5;
    constexpr double LANDED_TILT = 90;

    // How long the firing states last before the fired ones.
    constexpr double FIRING_S = 1;
    constexpr double LANDED_S = 20;

    // ---- The sensors ------------------------------------------------------
    constexpr double COCOM_SPEED = 514;          // m/s
    constexpr double COCOM_ALTITUDE = 18000;     // m above sea level
    constexpr double BARO_FLOOR_MBAR = 10;
    constexpr double SEA_LEVEL_MBAR = 1013.25;
    constexpr double PRESSURE_SCALE_HEIGHT = 8434;  // m
    constexpr double DENSITY_SCALE_HEIGHT = 8500;   // m
    constexpr double SEA_LEVEL_DENSITY = 1.225;     // kg/m^3
    constexpr double KX134_RANGE = 64 * 9.80665;    // m/s^2
    constexpr double ADIS_RANGE = 40 * 9.80665;
    constexpr double BMI323_RANGE = 16 * 9.80665;

    // ---- Hamster ----------------------------------------------------------
    constexpr double G0 = 9.80665;
    constexpr double EARTH_RADIUS = 6371000;
    constexpr double TICKS_PER_SECOND = 1e5;     // 10 us
    constexpr uint32_t FIRST_TIMESTAMP = 1000000;
    constexpr double STEP_S = 0.002;             // integration step
    constexpr uint16_t FLIGHT_MODE_FLAG = 0x08;  // CycleExecutionFlag::FLIGHT_MODE
    constexpr uint8_t IB_ARMED = 1, IB_RK4 = 3;  // IBState

    enum State : uint8_t {
        STANDBY, ARMED, TERM, BURNING, BURNOUT, DROGUE_FIRING, DROGUE_FIRED,
        MAIN_FIRING, MAIN_FIRED, LANDED };

    double gravity(double height){
        const double r = EARTH_RADIUS / (EARTH_RADIUS + height);
        return G0 * r * r;
    }

    double airDensity(double altitude_asl){
        return SEA_LEVEL_DENSITY * std::exp(-altitude_asl / DENSITY_SCALE_HEIGHT);
    }

    asn_caches_c_source_cache_vec3d_t vec(Vec3 v){ return { v.x, v.y, v.z }; }

    struct Options{
        QString output = "output/fake_recording_simulation.raw";
        double rate_hz = 20;
        int corrupt_every = 0;
    };

    bool parse(int argc, char** argv, Options& options){
        for (int i = 1; i < argc; ++i){
            const std::string arg = argv[i];
            if (arg == "--rate" && i + 1 < argc){
                options.rate_hz = std::atof(argv[++i]);
            }
            else if (arg == "--corrupt-every" && i + 1 < argc){
                options.corrupt_every = std::atoi(argv[++i]);
            }
            else if (!arg.empty() && arg[0] != '-'){
                options.output = QString::fromLocal8Bit(argv[i]);
            }
            else {
                return false;
            }
        }
        return options.rate_hz > 0 && options.rate_hz <= 1000 && options.corrupt_every >= 0;
    }


    // The vehicle, straight up from the pad.
    struct Vehicle{
        State state = ARMED;
        double height = 0;       // m above the pad
        double velocity = 0;     // m/s, up
        double accel = 0;        // m/s^2, kinematic
        double state_since = 0;  // s, mission time the state began
        uint32_t terminal_time = 0, launch_time = 0, burnout_time = 0,
                 drogue_time = 0, main_time = 0, landing_time = 0;
        uint8_t falling_count = 0;
        // Mission time each parachute began to open.
        double drogue_opened = 0, main_opened = 0;
        // Where the nose points and how it is rolled; the roll rate, for
        // the gyros. Degrees, and degrees a second.
        Attitude attitude{ RAIL_TILT, RAIL_LEAN, 0 };
        double roll_rate = 0;
        double tilt_at_main = MAIN_TILT;
    };


    // Moves the attitude on by one step, by flight state. The trajectory
    // stays straight up whatever the attitude: this is for the PFD's ball
    // and the body-frame sensors, not a 6-DOF simulation.
    void steerAttitude(Vehicle& v, double t, double ignition, double dt){
        Attitude& a = v.attitude;
        double turn_rate = 0;
        switch (v.state){
        case BURNING: {
            const double f = (t - ignition) / BURN_S;
            a.tilt_deg = RAIL_TILT + (BURNOUT_TILT - RAIL_TILT) * f;
            v.roll_rate = BURN_ROLL_RATE * f;
            break;
        }
        case BURNOUT: {
            const double since = t - v.state_since;
            a.tilt_deg = BURNOUT_TILT + (APOGEE_TILT - BURNOUT_TILT) * std::min(1.0, since / COAST_S);
            v.roll_rate = COAST_ROLL_RATE + (BURN_ROLL_RATE - COAST_ROLL_RATE) * std::exp(-since / 60);
            break;
        }
        case DROGUE_FIRING:
        case DROGUE_FIRED: {
            const double since = t - v.drogue_opened;
            if (since < TUMBLE_S){
                a.tilt_deg = APOGEE_TILT + (TUMBLE_TILT - APOGEE_TILT) * since / TUMBLE_S;
            } else {
                const double settle = since - TUMBLE_S;
                a.tilt_deg = DROGUE_TILT + (TUMBLE_TILT - DROGUE_TILT) * std::cos(0.4 * settle) * std::exp(-settle / 60)
                           + 8 * std::sin(0.9 * settle);
            }
            turn_rate = DROGUE_TURN_RATE;
            v.roll_rate = DROGUE_ROLL_RATE;
            v.tilt_at_main = a.tilt_deg;
            break;
        }
        case MAIN_FIRING:
        case MAIN_FIRED: {
            const double since = t - v.main_opened;
            a.tilt_deg = MAIN_TILT + (v.tilt_at_main - MAIN_TILT) * std::exp(-since / 3) + 6 * std::sin(0.7 * since);
            turn_rate = MAIN_TURN_RATE;
            v.roll_rate = MAIN_ROLL_RATE;
            break;
        }
        case LANDED:
            a.tilt_deg = LANDED_TILT;
            v.roll_rate = 0;
            break;
        default:   // on the rail
            a.tilt_deg = RAIL_TILT;
            v.roll_rate = 0;
            break;
        }
        a.tilt_deg = std::clamp(a.tilt_deg, 0.0, 180.0);
        a.lean_dir_deg = wrap360(a.lean_dir_deg + turn_rate * dt);
        a.roll_deg = wrap360(a.roll_deg + v.roll_rate * dt);
    }


    // Writes packets to the recording.
    class Writer{
    public:
        Writer(QFile& file, int corrupt_every) : file(file), corrupt_every(corrupt_every){}

        bool write(const asn_caches_c_source_hamster_cache_t& cache){
            const int64_t encoded = asn_caches_c_source_hamster_cache_encode(
                encode_buffer.data(), encode_buffer.size(), &cache);
            if (encoded <= 0){
                std::fprintf(stderr, "Encoding failed: %lld\n", static_cast<long long>(encoded));
                return false;
            }
            ++packet_id;
            auto packet = std::make_unique<TinyTransferUpdatePacket>(
                encode_buffer.data(), static_cast<uint16_t>(encoded), packet_id, no_log, 0, true, false);
            const uint16_t size = packet->serialize(frame_buffer.data());
            // Past the 18-byte header, so the payload checksum catches it.
            if (corrupt_every > 0 && packet_id % corrupt_every == 0 && size > 20){
                frame_buffer[20] ^= 0x5A;
                ++corrupted;
            }
            bytes += size;
            return file.write(reinterpret_cast<const char*>(frame_buffer.data()), size) == size;
        }

        uint32_t packets() const { return packet_id; }
        uint32_t damaged() const { return corrupted; }
        uint64_t written() const { return bytes; }

    private:
        QFile& file;
        int corrupt_every;
        uint32_t packet_id = 0;
        uint32_t corrupted = 0;
        uint64_t bytes = 0;
        char no_log[1] = { 0 };
        std::array<uint8_t, TINY_TRANSFER_UPDATE_MAX_PAYLOAD_LENGTH> encode_buffer{};
        std::array<uint8_t, 18 + TINY_TRANSFER_UPDATE_MAX_PAYLOAD_LENGTH + TINY_TRANSFER_UPDATE_MAX_LOG_LENGTH> frame_buffer{};
    };
}


int main(int argc, char** argv){
    Options options;
    if (!parse(argc, argv, options)){
        std::fprintf(stderr, "usage: fake_recording_simulation [output.raw] [--rate HZ] [--corrupt-every N]\n");
        return 2;
    }

    const QFileInfo info(options.output);
    QDir().mkpath(info.absolutePath());
    QFile file(options.output);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)){
        std::fprintf(stderr, "Could not open %s: %s\n", info.absoluteFilePath().toLocal8Bit().constData(),
                     file.errorString().toLocal8Bit().constData());
        return 2;
    }
    QJsonObject header;
    header["simulated"] = true;
    header["generator"] = "fake_recording_simulation";
    header["profile"] = "space shot";
    header["packet"] = "HamsterCache";
    header["pad_latitude_deg"] = DEFAULT_PAD.latitude_deg;
    header["pad_longitude_deg"] = DEFAULT_PAD.longitude_deg;
    header["pad_altitude_m"] = DEFAULT_PAD.altitude_m;
    header["rate_hz"] = options.rate_hz;
    if (!Recording::writeHeader(file, header)){
        std::fprintf(stderr, "Could not write the header: %s\n", file.errorString().toLocal8Bit().constData());
        return 2;
    }

    std::mt19937 random(2026);
    std::normal_distribution<double> unit_noise(0.0, 1.0);
    auto noise = [&](double sigma){ return sigma * unit_noise(random); };

    const Vec3 up = upAt(DEFAULT_PAD);
    Writer writer(file, options.corrupt_every);
    Vehicle v;
    auto cache = std::make_unique<asn_caches_c_source_hamster_cache_t>();
    Vec3 previous_accel_world{};
    // The state before the last change, as the firmware's prevFsmState.
    uint8_t previous_state = STANDBY;

    const double packet_period = 1.0 / options.rate_hz;
    double next_packet = 0;
    double max_height = 0, max_speed = 0, max_accel = 0;
    uint32_t cycle = 0;

    auto ticks = [](double t){ return FIRST_TIMESTAMP + static_cast<uint32_t>(std::llround(t * TICKS_PER_SECOND)); };
    auto enter = [&](State state, double t){ v.state = state; v.state_since = t; };

    // Mission time: 0 is power on, ARMED; ignition is at ARMED_S + TERM_S.
    const double ignition = ARMED_S + TERM_S;
    double landed_at = -1;
    for (double t = 0; landed_at < 0 || t < landed_at + LANDED_S; t += STEP_S){
        const uint32_t now = ticks(t);

        // ---- The state machine, as the firmware's would move ----
        if (v.state == ARMED && t >= ARMED_S){
            enter(TERM, t);
            v.terminal_time = now;
        }
        else if (v.state == TERM && t >= ignition){
            enter(BURNING, t);
            v.launch_time = now;
        }
        else if (v.state == BURNING && t >= ignition + BURN_S){
            enter(BURNOUT, t);
            v.burnout_time = now;
        }
        else if (v.state == BURNOUT && v.velocity <= 0){
            enter(DROGUE_FIRING, t);
            v.drogue_time = now;
            v.drogue_opened = t;
        }
        else if (v.state == DROGUE_FIRING && t >= v.state_since + FIRING_S){
            enter(DROGUE_FIRED, t);
        }
        else if (v.state == DROGUE_FIRED && v.height <= MAIN_DEPLOY_AGL){
            enter(MAIN_FIRING, t);
            v.main_time = now;
            v.main_opened = t;
        }
        else if (v.state == MAIN_FIRING && t >= v.state_since + FIRING_S){
            enter(MAIN_FIRED, t);
        }

        // ---- The physics: thrust, drag and gravity, straight up ----
        if (v.state >= BURNING && v.state != LANDED){
            double thrust = 0;
            if (v.state == BURNING){
                const double burnt = (t - ignition) / BURN_S;
                thrust = G0 * (THRUST_START_G + (THRUST_END_G - THRUST_START_G) * burnt);
            }
            // A parachute opens over INFLATION_S, from the ballistic
            // coefficient before it to its own, evenly in the logarithm.
            auto opening = [&](double before, double after, double since){
                const double f = std::clamp((t - since) / INFLATION_S, 0.0, 1.0);
                return before * std::pow(after / before, f);
            };
            double ballistic = BODY_BALLISTIC;
            if (v.state >= MAIN_FIRING)
                ballistic = opening(DROGUE_BALLISTIC, MAIN_BALLISTIC, v.main_opened);
            else if (v.state >= DROGUE_FIRING)
                ballistic = opening(BODY_BALLISTIC, DROGUE_BALLISTIC, v.drogue_opened);
            const double rho = airDensity(DEFAULT_PAD.altitude_m + v.height);
            const double drag = -std::copysign(0.5 * rho * v.velocity * v.velocity / ballistic, v.velocity);
            v.accel = thrust + drag - gravity(v.height);
            v.velocity += v.accel * STEP_S;
            v.height += v.velocity * STEP_S;
            if (v.height <= 0 && v.state >= DROGUE_FIRING){
                v.height = 0;
                v.velocity = 0;
                v.accel = 0;
                enter(LANDED, t);
                v.landing_time = now;
                landed_at = t;
            }
        }
        steerAttitude(v, t, ignition, STEP_S);
        max_height = std::max(max_height, v.height);
        max_speed = std::max(max_speed, std::abs(v.velocity));
        max_accel = std::max(max_accel, std::abs(v.accel));

        if (t + 1e-9 < next_packet){
            continue;
        }
        next_packet += packet_period;

        // ---- One packet: what every sensor would say now ----
        ++cycle;
        auto& c = *cache;
        c = {};
        const double altitude_asl = DEFAULT_PAD.altitude_m + v.height;
        const double specific_force = v.accel + gravity(v.height);   // what an accelerometer feels
        // The attitude as the integrator gives it, and that force as the
        // body-frame sensors feel it: straight up, turned into the body.
        const Quat attitude = quaternionOf(v.attitude, DEFAULT_PAD);
        const Quat to_body{ attitude.w, -attitude.x, -attitude.y, -attitude.z };
        const Vec3 force_body = rotate(to_body, up * specific_force);
        // Roll is clockwise seen from above the nose: negative about +x.
        const double roll_rate = -v.roll_rate * DEG;
        auto sensed = [&](double sigma, double range){
            return asn_caches_c_source_cache_vec3d_t{
                std::clamp(force_body.x + noise(sigma), -range, range),
                std::clamp(force_body.y + noise(sigma), -range, range),
                std::clamp(force_body.z + noise(sigma), -range, range) };
        };
        const bool gps_fix = !(altitude_asl > COCOM_ALTITUDE && std::abs(v.velocity) > COCOM_SPEED);

        c.cycleCounter = cycle;
        c.cycleTimestamp = now;
        c.cycleExecutionFlags = FLIGHT_MODE_FLAG;

        c.zedF9P.latitude = DEFAULT_PAD.latitude_deg;
        c.zedF9P.longitude = DEFAULT_PAD.longitude_deg;
        c.zedF9P.numSatellites = gps_fix ? 14 : 3;
        c.zedF9P.fixQuality = gps_fix ? 3 : 0;
        if (gps_fix){
            c.zedF9P.altitude = static_cast<float>(altitude_asl + noise(1.5));
            c.zedF9P.upVelocity = static_cast<float>(v.velocity + noise(0.15));
            c.zedF9P.eastVelocity = static_cast<float>(noise(0.1));
            c.zedF9P.northVelocity = static_cast<float>(noise(0.1));
            c.zedF9P.sAcc = 0.3f;
        }
        c.zedF9P.timestamp = now;

        const bool firing = v.state == DROGUE_FIRING || v.state == MAIN_FIRING;
        c.ina226 = { 0.12f, 3.30f, 0.35f, 5.02f, firing ? 3.1f : 0.0f, 7.4f, now };
        c.lm75 = { static_cast<float>(28 + t * 0.004), now };

        const double pressure = std::max(BARO_FLOOR_MBAR,
            SEA_LEVEL_MBAR * std::exp(-altitude_asl / PRESSURE_SCALE_HEIGHT) * (1 + noise(0.0003)));
        c.ms5607.pressure = static_cast<float>(pressure);
        c.ms5607.temperature = static_cast<float>(25 + noise(0.05));
        c.ms5607.altitude = static_cast<float>(-PRESSURE_SCALE_HEIGHT * std::log(pressure / SEA_LEVEL_MBAR));
        c.ms5607.ms5607RawTemp = 8000000;
        c.ms5607.ms5607RawPressure = static_cast<uint32_t>(pressure * 1000);
        c.ms5607.timestamp = now;

        c.bq34z = { 800, static_cast<uint16_t>(7800 - t * 0.2), 95, now };

        c.kx134.accel = sensed(0.05, KX134_RANGE);
        c.kx134.timestamp = now;

        auto& in = c.integrator;
        in.cycleCounter = cycle;
        in.cycleTimestamp = now;
        in.adis.accel = sensed(0.02, ADIS_RANGE);
        in.adis.gyro = { roll_rate + noise(0.001), noise(0.001), noise(0.001) };
        in.adis.timestamp = now;
        in.bmi323.accel = sensed(0.03, BMI323_RANGE);
        in.bmi323.gyro = { roll_rate + noise(0.002), noise(0.002), noise(0.002) };
        in.bmi323.timestamp = now;
        in.iam.gyro = { roll_rate + noise(0.002), noise(0.002), noise(0.002) };
        in.iam.timestamp = now;
        in.kx134 = c.kx134;
        const double force = std::abs(specific_force);
        in.sensorAccelFiltered = { force, force, force, force };
        in.positionWorld = vec(toEcef({ DEFAULT_PAD.latitude_deg, DEFAULT_PAD.longitude_deg, altitude_asl }));
        in.velocityWorld = vec(up * v.velocity);
        const Vec3 accel_world = up * v.accel;
        in.accelWorld = vec(accel_world);
        in.prevAccelWorld = vec(previous_accel_world);
        previous_accel_world = accel_world;
        in.orientation = { attitude.w, attitude.x, attitude.y, attitude.z };
        in.launchTimestamp = v.launch_time;
        in.prevGyroTime = now;
        in.prevAccelTime = now;
        in.flashLogWritePtr = static_cast<uint32_t>(writer.written());
        in.integratorState = v.state >= BURNING ? IB_RK4 : IB_ARMED;
        in.algorithmState = v.state >= BURNING ? 1 : 0;

        auto& gps = c.gpsBoard;
        gps.mosaic.latitude = DEFAULT_PAD.latitude_deg;
        gps.mosaic.longitude = DEFAULT_PAD.longitude_deg;
        gps.mosaic.numSatellites = gps_fix ? 18 : 4;
        gps.mosaic.fix = gps_fix ? 4 : 0;
        gps.mosaic.valid = gps_fix ? 1 : 0;
        if (gps_fix) gps.mosaic.altitude = altitude_asl + noise(2.0);
        gps.mosaic.timestamp = now;
        gps.rockblock.timestamp = now;
        gps.cycleCounter = cycle;
        gps.cycleTimestamp = now;

        c.terminalTime = v.terminal_time;
        c.launchTime = v.launch_time;
        c.zeroAccelTime = v.burnout_time;
        c.drogueFiredTime = v.drogue_time;
        c.mainFiredTime = v.main_time;
        c.landingTime = v.landing_time;
        c.flashLogWritePtr = static_cast<uint32_t>(writer.written());
        c.prevFsmState = previous_state;
        c.fsmState = v.state;
        if (v.state != previous_state) previous_state = v.state;
        if (v.velocity < 0 && v.falling_count < 255) ++v.falling_count;
        if (v.velocity >= 0) v.falling_count = 0;
        c.altitudeFallingCount = v.falling_count;

        if (!writer.write(c)){
            std::fprintf(stderr, "Could not write packet %u: %s\n", writer.packets(),
                         file.errorString().toLocal8Bit().constData());
            return 2;
        }
    }
    file.close();

    std::printf("Wrote %s\n", info.absoluteFilePath().toLocal8Bit().constData());
    std::printf("  %u packets at %.0f Hz, %llu bytes", writer.packets(), options.rate_hz,
                static_cast<unsigned long long>(writer.written()));
    if (writer.damaged() > 0) std::printf(", %u damaged", writer.damaged());
    std::printf("\n  apogee %.1f km, top speed %.0f m/s, peak acceleration %.1f g, landed at T+%.0f s\n",
                max_height / 1000, max_speed, max_accel / G0, landed_at - ignition);
    return 0;
}
