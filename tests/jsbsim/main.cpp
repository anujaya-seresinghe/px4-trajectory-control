/**
 * Replaces the main.cpp of PX4's JSBSim bridge: the same loop, plus
 *  - wind, set while running through /tmp/wind_cmd: "<speed m/s> <from deg> <gust m/s> <turbulence W20 m/s>"
 *      gusts: 1-cosine, 5 s long, every 20 s, in the wind direction
 *      turbulence: JSBSim's MIL-F-8785C (Tustin) model; W20 is the wind at 20 ft, 7.7 = light, 15.4 = moderate
 *  - the true state at 50 Hz in /log/truth.csv
 *  - real-time pacing
 */
#include "jsbsim_bridge.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <thread>

namespace {
constexpr double kFt = 0.3048;
constexpr double kDt = 0.004;  // the bridge's step
constexpr double kRamp = 5.0;  // [s] a new steady wind is blended in over this time
constexpr double kGustPeriod = 20.0;
constexpr double kGustLength = 5.0;

struct Wind {
  double speed{0}, from{0}, gust{0}, w20{0};
};

class WindControl {
 public:
  explicit WindControl(JSBSim::FGFDMExec &fdm) : _fdm(fdm) {}

  void update(double t) {
    Wind w;
    std::ifstream file("/tmp/wind_cmd");
    if (file >> w.speed >> w.from >> w.gust >> w.w20) {
      if (w.speed != _cmd.speed || w.from != _cmd.from || w.gust != _cmd.gust || w.w20 != _cmd.w20) {
        _cmd = w;
        _t0 = t;
        _start_n = _n;
        _start_e = _e;
        _fdm.SetPropertyValue("atmosphere/turbulence/milspec/windspeed_at_20ft_AGL-fps", w.w20 / kFt);
        _fdm.SetPropertyValue("atmosphere/turbulence/milspec/severity", w.w20 > 10 ? 4 : 3);
        _fdm.SetPropertyValue("atmosphere/turb-type", w.w20 > 0 ? 4 : 0);
      }
    }
    // JSBSim's wind vector is the direction the air moves to
    const double to_n = -std::cos(_cmd.from * M_PI / 180), to_e = -std::sin(_cmd.from * M_PI / 180);
    const double since = t - _t0;
    const double blend = std::min(1.0, since / kRamp);
    _n = _start_n + (_cmd.speed * to_n - _start_n) * blend;
    _e = _start_e + (_cmd.speed * to_e - _start_e) * blend;
    double gust = 0;
    if (since > kRamp) {
      const double phase = std::fmod(since - kRamp, kGustPeriod);
      if (phase < kGustLength) gust = 0.5 * _cmd.gust * (1 - std::cos(2 * M_PI * phase / kGustLength));
    }
    _fdm.SetPropertyValue("atmosphere/wind-north-fps", _n / kFt);
    _fdm.SetPropertyValue("atmosphere/wind-east-fps", _e / kFt);
    _fdm.SetPropertyValue("atmosphere/gust-north-fps", gust * to_n / kFt);
    _fdm.SetPropertyValue("atmosphere/gust-east-fps", gust * to_e / kFt);
  }

 private:
  JSBSim::FGFDMExec &_fdm;
  Wind _cmd;
  double _t0{0}, _n{0}, _e{0}, _start_n{0}, _start_e{0};
};
}  // namespace

int main(int argc, char *argv[]) {
  ConfigurationParser config;
  if (argc > 1) config.ParseConfigFile(std::string(JSBSIM_ROOT_DIR) + "/configs/" + argv[1] + ".xml");
  if (config.ParseArgV(argc, argv) != ArgResult::Success) {
    ConfigurationParser::PrintHelpMessage(argv);
    return 1;
  }
  config.ParseEnvironmentVariables();

  JSBSim::FGFDMExec fdm;
  fdm.SetDebugLevel(0);
  JSBSimBridge bridge(&fdm, config);
  WindControl wind(fdm);

  FILE *log = fopen("/log/truth.csv", "w");
  if (!log) return 1;
  fprintf(log, "wall,sim,lat,lon,alt,vn,ve,vd,roll,pitch,yaw,tas,wind_n,wind_e,wind_d,aileron,elevator,throttle\n");
  const auto p = [&fdm](const char *name) { return fdm.GetPropertyValue(name); };

  using Clock = std::chrono::steady_clock;
  auto next = Clock::now();
  for (unsigned long step = 0;; ++step) {
    if (step % 5 == 0) wind.update(fdm.GetSimTime());
    bridge.Run();

    if (step % 5 == 0) {
      const double wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
      const double deg = 180 / M_PI;
      fprintf(log, "%.3f,%.3f,%.8f,%.8f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", wall,
              fdm.GetSimTime(), p("position/lat-geod-deg"), p("position/long-gc-deg"), p("position/h-sl-meters"),
              p("velocities/v-north-fps") * kFt, p("velocities/v-east-fps") * kFt, p("velocities/v-down-fps") * kFt,
              p("attitude/phi-rad") * deg, p("attitude/theta-rad") * deg, p("attitude/psi-rad") * deg,
              p("velocities/vt-fps") * kFt, p("atmosphere/total-wind-north-fps") * kFt,
              p("atmosphere/total-wind-east-fps") * kFt, p("atmosphere/total-wind-down-fps") * kFt,
              p("fcs/aileron-cmd-norm"), p("fcs/elevator-cmd-norm"), p("fcs/throttle-cmd-norm"));
      if (step % 50 == 0) fflush(log);
    }

    next += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(kDt));
    if (Clock::now() - next > std::chrono::milliseconds(200)) next = Clock::now();  // don't race to catch up
    std::this_thread::sleep_until(next);
  }
}
