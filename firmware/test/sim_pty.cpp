// Real-time sim on a pseudo-terminal so amr_bench.py can talk to the simulated board.
// SIGUSR1 = press e-stop, SIGUSR2 = release it. SIM_FLIP_FL=1 reverses the FL motor wiring.
// Gyro z tracks the simulated robot's yaw rate (no slip, 0.20 m track).
#define PTY_MODE
#include "sim_main.cpp"
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <chrono>
#include <thread>
#include <termios.h>
static volatile sig_atomic_t want_estop = -1;
static void on_sig(int s) { want_estop = (s == SIGUSR1) ? 1 : 0; }
int main() {
  if (getenv("SIM_FLIP_FL")) PHYS_MOTOR_DIR[0] = -1;
  int m = posix_openpt(O_RDWR | O_NOCTTY);
  grantpt(m); unlockpt(m);
  printf("%s\n", ptsname(m)); fflush(stdout);
  fcntl(m, F_SETFL, O_NONBLOCK);
  { struct termios t; tcgetattr(m, &t); cfmakeraw(&t); tcsetattr(m, TCSANOW, &t); }
  signal(SIGUSR1, on_sig); signal(SIGUSR2, on_sig);
  for (int p = 0; p < 48; p++) sim::level[p] = 0;
  sim::level[PIN_NFAULT] = 1; sim::mpu_regs_raw[6] = 50;
  physics_step(DT); setup();
  auto t0 = std::chrono::steady_clock::now();
  size_t sent = 0;
  while (true) {
    if (want_estop >= 0) { estop_closed = (want_estop == 0); want_estop = -1; }
    char buf[256]; ssize_t n;
    while ((n = read(m, buf, sizeof buf)) > 0) for (ssize_t i = 0; i < n; i++) Serial.in.push_back(buf[i]);
    for (int k = 0; k < 20; k++) { physics_step(DT); loop(); sim::now_us += (uint64_t)(DT * 1e6); }   // 1 ms
    {  // gyro z follows the wheels (no-slip robot, 0.20 m track), on top of the +50 LSB bias
      double gz = 0.065 * ((wh[2].w + wh[3].w) - (wh[0].w + wh[1].w)) / 2.0 / 0.20;
      long raw = 50 + lround(gz * 180.0 / M_PI * GYRO_LSB_PER_DPS);
      sim::mpu_regs_raw[6] = (int16_t)(raw > 32767 ? 32767 : (raw < -32768 ? -32768 : raw));
    }
    if (Serial.out.size() > sent) { ssize_t w = write(m, Serial.out.data() + sent, Serial.out.size() - sent); if (w > 0) sent += w; }
    if (sent > (1u << 20)) { Serial.out.erase(0, sent); sent = 0; }
    auto target = t0 + std::chrono::microseconds(sim::now_us);
    std::this_thread::sleep_until(target);
  }
}
