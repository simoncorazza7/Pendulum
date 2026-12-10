#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "check.h"
#include "core/pid.h"

using core::PidParams;
using core::PidState;
using core::pidStep;

namespace {

std::vector<std::vector<std::string>> readCsv(const std::string& path) {
    std::ifstream in(path);
    std::vector<std::vector<std::string>> rows;
    std::string line;
    bool header = true;
    while (std::getline(in, line)) {
        if (header) { header = false; continue; }
        if (line.empty()) continue;
        std::vector<std::string> f;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) f.push_back(cell);
        rows.push_back(f);
    }
    return rows;
}

double num(const std::string& s) { return std::strtod(s.c_str(), nullptr); }

bool close(double a, double b, double rel = 1e-12, double abs_ = 1e-12) {
    return std::fabs(a - b) <= abs_ + rel * std::max(std::fabs(a), std::fabs(b));
}

PidParams basic() {
    PidParams p;
    p.kp = 50; p.ki = 100; p.kd = 5; p.a_max = 5; p.v_max = 0.8;
    return p;
}

}

// ---- golden: C++ must reproduce the Python reference (py/make_golden.py) ----

TEST(pid_golden_matches_python) {
    auto cases = readCsv("tests/golden/pid_cases.csv");
    auto rows = readCsv("tests/golden/pid_golden.csv");
    CHECK(cases.size() == 4);
    CHECK(rows.size() > 5000);
    std::map<std::string, PidParams> params;
    for (const auto& c : cases) {
        PidParams p;
        p.kp = num(c[1]); p.ki = num(c[2]); p.kd = num(c[3]); p.a_max = num(c[4]); p.v_max = num(c[5]);
        p.v_taper = num(c[6]); p.i_max = num(c[7]); p.i_delay = num(c[8]); p.theta_ref = num(c[9]);
        p.vel_fc = num(c[10]);
        p.notch_f = num(c[11]); p.notch_q = num(c[12]);
        CHECK_EQ(core::validate(p), std::string());
        params[c[0]] = p;
    }
    std::map<std::string, PidState> state;
    int mismatches = 0, saturatedRows = 0;
    double worst = 0;
    for (const auto& r : rows) {
        const PidParams& p = params.at(r[0]);
        auto res = pidStep(p, state[r[0]], num(r[2]), num(r[3]), num(r[4]));
        state[r[0]] = res.state;
        const double exp[4] = {num(r[5]), num(r[6]), num(r[7]), num(r[8])};
        const double got[4] = {res.a_cmd, res.u, res.state.integral, res.state.vel_f};
        for (int i = 0; i < 4; ++i) {
            worst = std::max(worst, std::fabs(got[i] - exp[i]) / std::max(1.0, std::fabs(exp[i])));
            if (!close(got[i], exp[i])) ++mismatches;
        }
        if ((res.saturated ? 1 : 0) != std::atoi(r[9].c_str())) ++mismatches;
        saturatedRows += res.saturated;
    }
    std::cout << "    golden: " << rows.size() << " samples, worst relative difference " << worst
              << ", saturated in " << saturatedRows << "\n";
    CHECK_EQ(mismatches, 0);
    CHECK(saturatedRows > 100);   // the cases really exercise saturation
}

// Stage 3: the cascaded PID (outer cart loop -> theta_ref), inside and beyond its clamp, and switched off.
TEST(cascade_golden_matches_python) {
    auto cases = readCsv("tests/golden/cascade_cases.csv");
    auto rows = readCsv("tests/golden/cascade_golden.csv");
    CHECK(cases.size() == 3);
    CHECK(rows.size() == 9000);
    std::map<std::string, PidParams> params;
    for (const auto& c : cases) {
        PidParams p;
        p.kp = num(c[1]); p.ki = num(c[2]); p.kd = num(c[3]); p.a_max = num(c[4]); p.v_max = num(c[5]);
        p.v_taper = num(c[6]); p.i_max = num(c[7]); p.i_delay = num(c[8]); p.theta_ref = num(c[9]);
        p.vel_fc = num(c[10]); p.cart_kx = num(c[11]); p.cart_kv = num(c[12]); p.cart_theta_max = num(c[13]);
        p.cart_ki = num(c[14]); p.cart_i_max = num(c[15]);
        CHECK_EQ(core::validate(p), std::string());
        params[c[0]] = p;
    }
    std::map<std::string, PidState> state;
    std::map<std::string, int> clamped;
    int mismatches = 0;
    for (const auto& r : rows) {
        const PidParams& p = params.at(r[0]);
        const double th = num(r[2]), x = num(r[3]), v = num(r[4]), dt = num(r[5]);
        bool isClamped = false;
        const double ref = p.theta_ref + core::cartThetaRef(p, x, v, state[r[0]].x_int, &isClamped);
        if (isClamped) ++clamped[r[0]];
        auto res = core::cascadeStep(p, state[r[0]], th, x, v, dt);
        state[r[0]] = res.state;
        const double exp[6] = {num(r[6]), num(r[7]), num(r[8]), num(r[9]), num(r[10]), num(r[12])};
        const double got[6] = {ref, res.a_cmd, res.u, res.state.integral, res.state.vel_f, res.state.x_int};
        for (int i = 0; i < 6; ++i)
            if (!close(got[i], exp[i])) ++mismatches;
        if ((res.saturated ? 1 : 0) != std::atoi(r[11].c_str())) ++mismatches;
    }
    CHECK_EQ(mismatches, 0);
    CHECK(clamped["clamped"] > 500);      // the clamp case really clamps
    CHECK_EQ(clamped["rig"], 0);           // the rig gains stay inside +-4 deg on these signals
    CHECK(std::fabs(state["rig"].x_int) > 1e-4);    // the cart integral ran
}

TEST(cascade_off_is_exactly_the_angle_pid) {
    PidParams p = basic();
    PidState a, b;
    for (int k = 0; k < 500; ++k) {
        const double th = 0.01 * std::sin(0.05 * k), x = 0.1 * std::cos(0.01 * k), v = 0.2 * std::sin(0.02 * k);
        const auto ra = pidStep(p, a, th, v, 0.002);
        const auto rb = core::cascadeStep(p, b, th, x, v, 0.002);
        CHECK_EQ(ra.a_cmd, rb.a_cmd);
        a = ra.state;
        b = rb.state;
    }
    p.cart_kx = 0.25; p.cart_kv = 1.0;
    CHECK(!core::validate(p).empty());                 // outer loop on without a clamp
    p.cart_theta_max = 0.07;
    CHECK_EQ(core::validate(p), std::string());
    CHECK(core::cartThetaRef(p, 0.1, 0.0) < 0);        // cart at +x: lean toward -x to pull it back
    CHECK(core::cartThetaRef(p, 0.0, -0.2) > 0);       // cart moving toward -x: lean toward +x to stop it
}

TEST(design_gains_match_python) {
    auto rows = readCsv("tests/golden/design_gains.csv");
    CHECK(rows.size() == 3);
    for (const auto& r : rows) {
        auto gn = core::designGains(num(r[0]), num(r[1]), num(r[2]), num(r[3]), num(r[4]));
        CHECK(close(gn.kp, num(r[5])));
        CHECK(close(gn.ki, num(r[6])));
        CHECK(close(gn.kd, num(r[7])));
    }
}

// ---- properties ----

TEST(pid_zero_error_zero_output) {
    PidState s;
    for (int k = 0; k < 10; ++k) {
        auto r = pidStep(basic(), s, 0.0, 0.0, 0.002);
        CHECK_EQ(r.a_cmd, 0.0);
        s = r.state;
    }
}

TEST(pid_sign_moves_cart_under_pendulum) {
    auto r = pidStep(basic(), PidState{}, 0.01, 0.0, 0.002);   // leaning toward +x
    CHECK(r.a_cmd > 0);                                         // accelerate toward +x
    CHECK_NEAR(r.a_cmd, 50 * 0.01, 1e-12);                      // first sample: P only
}

TEST(pid_saturates_at_a_max) {
    auto r = pidStep(basic(), PidState{}, 1.0, 0.0, 0.002);
    CHECK_EQ(r.a_cmd, 5.0);
    CHECK(r.saturated);
    r = pidStep(basic(), PidState{}, -1.0, 0.0, 0.002);
    CHECK_EQ(r.a_cmd, -5.0);
}

TEST(pid_v_max_taper_removes_authority_toward_the_limit) {
    PidParams p = basic();   // taper over 0.25 * 0.8 = 0.2 m/s
    CHECK_EQ(pidStep(p, PidState{}, 1.0, 0.8, 0.002).a_cmd, 0.0);       // at +v_max: no more +a
    CHECK_NEAR(pidStep(p, PidState{}, 1.0, 0.7, 0.002).a_cmd, 2.5, 1e-12); // halfway into the taper
    CHECK_EQ(pidStep(p, PidState{}, -1.0, 0.8, 0.002).a_cmd, -5.0);     // braking still allowed
}

TEST(pid_integrator_holds_while_saturated_outward) {
    PidState s;
    for (int k = 0; k < 100; ++k) s = pidStep(basic(), s, 1.0, 0.0, 0.002).state;   // saturated, e > 0
    CHECK_EQ(s.integral, 0.0);
    s = PidState{};
    for (int k = 0; k < 100; ++k) s = pidStep(basic(), s, 0.01, 0.0, 0.002).state;  // not saturated
    CHECK_NEAR(s.integral, 100 * 0.01 * 0.002, 1e-12);
}

TEST(pid_integrator_enable_delay_and_clamp) {
    PidParams p = basic();
    p.i_delay = 0.1;
    p.i_max = 0.05;   // |ki * integral| <= 0.05 m/s^2 -> |integral| <= 5e-4
    PidState s;
    for (int k = 0; k < 50; ++k) s = pidStep(p, s, 0.01, 0.0, 0.002).state;   // 0.1 s: still disabled
    CHECK_EQ(s.integral, 0.0);
    for (int k = 0; k < 1000; ++k) s = pidStep(p, s, 0.01, 0.0, 0.002).state;
    CHECK_NEAR(s.integral, 5e-4, 1e-15);
}

TEST(pid_derivative_on_measurement_not_reference) {
    PidParams p = basic();
    auto r1 = pidStep(p, PidState{}, 0.0, 0.0, 0.002);
    p.theta_ref = 0.02;                        // a trim change must not kick the D term
    auto r2 = pidStep(p, r1.state, 0.0, 0.0, 0.002);
    CHECK_EQ(r2.vel_raw, 0.0);
    CHECK_NEAR(r2.a_cmd, -50 * 0.02, 1e-12);
}

TEST(pid_validate_rejects_bad_params) {
    CHECK_EQ(core::validate(basic()), std::string());
    PidParams p = basic(); p.kp = 0;      CHECK(!core::validate(p).empty());
    p = basic(); p.v_taper = 0;           CHECK(!core::validate(p).empty());
    p = basic(); p.vel_fc = -1;           CHECK(!core::validate(p).empty());
    p = basic(); p.a_max = 0;             CHECK(!core::validate(p).empty());
    p = basic(); p.notch_f = -1;          CHECK(!core::validate(p).empty());
    p = basic(); p.notch_f = 250;         CHECK(!core::validate(p).empty());
    p = basic(); p.notch_f = 28.2; p.notch_q = 0.1;   CHECK(!core::validate(p).empty());
    p = basic(); p.notch_f = 28.2;        CHECK_EQ(core::validate(p), std::string());
}

// The notch (docs/notch.md): a sine through a P-only controller; gain and lag over the last 2 s of 6 s (whole
// periods at 1.5 and 3 Hz, so the projection on sin/cos is unbiased).
namespace {
double notchedAmplitude(double f, double notch_f, double* lagDeg = nullptr) {
    PidParams p;
    p.kp = 50; p.a_max = 1e6; p.v_max = 1e3; p.notch_f = notch_f; p.notch_q = 2.0;
    PidState s;
    const double dt = 0.002, A = 0.01, w = 2 * 3.141592653589793 * f;
    double peak = 0, sx = 0, cx = 0;
    const int n = 3000, tail = 1000;
    for (int k = 0; k < n; ++k) {
        const auto r = pidStep(p, s, A * std::sin(w * k * dt), 0.0, dt);
        s = r.state;
        if (k >= n - tail) {
            peak = std::max(peak, std::fabs(r.u));
            sx += r.u * std::sin(w * k * dt);
            cx += r.u * std::cos(w * k * dt);
        }
    }
    if (lagDeg) *lagDeg = -std::atan2(cx, sx) * 180 / 3.141592653589793;
    return peak / (p.kp * A);
}
}

TEST(pid_notch_removes_28_hz_and_keeps_the_balance_band) {
    double lag15 = 0, lag3 = 0;
    const double g28 = notchedAmplitude(28.2, 28.2), g28off = notchedAmplitude(28.2, 0);
    const double g15 = notchedAmplitude(1.5, 28.2, &lag15), g3 = notchedAmplitude(3.0, 28.2, &lag3);
    const double g25 = notchedAmplitude(25.0, 28.2), g32 = notchedAmplitude(32.0, 28.2);
    std::cout << "    notch 28.2 Hz Q 2: gain 1.5 Hz " << g15 << " (lag " << lag15 << " deg), 3 Hz " << g3 << " (lag "
              << lag3 << " deg), 25 Hz " << g25 << ", 28.2 Hz " << g28 << ", 32 Hz " << g32 << "; off at 28.2 Hz "
              << g28off << "\n";
    CHECK(g28 < 0.02);
    CHECK(g28off > 0.99);
    CHECK(g15 > 0.99 && g15 < 1.01 && lag15 > 0 && lag15 < 3.0);
    CHECK(g3 > 0.97 && g3 < 1.01 && lag3 > 0 && lag3 < 5.0);
    CHECK(g25 < 0.5 && g32 < 0.5);
}

TEST(pid_notch_starts_without_a_transient_and_passes_dc) {
    PidParams p = basic();
    p.ki = 0; p.kd = 0; p.notch_f = 28.2;
    PidState s;
    for (int k = 0; k < 200; ++k) {
        const auto r = pidStep(p, s, 0.02, 0.0, 0.002);
        s = r.state;
        CHECK(close(r.u, p.kp * 0.02, 1e-12, 1e-12));
        CHECK_EQ(r.u_raw, p.kp * 0.02);
    }
    // a step after that: the notch output overshoots briefly and settles back to the new value
    double last = 0;
    for (int k = 0; k < 500; ++k) {
        const auto r = pidStep(p, s, 0.03, 0.0, 0.002);
        s = r.state;
        last = r.u;
    }
    CHECK(close(last, p.kp * 0.03, 1e-9, 1e-9));
}

TEST(delay_line_delays_by_n_samples) {
    core::DelayLine d0(0), d2(2);
    CHECK_EQ(d0.push(1.5), 1.5);
    CHECK_EQ(d2.push(1.0), 0.0);
    CHECK_EQ(d2.push(2.0), 0.0);
    CHECK_EQ(d2.push(3.0), 1.0);
    CHECK_EQ(d2.push(4.0), 2.0);
}
