#ifndef PENDEL_CORE_PID_H
#define PENDEL_CORE_PID_H

#include <cstddef>
#include <string>
#include <vector>

// Balance controller core (Stage 1). Pure and deterministic: params + state + measurement + dt
// -> command + new state. No I/O, no clock, no allocation after construction. The same code runs
// in simulation, on the Pi and later on a PC.
//
// Mirrors py/pendel/control.py operation for operation; tests/golden/ checks that the two agree
// to floating-point tolerance.
//
// Sign convention (docs/model_derivation.md): theta > 0 when the top leans toward +x; a > 0
// accelerates the cart toward +x; positive gains move the cart under the pendulum.
namespace core {

struct PidParams {
    double kp = 0;           // (m/s^2)/rad
    double ki = 0;           // (m/s^2)/(rad*s)
    double kd = 0;           // (m/s^2)/(rad/s)
    double a_max = 0;        // m/s^2, command saturation
    double v_max = 0;        // m/s, cart speed limit (authority toward it tapers to 0)
    double v_taper = 0.25;   // fraction of v_max over which that taper happens
    double i_max = 0;        // m/s^2, clamp of |ki * integral| (0: no clamp)
    double i_delay = 0;      // s after engage before the integrator runs
    double theta_ref = 0;    // rad, upright reference trim
    double vel_fc = 30;      // Hz, 1st-order low-pass on the backward-difference velocity
    double cart_kx = 0;      // 1/s^2, Stage 3 outer loop: wanted cart accel -cart_kx x - cart_kv v (0, 0: angle only)
    double cart_kv = 0;      // 1/s
    double cart_theta_max = 0;   // rad, clamp of the outer loop's angle reference
    double cart_ki = 0;      // 1/s^3, Stage 3b: outer-loop integral, -cart_ki * x_int in a_d (removes the parking offset)
    double cart_i_max = 0;   // rad, clamp of |cart_ki x_int| / g
    double notch_f = 0;      // Hz, notch on the controller output u before the saturation (0: off); the ~28 Hz
                             // drive-side mode (docs/notch.md)
    double notch_q = 2.0;    // quality factor of that notch (centre / -3 dB width)
};

struct PidState {
    double integral = 0;     // rad*s
    double t_engaged = 0;    // s since engage
    double vel_f = 0;        // rad/s, filtered velocity estimate
    double prev_theta = 0;   // rad, previous measured angle (valid if has_prev)
    bool has_prev = false;
    double x_int = 0;        // m*s, Stage 3b: integral of the cart position (cascadeStep only)
    double n_x1 = 0, n_x2 = 0;   // m/s^2, notch: u_raw one and two samples ago
    double n_y1 = 0, n_y2 = 0;   // m/s^2, notch: its output one and two samples ago
    bool n_primed = false;       // notch history filled (on the first sample, with that sample: no start transient)
};

struct PidResult {
    double a_cmd;            // m/s^2, saturated command
    PidState state;          // state for the next sample
    double u;                // m/s^2, unsaturated controller output (after the notch, if on)
    double e;                // rad, error theta - theta_ref
    double vel_raw;          // rad/s, backward difference
    bool saturated;
    double u_raw;            // m/s^2, Kp e + Ki I + Kd vel, before the notch
};

// theta: measured angle from upright, unwrapped (rad). v_cart: realised cart velocity (m/s),
// only used for the v_max taper. dt: sample period (s). velEst: optional external angular
// velocity estimate (rad/s, e.g. core::VelocityEstimator) that replaces the built-in filtered
// backward difference (mirror of the Python vel_est argument).
PidResult pidStep(const PidParams& p, const PidState& s, double theta, double v_cart, double dt,
                  const double* velEst = nullptr);

constexpr double kGCascade = 9.81;   // m/s^2, the outer loop's lean per acceleration (Python: G_CASCADE)

// Stage 3 outer loop (docs/stage3_cascade.md): the lean that makes the cart accelerate by
// a_d = -cart_kx x - cart_kv v - cart_ki x_int, clamped to +-cart_theta_max (*clamped says whether it was).
// Holding a lean theta takes a cart acceleration g theta, so the angle loop turns this reference into that
// acceleration well below its own bandwidth.
double cartThetaRef(const PidParams& p, double x_cart, double v_cart, double x_int = 0.0, bool* clamped = nullptr);

// Cascaded PID (brief Stage 3): pidStep with theta_ref + cartThetaRef(x, v, x_int); x_cart from the track centre
// (m). The cart integral (state.x_int) integrates only while the reference is inside its clamp, and
// |cart_ki x_int| <= g cart_i_max. With all cart gains 0 it is exactly pidStep. Mirrors control.cascade_step.
PidResult cascadeStep(const PidParams& p, const PidState& s, double theta, double x_cart, double v_cart,
                      double dt, const double* velEst = nullptr);

struct NotchCoeffs { double b0, b1, b2, a1, a2; };
// Second-order notch at f0 (RBJ cookbook, bilinear with prewarp at f0), normalised:
// y = b0 x + b1 x1 + b2 x2 - a1 y1 - a2 y2. Unity gain at DC and Nyquist, zero at f0. Mirrors control.notch_coeffs.
NotchCoeffs notchCoeffs(double f0, double q, double dt);

// Empty string if the parameters are usable, otherwise the reason.
std::string validate(const PidParams& p);

struct Gains { double kp, ki, kd; };
// Pole placement (docs/model_derivation.md §6): poles at the roots of
// (s^2 + 2 zeta wc s + wc^2)(s + p). p = 0 gives PD.
Gains designGains(double w0, double bJ, double wc, double zeta, double p, double g = 9.81);

// N-sample delay on the command path (Stage 2a). N = 0 passes through. The first N outputs are 0.
class DelayLine {
public:
    explicit DelayLine(std::size_t n) : buf_(n, 0.0) {}
    double push(double a) {
        if (buf_.empty()) return a;
        double out = buf_[head_];
        buf_[head_] = a;
        head_ = (head_ + 1) % buf_.size();
        return out;
    }
    std::size_t length() const { return buf_.size(); }
    void reset() {
        for (auto& v : buf_) v = 0.0;
        head_ = 0;
    }

private:
    std::vector<double> buf_;
    std::size_t head_ = 0;
};

}

#endif
