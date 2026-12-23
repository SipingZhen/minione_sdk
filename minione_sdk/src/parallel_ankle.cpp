#include "minione_sdk/ankle_transmission.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace minione
{
namespace
{
using Pair = std::array<double, 2>;

struct Vec3
{
    double x, y, z;
    Vec3 operator-(Vec3 v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vec3 operator*(double k) const { return {x * k, y * k, z * k}; }
    double dot(Vec3 v) const { return x * v.x + y * v.y + z * v.z; }
};

struct Matrix
{
    Pair rows[2]{};

    Pair solve(Pair b, bool transpose = false) const
    {
        const auto [a00, a01] = rows[0];
        const auto [a10, a11] = rows[1];
        const double det = a00 * a11 - a01 * a10;
        const double norm2 = a00*a00 + a01*a01 + a10*a10 + a11*a11;
        if (!std::isfinite(norm2) || std::abs(det) <= 1e-5 * norm2)
            throw std::domain_error("singular parallel ankle Jacobian");
        return {(a11 * b[0] - (transpose ? a10 : a01) * b[1]) / det,
                (a00 * b[1] - (transpose ? a01 : a10) * b[0]) / det};
    }
};

void check_pose(Pair q)
{
    // Minione_21dof.urdf, with tolerance for the numerical solve.
    if (!(q[0] >= -0.5236 - 1e-9 && q[0] <= 0.87266 + 1e-9 && std::abs(q[1]) <= 0.34907 + 1e-9))
        throw std::domain_error("parallel ankle pose outside joint limits");
}

// Zero pose: crank tip B=(-a,b,h), foot attachment C=(-a,b,0), rod length h.
// Positive normalized motor rotation is about +Y. The URDF uses -X for both
// roll axes and -Y/+Y for left/right pitch. Upper crank is on +Y/-Y.
struct Link
{
    double a, b, h, pitch_sign;

    Link(const ParallelAnkleConfig& cfg, double sign, int slot)
        : a(cfg.crank_mm), pitch_sign(sign)
    {
        const bool upper = (slot == 0) == cfg.upper_in_pitch_slot;
        b = (upper ? -sign : sign) * cfg.half_width_mm;
        h = upper ? cfg.upper_height_mm : cfg.lower_height_mm;
    }

    struct Foot
    {
        Vec3 point, dp, dr, dpr, drr;
    };

    Foot foot(Pair q) const
    {
        const double sp = std::sin(pitch_sign * q[0]), cp = std::cos(q[0]);
        const double sr = std::sin(-q[1]), cr = std::cos(q[1]);
        const Vec3 c{-a*cp + b*sp*sr, b*cr, a*sp + b*cp*sr}; // Ry(p) Rx(r) C
        return {c, {pitch_sign*c.z, 0, -pitch_sign*c.x}, {-b*sp*cr, b*sr, -b*cp*cr},
                {-pitch_sign*b*cp*cr, 0, pitch_sign*b*sp*cr}, {-b*sp*sr, -b*cr, -b*cp*sr}};
    }

    double inverse(Pair q) const
    {
        // |B-C|²=h² gives x cos(m) + (h-z) sin(m) = rhs. Select the
        // positive derivative branch connected to m=0 at the neutral pose.
        const auto c = foot(q).point;
        const double dz = h - c.z, dy = b - c.y;
        const double rhs = (h*h - a*a - c.x*c.x - dy*dy - dz*dz) / (2*a);
        const double s = rhs / std::hypot(c.x, dz);
        if (!(std::abs(s) < 1.0))
            throw std::domain_error("unreachable parallel ankle pose");
        return std::asin(s) - std::atan2(c.x, dz);
    }
};

struct Solution
{
    Pair q{}, dq{}, ddq{};
    Matrix jacobian; // dm/dq, rows in actuator slot order
};

Solution forward(const ParallelAnkleConfig& cfg, double sign, const AnkleState& motors)
{
    const Link links[] = {{cfg, sign, 0}, {cfg, sign, 1}};
    Vec3 tip[2], tangent[2];
    for (int i = 0; i < 2; ++i)
    {
        const auto& motor = motors[i];
        const double m = motor.position_rad;
        if (!motor.valid || motor.fault || !(std::abs(m) < 3.141592653589793) ||
            !std::isfinite(motor.velocity_rad_s) || !std::isfinite(motor.effort_nm))
            throw std::domain_error("invalid parallel ankle feedback");
        const auto& l = links[i];
        const double x = -l.a * std::cos(m), z = l.a * std::sin(m);
        tip[i] = {x, l.b, l.h + z};
        tangent[i] = {z, 0, -x};
    }

    // Newton iteration on the two rod constraints. Scale each equation by
    // a*h so its residual near zero is in radians. No previous sample needed.
    Solution result;
    auto& q = result.q;
    for (int step = 0; step < 16; ++step)
    {
        Matrix derivative;
        Pair residual{}, leverage{};
        Link::Foot feet[2];
        Vec3 rod[2];
        for (int i = 0; i < 2; ++i)
        {
            const auto& l = links[i];
            const double scale = l.a * l.h;
            feet[i] = l.foot(q);
            rod[i] = tip[i] - feet[i].point;
            residual[i] = (rod[i].dot(rod[i]) - l.h*l.h) / (2 * scale);
            derivative.rows[i] = {rod[i].dot(feet[i].dp) / scale, rod[i].dot(feet[i].dr) / scale};
            leverage[i] = rod[i].dot(tangent[i]) / scale;
        }
        const auto delta = derivative.solve(residual);
        if (std::max(std::abs(delta[0]), std::abs(delta[1])) > 1e-11)
        {
            q[0] += delta[0];
            q[1] += delta[1];
            continue;
        }
        check_pose(q);
        for (int i = 0; i < 2; ++i)
        {
            if (!(leverage[i] > 1e-4) || std::abs(links[i].inverse(q) - motors[i].position_rad) > 1e-8)
                throw std::domain_error("parallel ankle near dead center or on wrong branch");
            for (int j = 0; j < 2; ++j)
                result.jacobian.rows[i][j] = derivative.rows[i][j] / leverage[i];
        }
        result.dq = result.jacobian.solve({motors[0].velocity_rad_s, motors[1].velocity_rad_s});
        if (motors[0].acceleration_valid && motors[1].acceleration_valid)
        {
            // Differentiate rod·rod = h² twice, retaining the velocity terms.
            const auto [p, r] = result.dq;
            Pair rhs{};
            for (int i = 0; i < 2; ++i)
            {
                const auto& f = feet[i];
                const double v = motors[i].velocity_rad_s;
                const Vec3 relative = tangent[i]*v - f.dp*p - f.dr*r;
                const Vec3 dpp{-f.point.x, 0, -f.point.z};
                const Vec3 dmm{tangent[i].z, 0, -tangent[i].x};
                const Vec3 bias = dmm*(v*v) - dpp*(p*p) - f.dpr*(2*p*r) - f.drr*(r*r);
                rhs[i] = motors[i].acceleration_rad_s2 +
                         (rod[i].dot(bias) + relative.dot(relative)) / rod[i].dot(tangent[i]);
            }
            result.ddq = result.jacobian.solve(rhs);
        }
        return result;
    }
    throw std::domain_error("parallel ankle forward solve did not converge");
}
} // namespace

ParallelAnkle::ParallelAnkle(AnkleSide side, ParallelAnkleConfig config)
    : config_(config), pitch_sign_(side == AnkleSide::Left ? -1 : 1)
{
    for (double length : {config.crank_mm, config.half_width_mm, config.upper_height_mm, config.lower_height_mm})
        if (!std::isfinite(length) || length <= 0)
            throw std::invalid_argument("parallel ankle dimensions must be positive and finite");
    if (config.upper_height_mm <= config.lower_height_mm)
        throw std::invalid_argument("upper ankle motor must be above lower motor");
    for (double limit : config.max_actuator_effort_nm)
        if (!std::isfinite(limit) || limit < 0)
            throw std::invalid_argument("invalid parallel ankle actuator torque limit");
}

Pair ParallelAnkle::actuator_positions(double pitch, double roll) const
{
    const Pair q{pitch, roll};
    check_pose(q);
    return {Link(config_, pitch_sign_, 0).inverse(q), Link(config_, pitch_sign_, 1).inverse(q)};
}

AnkleState ParallelAnkle::joint_state(const AnkleState& motors) const
{
    try
    {
        const auto solution = forward(config_, pitch_sign_, motors);
        const auto& j = solution.jacobian;
        const bool acc = motors[0].acceleration_valid && motors[1].acceleration_valid &&
                         std::isfinite(solution.ddq[0]) && std::isfinite(solution.ddq[1]);
        AnkleState states{};
        for (int i = 0; i < 2; ++i)
        {
            const double tau = j.rows[0][i]*motors[0].effort_nm + j.rows[1][i]*motors[1].effort_nm;
            if (!std::isfinite(solution.dq[i]) || !std::isfinite(tau)) return {};
            states[i] = {solution.q[i], solution.dq[i], acc ? solution.ddq[i] : 0, tau, 0, true, acc};
        }
        return states;
    }
    catch (const std::domain_error&)
    {
        return {};
    }
}

AnkleEfforts ParallelAnkle::actuator_efforts(const AnkleState& motors, const AnkleEfforts& efforts) const
{
    // Virtual work: tau_q = J^T tau_m.
    const auto torque = forward(config_, pitch_sign_, motors).jacobian.solve(efforts, true);
    for (int i = 0; i < 2; ++i)
        if (!std::isfinite(torque[i]) || std::abs(torque[i]) > config_.max_actuator_effort_nm[i])
            throw std::domain_error("parallel ankle actuator torque exceeds limit");
    return torque;
}

AnkleTransmissions make_ankle_transmissions(const Config& config)
{
    if (config.ankle_mode != AnkleMode::Parallel) return {};
    if (!config.left_ankle || !config.right_ankle)
        throw std::invalid_argument("parallel ankle_mode requires parallel_ankle.left and right");
    const auto make = [&](AnkleSide side, const ParallelAnkleConfig& ankle) {
        const std::string prefix = side == AnkleSide::Left ? "l_ankle_" : "r_ankle_";
        const int p = config.getJointsIndex(prefix + "pitch_joint");
        const int r = config.getJointsIndex(prefix + "roll_joint");
        if (p < 0 || r < 0)
            throw std::invalid_argument("missing " + prefix + "pitch_joint or " + prefix + "roll_joint");
        if ((config.joints[p].max_effort_nm > 0 || config.joints[r].max_effort_nm > 0) &&
            (ankle.max_actuator_effort_nm[0] == 0 || ankle.max_actuator_effort_nm[1] == 0))
            throw std::invalid_argument(prefix + "pitch_joint and roll require two positive actuator limits");
        return std::make_unique<ParallelAnkle>(side, ankle);
    };
    return {make(AnkleSide::Left, *config.left_ankle), make(AnkleSide::Right, *config.right_ankle)};
}
} // namespace minione
