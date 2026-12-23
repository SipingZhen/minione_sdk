#include "minione_sdk/ankle_transmission.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>

using namespace minione;

namespace
{
void check(bool ok)
{
    if (!ok) throw std::runtime_error("ankle check failed");
}

void near(double actual, double expected, double tolerance = 1e-8)
{
    if (!(std::abs(actual - expected) <= tolerance))
    {
        std::fprintf(stderr, "expected %.12g, got %.12g\n", expected, actual);
        throw std::runtime_error("ankle mismatch");
    }
}

template<class F>
void must_fail(F f)
{
    try { f(); }
    catch (const std::exception&) { return; }
    throw std::runtime_error("invalid ankle input accepted");
}

AnkleState samples(std::array<double, 2> positions)
{
    AnkleState m{};
    for (int i = 0; i < 2; ++i)
    {
        m[i].valid = true;
        m[i].position_rad = positions[i];
    }
    return m;
}

void test(AnkleSide side, bool upper_first)
{
    ParallelAnkleConfig cfg{32, 43.15, 141, 78.5, upper_first, {10, 10}};
    ParallelAnkle ankle(side, cfg);
    const double sign = side == AnkleSide::Left ? -1 : 1;
    const double slope = sign * (upper_first ? 1 : -1) * cfg.half_width_mm / cfg.crank_mm;
    auto m = samples({0, 0});
    m[0].velocity_rad_s = 1;
    m[0].effort_nm = 2;
    const auto zero = ankle.joint_state(m);
    check(zero[0].valid && zero[1].valid && !zero[0].acceleration_valid);
    near(zero[0].velocity_rad_s, sign / 2);
    near(zero[1].velocity_rad_s, 0.5 / slope);
    near(zero[0].effort_nm, 2 * sign);
    near(zero[1].effort_nm, 2 * slope);
    for (double angle : ankle.actuator_positions(0.25, 0)) near(angle, sign * 0.25);

    int reachable = 0;
    for (int i = 0; i <= 140; ++i)
    {
        for (int j = 0; j <= 70; ++j)
        {
            const double p = -0.5236 + 1.39626*i/140, r = -0.34907 + 0.69814*j/70;
            std::array<double, 2> angles;
            try { angles = ankle.actuator_positions(p, r); }
            catch (const std::domain_error&) { continue; }
            const auto q = ankle.joint_state(samples(angles));
            check(q[0].valid && q[1].valid);
            near(q[0].position_rad, p);
            near(q[1].position_rad, r);
            ++reachable;
        }
    }
    check(reachable > 9600 && reachable < 141 * 71);

    // Numerical first and second derivatives of a curved trajectory.
    for (double p : {-0.35, 0.1, 0.5})
    {
        for (double r : {-0.22, 0.15})
        {
            const auto path = [&](double t) {
                return ankle.actuator_positions(p + 0.4*t + 0.15*t*t, r - 0.2*t - 0.3*t*t);
            };
            constexpr double dt = 1e-4;
            const auto before = path(-dt), after = path(dt);
            m = samples(path(0));
            for (int k = 0; k < 2; ++k)
            {
                m[k].velocity_rad_s = (after[k] - before[k]) / (2*dt);
                m[k].acceleration_rad_s2 = (after[k] + before[k] - 2*m[k].position_rad) / (dt*dt);
                m[k].acceleration_valid = true;
            }
            const auto tau = ankle.actuator_efforts(m, {2.0, -1.0});
            for (int k = 0; k < 2; ++k) m[k].effort_nm = tau[k];
            const auto q = ankle.joint_state(m);
            check(q[0].acceleration_valid && q[1].acceleration_valid);
            near(q[0].velocity_rad_s, 0.4);
            near(q[1].velocity_rad_s, -0.2);
            near(q[0].acceleration_rad_s2, 0.3, 1e-6);
            near(q[1].acceleration_rad_s2, -0.6, 1e-6);
            near(q[0].effort_nm, 2);
            near(q[1].effort_nm, -1);
            near(tau[0]*m[0].velocity_rad_s + tau[1]*m[1].velocity_rad_s, 2*0.4 + 0.2);
        }
    }

    must_fail([&] { ankle.actuator_positions(0, 0.4); });
    must_fail([&] { ankle.actuator_efforts(m, {100, 0}); });
    must_fail([&] { ankle.actuator_efforts(m, {NAN, 0}); });
    auto reject = [&] {
        const auto q = ankle.joint_state(m);
        check(!q[0].valid && !q[1].valid);
        must_fail([&] { ankle.actuator_efforts(m, {0, 0}); });
    };
    m[0].valid = false;
    reject();
    m = samples({0, 0});
    m[1].fault = 1;
    reject();
    m = samples({NAN, 0});
    reject();
    m = samples({3, -3});
    reject();
    cfg.crank_mm = 0;
    must_fail([&] { ParallelAnkle invalid(side, cfg); });
    std::printf("%s, upper in %s slot: %d round trips passed\n",
                sign < 0 ? "left" : "right", upper_first ? "pitch" : "roll", reachable);
}
} // namespace

int main()
{
    for (auto side : {AnkleSide::Left, AnkleSide::Right})
        for (bool upper_first : {true, false})
            test(side, upper_first);
}
