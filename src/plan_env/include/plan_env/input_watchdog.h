#ifndef PLAN_ENV_INPUT_WATCHDOG_H
#define PLAN_ENV_INPUT_WATCHDOG_H

#include <chrono>

namespace plan_env
{
// Receipt time deliberately uses a monotonic clock: pausing or resetting /clock
// must not make a disconnected sensor look healthy. Explicit times permit offline tests.
class InputWatchdog
{
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    void noteOdometry(TimePoint now = Clock::now()) { odometry_ = now; have_odometry_ = true; }
    void noteObservation(TimePoint now = Clock::now()) { observation_ = now; have_observation_ = true; }

    bool odometryFresh(double timeout, TimePoint now = Clock::now()) const
    {
        return fresh(have_odometry_, odometry_, timeout, now);
    }

    bool timedOut(double timeout, TimePoint now = Clock::now()) const
    {
        return !odometryFresh(timeout, now) || !fresh(have_observation_, observation_, timeout, now);
    }

private:
    static bool fresh(bool have, TimePoint received, double timeout, TimePoint now)
    {
        const double age = std::chrono::duration<double>(now - received).count();
        return have && timeout > 0.0 && age >= 0.0 && age <= timeout;
    }

    bool have_odometry_{false}, have_observation_{false};
    TimePoint odometry_{}, observation_{};
};
}  // namespace plan_env

#endif
