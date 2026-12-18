#ifndef SRC_TVCPOSITIONATTITUDECONTROL_HPP
#define SRC_TVCPOSITIONATTITUDECONTROL_HPP

#include "main_control_common/ControlMath.hpp"
#include "main_control_common/ControlUtils.hpp"
#include "main_control_common/ControlTypes.hpp"
#include "main_control_flight/FlightControlUtils.hpp"
#include "TvcTypes.hpp"

namespace control {
namespace flight {
namespace tvc {

using namespace control_common::math;
using namespace control_common::utils;
using namespace control_common::types;
using namespace tvc_types;

class PositionAttitudeControl
{
public:
    /** Control acceleration with force pointing (attitude) **/
    static Eigen::Vector3d get_acc_constrained_ref(const Eigen::Vector3d &n_acc_ref, double pointing_lim = radians(30))
    {
        // Keep acceleration reference upward (don't accelerate faster than approx. free fall)
        const double n_accD_refcon = std::min(-0.05, n_acc_ref(2));

        // Limit pointing angle, assuming n_accD_sp_constrained is always negative
        const double n_accNE_refnorm_lim = -n_accD_refcon * std::tan(pointing_lim);

        Vector3 n_acc_refcon(0, 0, 0);
        if (n_acc_ref.segment<2>(0).norm() > n_accNE_refnorm_lim)
        {
            n_acc_refcon.segment<2>(0) = n_accNE_refnorm_lim * n_acc_ref.segment<2>(0).normalized();
        }
        else
        {
            n_acc_refcon.segment<2>(0) = n_acc_ref.segment<2>(0);
        }
        n_acc_refcon(2) = n_accD_refcon;
        return n_acc_refcon;
    }

    /** Control pointing with angular velocity **/
    static Eigen::Vector3d get_rates_ref(const Eigen::Vector3d &pointing_ref, const Eigen::Quaterniond &q_ned_b,
                                         double heading_ref, double heading, double yaw_rate_ref = 0)
    {
        /** Control pointing with angular velocity **/
        // Transform pointing to body frame and compute the closest angle error
        const Vector3 Gamma_ref = q_ned_b.inverse() * pointing_ref;
        const Vector3 Gamma0(0.0, 0.0, -1.0);
        const Vector3 n0ref = Gamma0.cross(Gamma_ref).normalized();

        double dot_result = Gamma0.dot(Gamma_ref);
        const double angle_0ref = std::acos(constrain(dot_result, -1, 1)); // dot_result might be 1.00000001 for numerical reasons -> undefined acos
//        std::cout << " angle_0ref " << angle_0ref << ", " << n0ref.transpose() << "\n";

        const double angle_0ref_lim = radians(30.0);
        const double rates_ref_max = radians(180.0);
        Vector3 rates_refcon(0, 0, 0);
        if (angle_0ref > 0.0)
        {
            rates_refcon = n0ref *
                           rates_ref_max / angle_0ref_lim * constrain(angle_0ref, -angle_0ref_lim, angle_0ref_lim);
        }

        /** Control heading with angular velocity **/
        if (heading_ref == 0)
        {
            // Feed through existing yaw rate ref
            rates_refcon(2) = yaw_rate_ref;
        }
        else
        {
            // Compute yaw rate ref from heading error
            const double heading_err_lim = radians(50);
            const double heading_err = getShortestangleErr(heading_ref, heading);

            const double scaling =
                    1.0 - std::abs(constrain(angle_0ref, -angle_0ref_lim, angle_0ref_lim) / angle_0ref_lim);
            const double heading_err2 = scaling * heading_err;
            rates_refcon(2) =
                    radians(180.0) / heading_err_lim * constrain(heading_err2, -heading_err_lim, heading_err_lim);
        }

//        std::cout << "hdgerr: " << heading_err << ", "
//                  << "scaling: " << scaling << ", "
//                  << "hdgerr2: " << heading_err2 << "\n";

        return rates_refcon;
    }

    /** Control angular velocity with actuators **/
    static Eigen::Vector3d get_angular_control(const Eigen::Vector3d &rates_refcon, const Eigen::Vector3d &rates)
    {
        //todo: need integral action in the rate controller to reject static disturbances

        const Vector3 rates_err = rates_refcon - rates;
        const double dR = -0.2 * rates_err(0); // Deflection [rad]
        const double dP = -0.2 * rates_err(1); // Deflection [rad]
        const double dY = -0.2 * rates_err(2); // Differential throttle [-1 ... 1]

//    std::cout << "rates (ref): (" << rates_refcon(0) << ") " << rates(0) << ", "
//              << "(" << rates_refcon(1) << ") " << rates(1) << "\n";
//        std::cout << "hdg_err: " << degrees(heading_err) << ", "
//                  << "wz: " << degrees(rates_sp(2)) << ", "
//                  << "wzerr: " << degrees(rates_err(2)) << "\n";

        return {dR, dP, dY};
    }

    PositionAttitudeControl()
    {
        /* Assume we know the hover throttle within 0.3  */
        m_load_factor_err_integral.set_upper_saturation_limit(0.15);
        m_load_factor_err_integral.set_lower_saturation_limit(-0.15);
    }

    enum ThrustCompensationMode
    {
        CONTINUOUS,
        LOCK_AFTER_CONV,
    };
    void set_thrust_compensation(ThrustCompensationMode mode)
    {
        switch (mode)
        {
            case LOCK_AFTER_CONV:
            case CONTINUOUS:
                m_thrust_comp_mode = mode;
                break;
            default:
                std::cout << "Unknown thrust compensation mode. Nothing changed.\n";
        }
    }

    /** Control linear acceleration with throttle **/
    double get_thrust(double Acc_ref, double Acc, double vert_vel_err)
    {
        const double load_factor_ref = Acc_ref / 9.81;

        // Estimate hover throttle, then use it for feedforward control
        if (m_thrust_comp_mode == CONTINUOUS ||
            (m_thrust_comp_mode == LOCK_AFTER_CONV && !m_thrust_comp_converged))
        {
            const double load_factor = Acc / 9.81;
            const double load_factor_err = load_factor_ref - load_factor;

            /* Estimate necessary thrust compensation for hovering by integrating over acc err */
            const TimePoint t_now = SteadyClock::now();
            const double dt = std::chrono::duration_cast<std::chrono::nanoseconds>(t_now - m_t_prev).count() /
                              static_cast<double>(1e9);
            m_t_prev = t_now;
            m_load_factor_err_integral.integrate(2.0 * load_factor_err, dt);

            const bool comp_converged = m_thrust_comp_converged;
            m_thrust_comp_converged = (abs(load_factor_err) < 1e-6);

            if (m_thrust_comp_converged && !comp_converged)
            {
                std::cout << "Trim throttle offset converged: " << m_load_factor_err_integral() << "\n";
            }
        }

        const double m_hover_throttle_correction = m_load_factor_err_integral();
        const double dF_hover = m_hover_throttle_guess + m_hover_throttle_correction;

        const double dF_feedforward = dF_hover * load_factor_ref;
        const double dF_feedback = 1.0 * -vert_vel_err;
        const double dF = dF_feedforward + dF_feedback; // Throttle [0 ... 1]
//        std::cout << "vert_vel_err: " << vert_vel_err << "\n";

//        std::cout << "Trim thrust: " << m_hover_throttle_correction
//                  << " (" << (m_thrust_comp_converged ? "CONVERGED" : "CALIBRATING") << ")\n";

//        std::cout
//                << "dt: " << dt
//                << " | lf (ref): (" << load_factor_ref << ") " << load_factor
//                << " | lf_(err)_int: (" << load_factor_err << ") " << m_load_factor_err_integral()
//                << "lf_int: " << m_load_factor_err_integral()
        //                << " | dF_hover: " << dF_hover
//                << "\n";

//        std::cout << "Acc_ref: " << load_factor_ref << " -> dF_ff: " << dF_feedforward
//                  << " | Acc_err: " << load_factor_err << " -> dF_fb: " << dF_feedback << "\n";
//    << " | vert_vel_err: " << vert_vel_err << " -> dF_fb: " << dF_feedback << "\n";

//    std::cout << "acc_spc: " << n_acc_refcon.transpose() << ", "
//              //                  << "pointing_sp: " << pointing_sp.transpose() << ", "
//              << "rates_spc: " << rates_refcon.transpose() << ", "
//              << "dRP: " << dR << " " << dP << "\n";

//        std::cout << "Gam_sp: " << Gamma_sp.transpose().array() << ", "
//                  << "Gam: " << Gamma0.transpose() << ", "
//                  << "dR: " << degrees(dR) << "\n";

        return dF;
    }

private:
    TimePoint m_t_prev = SteadyClock::now();
    double m_hover_throttle_guess = 0.65;
    control::flight::control_utils::Integral m_load_factor_err_integral;

    ThrustCompensationMode m_thrust_comp_mode{CONTINUOUS};
    bool m_thrust_comp_converged{false};
};

}
}
}

#endif //SRC_TVCPOSITIONATTITUDECONTROL_HPP
