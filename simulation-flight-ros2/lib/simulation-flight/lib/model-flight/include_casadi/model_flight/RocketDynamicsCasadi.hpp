#ifndef SRC_ROCKETDYNAMICSCASADI_HPP
#define SRC_ROCKETDYNAMICSCASADI_HPP

#include "model_common/common_utils.hpp"
#include "model_common/DynamicsBaseCasadi.hpp"
#include "model_common/QuaternionMathCasadi.hpp"
#include "model_flight/StateRepresentation.hpp"

namespace flight_model {
namespace rocket_casadi {

using namespace model_common;
using namespace casadi;

class TvcRocket : public model_common::casadi_model::DynamicsBase
{
public:
    explicit TvcRocket(const std::string &filename, const StateRepresentation &stateRepresentation = AttQuat,
                       const std::map<std::string, double> &static_params = {},
                       const std::vector<std::string> &dyn_params = {"v_wind_N", "v_wind_E", "v_wind_D"},
                       const std::vector<std::string> &opt_params = {}, bool dummy_input = false) :
            DynamicsBase(), state_representation(stateRepresentation)
    {
        std::cout << "TvcRocket\n";

        /** ============================================================================================================ **/
        /** Model parameters **/
        SX model_params;
        std::map<std::string, double> default_params;

        /** --------------------- **/
        /** Environment & wind    **/
        /** --------------------- **/
        const double g = 9.806;   // gravitational acceleration [m/s2] [WGS84]
        SX rho = SX::sym("air_density");
        SX vW_N = SX::sym("v_wind_N");
        SX vW_E = SX::sym("v_wind_E");
        SX vW_D = SX::sym("v_wind_D");
        SX dvW_N = SX::sym("dv_wind_N");
        SX dvW_E = SX::sym("dv_wind_E");
        SX dvW_D = SX::sym("dv_wind_D");

        default_params.insert({"air_density", 1.225});
        default_params.insert({"v_wind_N", 0});
        default_params.insert({"v_wind_E", 0});
        default_params.insert({"v_wind_D", 0});
        default_params.insert({"dv_wind_N", 0});
        default_params.insert({"dv_wind_E", 0});
        default_params.insert({"dv_wind_D", 0});
        model_params = SX::vertcat({model_params, rho, vW_N, vW_E, vW_D}); /* dvW_N, dvW_E are added last (see below). ...
    They will be added dynamically for each sequence, so they shall appear at the end of the param vector. */

        /** --------------------- **/
        /** Geometry              **/
        /** --------------------- **/
        SX rz_thrust = SX::sym("rz_thrust"); // z position in body frame where thrust applies [m]
        model_params = SX::vertcat({model_params, rz_thrust});

        /** --------------------------- **/
        /** Mass and inertia            **/
        /** --------------------------- **/
        SX mass = SX::sym("mass");
        SX Ixx = SX::sym("Ixx");
        SX Iyy = SX::sym("Iyy");
        SX Izz = SX::sym("Izz");
        SX Ixz = SX::sym("Ixz");
        model_params = SX::vertcat({model_params, mass, Ixx, Iyy, Izz, Ixz});

        /** ------------------------------- **/
        /** Aerodynamic effects             **/
        /** ------------------------------- **/

        /** ------------------------------ **/
        /** Aerodynamic effects of control **/
        /** ------------------------------ **/

        /** ------------------------------ **/
        /**      Propulsion parameters     **/
        /** ------------------------------ **/
        SX thrust_c0 = SX::sym("thrust_c0");
        SX thrust_c1 = SX::sym("thrust_c1");
        SX thrust_c2 = SX::sym("thrust_c2");
        model_params = SX::vertcat({model_params, thrust_c0, thrust_c1, thrust_c2});

        SX torque_c0 = SX::sym("torque_c0");
        SX torque_c1 = SX::sym("torque_c1");
        SX torque_c2 = SX::sym("torque_c2");
        model_params = SX::vertcat({model_params, torque_c0, torque_c1, torque_c2});

        SX angle_c0 = SX::sym("angle_c0");
        SX angle_c1 = SX::sym("angle_c1");
        model_params = SX::vertcat({model_params, angle_c0, angle_c1});

        /* Add per-sequence wind params last (see comment below) */
        model_params = SX::vertcat({model_params, dvW_N, dvW_E, dvW_D});

        /** ============================================================================================================ **/
        /** Start of model **/
        SX debugSX;

        /* Aircraft Inertia Matrix */
        SX J = SX::diag(SX::vertcat({Ixx, Iyy, Izz}));
        J(0, 2) = Ixz;
        J(2, 0) = Ixz;

        /** State variables **/
        /* Body frame: Front, right, down */
        SX wx = SX::sym("wx"); // roll rate
        SX wy = SX::sym("wy"); // pitch rate
        SX wz = SX::sym("wz"); // yaw rate
        SX w = SX::vertcat({wx, wy, wz}); // Angular velocity (body frame) [rad/s]

        SX qw = SX::sym("qw");
        SX qx = SX::sym("qx");
        SX qy = SX::sym("qy");
        SX qz = SX::sym("qz");
        SX q = SX::vertcat(
                {qw, qx, qy, qz}); // Rotation from NED to body frame. Transforms a body vector to ned. = q_nb
        SX q_bn;

        SX roll = SX::sym("roll");
        SX pitch = SX::sym("pitch");
        SX yaw = SX::sym("yaw");
        SX Phi = SX::vertcat({roll, pitch, yaw}); // Euler angles (roll, pitch, yaw)

        SX velN = SX::sym("velN");
        SX velE = SX::sym("velE");
        SX velD = SX::sym("velD");
        SX velNED = SX::vertcat({velN, velE, velD}); // Linear velocity in world (NED) frame [m/s]

        SX posN = SX::sym("posN");
        SX posE = SX::sym("posE");
        SX posD = SX::sym("posD");
        SX pos = SX::vertcat({posN, posE, posD}); // Position of the CoG (geodetic (NED) frame) [m]

        switch (stateRepresentation)
        {
            case AttEuler:
            {  // Euler angles representation
                using namespace quatmath_casadi;
                q_bn = quat_multiply(T1quat(roll), quat_multiply(T2quat(pitch), T3quat(yaw)));
                q = quat_inverse(q_bn); // q_nb
                break;
            }
            case AttQuat:
            default:
                q_bn = quatmath_casadi::quat_inverse(q);
        }

        /** Control variables **/
        SX dR = SX::sym("dR"); // Thrust vector tilt angle about roll axis (1st rotation) (rad)
        SX dP = SX::sym("dP"); // Thrust vector tilt angle about pitch axis (2nd rotation) (rad)
        SX dF = SX::sym("dF"); // Throttle (0 ... 1)
        SX dFdiff = SX::sym("dFdiff"); // Differential throttle (-1 ... 1)

        /** Aerodynamic (Wind) frame **/
        /* Wind and apparent velocity in body frame */
        SX n_vW = SX::vertcat({vW_N, vW_E, vW_D});
        SX n_va = velNED - n_vW;
        SX b_va = quatmath_casadi::quat_transform(q_bn, n_va);

        /* Aerodynamic variables (Airspeed, angle of attack, side slip angle) */
        SX Va = SX::norm_2(b_va);
        SX alpha = SX::atan2(b_va(2), b_va(0));
        SX beta = SX::atan2(b_va(1), b_va(0));

        SX Va_pitot = b_va(0);

        /** ---------------------------------------------------------- **/
        /** Thrust Forces and Moments in body frame **/
        /** ---------------------------------------------------------- **/
        //thrust 2nd order model
        /* Angles 1st order model */
        SX dR_angle = (angle_c1 * dR + angle_c0);
        SX dP_angle = (angle_c1 * dP + angle_c0);

        /** Orientation of the gimbal (unit vector, downward, body frame) **/
        /* Direction of thrust and differential torque vector in body frame (unit vector) */
        SX b_eF = SX::vertcat({sin(dP_angle) * cos(dR_angle),
                               -sin(dR_angle),
                               cos(dP_angle) * cos(dR_angle)});

        /** Thrust and torque magnitude  **/
        /* Thrust 2nd order model */
        SX thrust = (thrust_c2 * dF * dF + thrust_c1 * dF + thrust_c0);

        /* Torque 2nd order model */
        SX torque = (torque_c2 * dFdiff * dFdiff + torque_c1 * dFdiff + torque_c0);

        SX b_F_thrust = thrust * -b_eF;
        SX b_r_thrust = SX::vertcat({0, 0, rz_thrust});
        SX b_M_thrust = torque * -b_eF + SX::cross(b_r_thrust, b_F_thrust);

        /** ---------------------------------------------------------- **/
        /** Aerodynamic Forces and Moments in aerodynamic (wind) frame **/
        /** ---------------------------------------------------------- **/
        SX dyn_press = 0.5 * rho * Va * Va;

        /** Forces in x, y, z directions: -Drag, Side force, -Lift **/
        SX LIFT = 0; //dyn_press * S * CL;
        SX DRAG = 0; //dyn_press * S * CD;
        SX SF = 0; //dyn_press * S * (CYb * beta + b / (2.0 * V0) * (CYp * w(0) + CYr * w(2)) + CYdr * dR);

        SX a_F_aero = SX::vertcat({-DRAG, SF, -LIFT});

        /** Moments about x, y, z axes: L, M, N **/
        SX b_M_aero = SX::vertcat({0, 0, 0});

        /** Aerodynamic Forces and Moments in body frame **/
        SX b_F_aero = SX::vertcat({0, 0, 0});

        /** ---------------- **/
        /** Motion equations **/
        /** ---------------- **/
        /** Linear motion equation (geodetic frame) **/
        SX spec_nongrav_force = (b_F_aero + b_F_thrust) / mass;
        SX velNED_dot = quatmath_casadi::quat_transform(q, spec_nongrav_force) + SX::vertcat({0, 0, g});

        /** Angular motion equation (body frame) **/
        SX w_dot = SX::mtimes(SX::inv(J), (b_M_aero + b_M_thrust - SX::cross(w, SX::mtimes(J, w))));

        /** ------------------------------------ **/
        /** Kinematic Equations (geodetic frame) **/
        /** ------------------------------------ **/
        /** Translation: Aircraft position derivative **/
        SX pos_dot = velNED;
//    SX pos_dot = SX::vertcat({0, 0, 0}); // Fix position to investigate attitude dynamics

        /** Rotation: Aircraft attitude derivative **/
        /* Quaternion representation */
        double lambda = -5;
        SX q_dot = 0.5 * quatmath_casadi::quat_multiply(q, SX::vertcat({0, w}))      // q = q_nb, w = omega (body frame)
                   + 0.5 * lambda * q * (SX::dot(q, q) - 1);                     // Quaternion norm stabilization term,
        // as in Gros: 'Baumgarte Stabilisation over the SO(3) Rotation Group for Control',
        // improved: lambda negative and SX::dot(q, q) instead of lambda positive and 1/SX::dot(q, q).

        /* Euler angle representation */
        SX phi = Phi(0);
        SX theta = Phi(1);
        SX J_eulKin = SX::vertcat({
                                          SX::horzcat({1, sin(phi) * tan(theta), cos(phi) * tan(theta)}),
                                          SX::horzcat({0, cos(phi), -sin(phi)}),
                                          SX::horzcat({0, sin(phi) / cos(theta), cos(phi) / cos(theta)})
                                  });
        SX Phi_dot = SX::mtimes(J_eulKin, w);

        /** End of model **/
        /** ============================================================================================================ **/

        /** Categorize parameters **/
        sort_model_parameters(model_params, opt_params, dyn_params, default_params, static_params, filename);

        /** State, Dynamics, Control **/
        SX state, dynamics, control;
        switch (stateRepresentation)
        {
            case AttEuler:
            {   // Euler angle representation
                state = SX::vertcat({velNED, w, pos, Phi});
                dynamics = SX::vertcat({velNED_dot, w_dot, pos_dot, Phi_dot});

                x_default = DM::vertcat({0.01, -0.01, 0.02,
                                         -0.005, 0.005, 0.005,
                                         0, 0, 0,
                                         0.01, -0.01, -0.02});

                DM ubx = DM::vertcat({DM::inf(), DM::inf(), DM::inf(),
                                      DM::inf(), DM::inf(), DM::inf(),
                                      DM::inf(), DM::inf(), DM::inf(),
                                      180 * M_PI / 180.0, 89 * M_PI / 180.0, 180 * M_PI / 180.0});
                x_trim_ubound = ubx;
                x_trim_lbound = -ubx;
                break;
            }
            case AttQuat:
            default:
            {
                state = SX::vertcat({velNED, w, pos, q});
                dynamics = SX::vertcat({velNED_dot, w_dot, pos_dot, q_dot});

                x_default = DM::vertcat({0.01, -0.01, 0.02,
                                         -0.005, 0.005, 0.005,
                                         0, 0, -2,
                                         1, -0.001, 0.001, -0.001});

                DM ubx = DM::vertcat({DM::inf(), DM::inf(), DM::inf(),
                                      DM::inf(), DM::inf(), DM::inf(),
                                      DM::inf(), DM::inf(), DM::inf(),
                                      DM::inf(), DM::inf(), DM::inf(), DM::inf()});
                x_trim_ubound = ubx;
                x_trim_lbound = -ubx;
                break;
            }
        }
        control = SX::vertcat({dR, dP, dF, dFdiff});

        DM u_physical_bounds = DM::vertcat({DM::horzcat({-15.0 * M_PI / 180.0, 15.0 * M_PI / 180.0}),
                                            DM::horzcat({-15.0 * M_PI / 180.0, 15.0 * M_PI / 180.0}),
                                            DM::horzcat({0, 1}),
                                            DM::horzcat({-1, 1})
                                           });
        u_lbound = u_physical_bounds(Slice(), 0);
        u_ubound = u_physical_bounds(Slice(), 1);
        u_trim_lbound = u_lbound;
        u_trim_ubound = u_ubound;

        this->State = state;
        this->Control = control;
        this->StateDot = dynamics;
        this->Output = state;

        /** Output mappings **/
        SX spec_tether_force = SX::vertcat({0, 0, 0});
        SX euler_angles = quatmath_casadi::quat2euler(q);
        SX jacobian_f_x = SX::jacobian(dynamics, state);
        SX jacobian_f_u = SX::jacobian(dynamics, control);

        /* Kinematic frame */
        SX g_vg = velNED;
        SX Vg = SX::norm_2(g_vg);
        SX gamma = atan(-g_vg(2) / (Vg + 1e-4));
        SX chi = atan2(g_vg(1), g_vg(0));

        /* Full output (all in one vector) NOTE THAT debugSX only participates in vector if defined
         * anywhere else than initial declaration */
        SX dyn_out = SX::vertcat({Va_pitot, Va, alpha, beta, spec_nongrav_force, spec_tether_force, debugSX});

        output_mappings.insert({{"thrust",             SX::norm_2(b_F_thrust)},
                                {"Va",                 Va},
                                {"alpha",              alpha},
                                {"beta",               beta},
                                {"Va_pitot",           Va_pitot},

                                {"Vg",                 Vg},
                                {"gamma",              gamma},
                                {"chi",                chi},

                                {"euler_angles",       euler_angles},

                                {"spec_nongrav_force", spec_nongrav_force},
                                {"spec_tether_force",  spec_tether_force},

                                {"dyn_out",            dyn_out},

                                {"jacobian_f_x",       jacobian_f_x},
                                {"jacobian_f_u",       jacobian_f_u},

                                {"debugSX",            debugSX}});
    }
    ~TvcRocket() = default;

    StateRepresentation getStateRepresentation() { return state_representation; }
protected:
    StateRepresentation state_representation{AttQuat};
};

class TvcRocketWithGimbal : public TvcRocket
{
public:
    explicit TvcRocketWithGimbal(const std::string &filename,
                                 const StateRepresentation &stateRepresentation = AttQuat,
                                 const std::map<std::string, double> &static_params = {},
                                 const std::vector<std::string> &dyn_params = {"v_wind_N", "v_wind_E", "v_wind_D"},
                                 const std::vector<std::string> &opt_params = {}, bool dummy_input = false) :
            TvcRocket(filename, stateRepresentation, static_params, dyn_params, opt_params, dummy_input)
    {
        std::cout << "Gimbal\n";

        /** Model parameters **/
        SX model_params;
        std::map<std::string, double> default_params;

        /** Control variables **/
        SX dServR = SX::sym("dServRoll");       // Servo Roll angle [rad]
        SX dServP = SX::sym("dServPitch");       // Servo Pitch angle [rad]

        /** ============================================================================================================ **/
        /** Start of model **/
        SX debugSX;

        // Direction of thrust and differential torque vector in body frame (unit vector)
        SX phi1 = dServR * 60.0 / 15.0; // #identify
        SX phi2 = dServP * 60.0 / 15.0;
//        phi1 = 0;
//        phi2 = 10 * M_PI / 180.0;

        const double b = 0.078;
        const double c = 0.075;

        const double a = 0.0125;
        const double d = 0.064;
        const double e = 0.0745;

        // servo 1 and 2 attachment points
        SX s1 = SX::vertcat({d + a * cos(phi1), 0, e - a * sin(phi1)});
        SX s2 = SX::vertcat({0, d + a * cos(phi2), e - a * sin(phi2)});

        // First gimbal attachment point
        SX s1x = s1(0);
        SX s1z = s1(2);

        SX g1z = (SX::sq(c) * s1z - SX::sq(b) * s1z
                  - s1x * SX::sqrt((-SX::sq(b) + 2 * b * c - SX::sq(c) + SX::sq(s1x) + SX::sq(s1z)) *
                                   (SX::sq(b) + 2 * b * c + SX::sq(c) - SX::sq(s1x) - SX::sq(s1z)))
                  + SX::sq(s1x) * s1z + SX::pow(s1z, 3)
                 ) / (2 * (SX::sq(s1x) + SX::sq(s1z)));

        SX theta1 = SX::asin(g1z / c);

        // Second gimbal attachment (tilted plane by theta1)
        // b projected on plane
        SX bp = SX::sqrt(SX::sq(b) - SX::sq(s2(2) * SX::sin(theta1)));

        // s2 projected on plane
        SX s2yp = s2(1);
        SX s2zp = s2(2) * SX::cos(theta1) - s2(0) * SX::sin(theta1);

        SX g2zp = (SX::sq(c) * s2zp - SX::sq(bp) * s2zp
                   - s2yp * SX::sqrt(
                (-SX::sq(bp) + 2 * bp * c - SX::sq(c) + SX::sq(s2yp) + SX::sq(s2zp)) *
                (SX::sq(bp) + 2 * bp * c + SX::sq(c) - SX::sq(s2yp) - SX::sq(s2zp)))
                   + SX::sq(s2yp) * s2zp + SX::pow(s2zp, 3)
                  ) / (2 * (SX::sq(s2yp) + SX::sq(s2zp)));

        SX theta2 = SX::asin(g2zp / c);

        SX dR_gimbal = -theta1;
        SX dP_gimbal = -theta2;

//        debugSX = SX::vertcat({dR_gimbal, dP_gimbal});

        /** End of model **/
        /** ============================================================================================================ **/

        /** Categorize parameters **/
        sort_model_parameters(model_params, opt_params, dyn_params, default_params, static_params, filename);

        /** State, Dynamics, Control **/
        SX dF = this->Control(2);
        SX dFdiff = this->Control(3);
        SX base_control = SX::vertcat({dR_gimbal, dP_gimbal, dF, dFdiff});

        // Roll servo, Pitch servo: +-15 deg (the servo horn angle is 4 times that, see phi1 and phi2 above)
        u_ubound(Slice(0, 2)) = DM::vertcat({15 * M_PI / 180, 15 * M_PI / 180});
        u_lbound(Slice(0, 2)) = DM::vertcat({-15 * M_PI / 180, -15 * M_PI / 180});
        u_trim_ubound = u_ubound;
        u_trim_lbound = u_lbound;

        /* Replace control of all output functions by the ones of this class */
        this->getNumericDynamics(); // This appends an output mapping "dynamics", to replace control there, too, in loop
        for (auto &outputIt: output_mappings)
        {
            Function old_output_func = this->getNumericMapping(outputIt.first, false, true);
            SX output_new = old_output_func(SXVector({this->State, base_control,
                                                      this->OptParameters, this->ConstParameters}))[0];
            outputIt.second = output_new;

            if (outputIt.first == "dynamics")
            {
                this->StateDot = output_new; // Assign new dynamics for consistency (with new control)
            }
        }
        SX debug_base = output_mappings["debugSX"];
        output_mappings["debugSX"] = SX::vertcat({debug_base, debugSX});

        SX dyn_out_base = output_mappings["dyn_out"];
        output_mappings["dyn_out"] = SX::vertcat({dyn_out_base(Slice(0, 10)), output_mappings["debugSX"]});

        /* Assign Control after modifying outputs, otherwise the output mappings will already have the new control
         * when still trying to call them with the old control */
        this->Control = SX::vertcat({dServR, dServP, dF, dFdiff});
    }
};

} //namespace rocket_casadi
} //namespace flight_model

#endif //SRC_ROCKETDYNAMICSCASADI_HPP
