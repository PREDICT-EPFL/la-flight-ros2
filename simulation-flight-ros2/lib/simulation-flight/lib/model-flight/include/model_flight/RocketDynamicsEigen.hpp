#ifndef SRC_ROCKETDYNAMICSEIGEN_HPP
#define SRC_ROCKETDYNAMICSEIGEN_HPP

#include <Eigen/Geometry>

#include "model_common/common_utils.hpp"
#include "model_common/DynamicsBaseEigen.hpp"
#include "model_common/ParamsBaseEigen.hpp"
#include "model_common/QuaternionMathEigen.hpp"

namespace flight_model {
namespace rocket {

using Scalar = double;

struct BasicTvcRocketParams : public model_common::eigen_model::ParamsBase<Scalar>
{
    /** Model parameters - default params **/

    /** --------------------- **/
    /** Environment & wind    **/
    /** --------------------- **/
    StaticParam g{9.806}; // gravitational acceleration [m/s2] [WGS84]

    StaticParam rho{1.225};
    StaticParam dvW_N{0};
    StaticParam dvW_E{0};
    StaticParam dvW_D{0};

    /** ----------------------- **/
    /** Geometry and Propulsion **/
    /** ----------------------- **/
    StaticParam rz_thrust{1};

    StaticParam thrust_c0{0};
    StaticParam thrust_c1{1};
    StaticParam thrust_c2{0};

    StaticParam torque_c0{0};
    StaticParam torque_c1{1};
    StaticParam torque_c2{0};

    StaticParam angle_c0{1};
    StaticParam angle_c1{1};

    /** --------------------------- **/
    /** Mass and inertia            **/
    /** --------------------------- **/
    StaticParam mass{1};
    StaticParam Ixx{1};
    StaticParam Iyy{1};
    StaticParam Izz{1};
    StaticParam Ixz{1};

    /** --------------------------- **/
    /** Aerodynamics                **/
    /** --------------------------- **/
    StaticParam turb_ref_length{1};

    void load_params_from_yaml(const std::string &yaml_filepath) override
    {
        const YAML::Node yamlNode = YAML::LoadFile(yaml_filepath);

        using namespace model_common;
        mass = get_value(yamlNode, "mass");
        Ixx = get_value(yamlNode, "Ixx");
        Iyy = get_value(yamlNode, "Iyy");
        Izz = get_value(yamlNode, "Izz");
        Ixz = get_value(yamlNode, "Ixz");

        turb_ref_length = get_value(yamlNode, "turb_ref_length");

        /** ------------------------------ **/
        /**      Propulsion parameters     **/
        /** ------------------------------ **/
        rz_thrust = get_value(yamlNode, "rz_thrust");

        thrust_c2 = get_value(yamlNode, "thrust_c2");
        thrust_c1 = get_value(yamlNode, "thrust_c1");
        thrust_c0 = get_value(yamlNode, "thrust_c0");

        torque_c2 = get_value(yamlNode, "torque_c2");
        torque_c1 = get_value(yamlNode, "torque_c1");
        torque_c0 = get_value(yamlNode, "torque_c0");

        angle_c1 = get_value(yamlNode, "angle_c1");
        angle_c0 = get_value(yamlNode, "angle_c0");
    }

    // ID NEED TO ADD :
    /** ------------------------------- **/
    /** Aerodynamic effects             **/
    /** ------------------------------- **/

};

namespace const_parameters {
/* Constant parameters are set once at initialization.
 * Add one enum for each const parameter. */
enum ConstParameterNames
{
    rho,

    const_params_max,
    n_const_params = const_params_max + 1
};

struct ConstParamsBuilder
{
public:
    std::vector<Scalar> vec()
    {
        std::vector<Scalar> vec(std::begin(param_array), std::end(param_array));
        return vec;
    }

    Scalar &operator[](ConstParameterNames param_name)
    {
        return param_array[param_name];
    }

private:
    std::array<Scalar, const_params_max> param_array{};
};
}

/** Generic rocket model with force angle as input ----------------------------------------------------------------- **/
class TvcRocket : public BasicTvcRocketParams,
                  public model_common::eigen_model::DynamicsBase<Scalar,
                          /* nx */ 13, /* nu */ 4, /* np */ 3, /* ny */ 13, /* nz */ 10>
{
public:
    explicit TvcRocket()
    {
        init();
    }

    void set_const_params(const Eigen::VectorXd &const_params)
    {
        if (const_params.size() > 0) { rho = const_params(0); }
    }
    Eigen::VectorXd get_const_params() const
    {
        Eigen::VectorXd const_params(1);
        const_params << rho;
        return const_params;
    }

    template<typename scalar_t>
    state_t <scalar_t> dynamics(const state_t <scalar_t> &state,
                                const input_t <scalar_t> &control,
                                const param_t <scalar_t> &param,
                                dynout_t <scalar_t> &dyn_out) const
    {
        using quat_t = Eigen::Quaternion<scalar_t>;
        using vector4_t = Eigen::Matrix<scalar_t, 4, 1>;
        using vector3_t = Eigen::Matrix<scalar_t, 3, 1>;
        //using vector2_t = Eigen::Matrix<scalar_t, 2, 1>;

        /* Aircraft Inertia Matrix */
        Eigen::Matrix<scalar_t, 3, 3> J;
        J.setZero();
        J.diagonal() << Ixx, Iyy, Izz;
        J(0, 2) = Ixz;
        J(2, 0) = Ixz;

        /** State, Control, Parameter parsing **/
        vector3_t velNED(state.template segment<3>(0));
        vector3_t w(state.template segment<3>(3));
        vector3_t pos(state.template segment<3>(6));

        quat_t q = quat_t(state(9), state(10), state(11), state(12));
        quat_t q_bn = q.inverse();

        scalar_t dR = control(0); //Thrust vector tilt angle command about roll axis (1st rotation) (-1 ... 1)
        scalar_t dP = control(1); //Thrust vector tilt angle command about pitch axis (2nd rotation) (-1 ... 1)
        scalar_t dF = control(2); // Throttle (0 ... 1)
        scalar_t dFdiff = control(3); // Differential throttle (-1 ... 1)

        vector3_t n_vW(param.template segment<3>(0));

        /** ============================================================================================================ **/
        /** Start of model **/

        /** Aerodynamic (Wind) frame **/
        /* Wind and apparent velocity in body frame */
        vector3_t n_va = velNED - n_vW;
        vector3_t b_va = q_bn * n_va;

        /* Aerodynamic variables (Airspeed, angle of attack, side-slip angle */
        scalar_t Va = b_va.norm();
        scalar_t alpha = (b_va(0) > 0.0) ? atan2(b_va(2), b_va(0)) : M_PI / 2.0;
        scalar_t beta = (b_va(0) > 0.0) ? atan2(b_va(1), b_va(0)) : M_PI / 2.0;

        scalar_t Va_pitot = b_va(0);

        /** ---------------------------------------------------------- **/
        /** Thrust Forces and Moments in body frame **/
        /** ---------------------------------------------------------- **/
        /* Angles 1st order model */
        scalar_t dR_angle = (angle_c1 * dR + angle_c0); // in rad
        scalar_t dP_angle = (angle_c1 * dP + angle_c0); // in rad

        /** Orientation of the gimbal (unit vector, downward, body frame) **/
        /* Direction of thrust and differential torque vector in body frame (unit vector) */
        vector3_t b_eF(sin(dP_angle) * cos(dR_angle),
                       -sin(dR_angle),
                       cos(dP_angle) * cos(dR_angle));

        /** Thrust and torque magnitude  **/
        /* Thrust 2nd order model */
        scalar_t thrust = (thrust_c2 * dF * dF + thrust_c1 * dF + thrust_c0);

        /* Torque 2nd order model */
        scalar_t torque = (torque_c2 * dFdiff * dFdiff + torque_c1 * dFdiff + torque_c0);

        /** Resulting force and torque vector in body frame **/
        vector3_t b_F_thrust = thrust * -b_eF; //Force
        vector3_t b_r_thrust(static_cast<scalar_t>(0), static_cast<scalar_t>(0), rz_thrust);
        vector3_t b_M_thrust = torque * -b_eF + b_r_thrust.cross(b_F_thrust); // Torque

        /** ---------------------------------------------------------- **/
        /** Aerodynamic Forces and Moments in aerodynamic (wind) frame **/
        /** ---------------------------------------------------------- **/
        scalar_t dyn_press = 0.5 * rho * Va * Va;

        /** Forces in x, y, z directions: -Drag, Side force, -Lift **/
        scalar_t LIFT = 0; //dyn_press * S * CL;
        scalar_t DRAG = 0; //dyn_press * S * CD;
        scalar_t SF = 0; //dyn_press * S * (CYb * beta + b / (2.0 * V0) * (CYp * w(0) + CYr * w(2)) + CYdr * dR);

        vector3_t a_F_aero(-DRAG, SF, -LIFT);

        /** Moments about x, y, z axes: L, M, N **/
        vector3_t b_M_aero(0, 0, 0);

        /** Aerodynamic Forces and Moments in body frame **/
        vector3_t b_F_aero(0, 0, 0);

        /** ---------------- **/
        /** Motion equations **/
        /** ---------------- **/
        /** Linear motion equation (geodetic frame) **/
        vector3_t spec_nongrav_force = (b_F_aero + b_F_thrust) / mass;
        vector3_t velNED_dot = q * spec_nongrav_force + vector3_t(0, 0, g);

        /** Angular motion equation (body frame) **/
        vector3_t w_dot = J.inverse() * (b_M_aero + b_M_thrust - w.cross(J * w));

        /** ------------------------------------ **/
        /** Kinematic Equations (geodetic frame) **/
        /** ------------------------------------ **/
        /** Translation: Aircraft position derivative **/
        vector3_t pos_dot = velNED;
//    pos_dot << 0, 0, 0; // Fix position to investigate attitude dynamics

        /** Rotation: Aircraft attitude derivative **/
        /* Quaternion representation */
        double lambda = -5.0;
        quat_t q_times_0w = q * quat_t(0, w(0), w(1), w(2)); // q = q_nb, w = omega (body frame)
        vector4_t q_dot = 0.5 * vector4_t(q_times_0w.w(), q_times_0w.x(), q_times_0w.y(), q_times_0w.z())
                          + 0.5 * lambda * vector4_t(q.w(), q.x(), q.y(), q.z()) * (q.dot(q) - 1); // Quaternion norm
        // as in Gros: 'Baumgarte Stabilisation over the SO(3) Rotation Group for Control',
        // improved: lambda negative and SX::dot(q, q) instead of lambda positive and 1/SX::dot(q, q).

        /** End of model **/
        /** ============================================================================================================ **/

        state_t <scalar_t> state_dot;
        state_dot << velNED_dot, w_dot, pos_dot, q_dot;

        /** Output Mappings **/
        vector3_t spec_tether_force(0, 0, 0);
        Eigen::Matrix<scalar_t, 3, 1> euler_angles = model_common::quatmath::quat2eul(q);

        /* Kinematic Frame */
        vector3_t g_vg = velNED;
        scalar_t Vg = g_vg.norm();
        scalar_t gamma = atan2(-g_vg(2), (Vg + 1e-4));
        scalar_t chi = atan2(g_vg(1), g_vg(0));

        dyn_out << Va_pitot, Va, alpha, beta, spec_nongrav_force, spec_tether_force;
        return state_dot;
    }

    template<typename scalar_t>
    output_t <scalar_t> output(const state_t <scalar_t> &state,
                               const input_t <scalar_t> &input,
                               const param_t <scalar_t> &param) const
    {
        (void) input;
        (void) param;
        return state;
    }

protected:

private:
    void init()
    {
        // Default state
        x_default << 0.01, -0.01, 0.02,
                -0.005, 0.005, 0.005,
                0, 0, -2,
                1, -0.001, 0.001, -0.001;
        // Physical control bounds
        u_ubound << 15.0 * M_PI / 180.0, 15.0 * M_PI / 180.0, 1, 1;
        u_lbound << -15.0 * M_PI / 180.0, -15.0 * M_PI / 180.0, 0, -1;

        // Trim bounds - state inf -> no need to declare
        x_trim_ubound.setConstant(Eigen::Infinity);
        x_trim_ubound(9) = x_trim_ubound(10) = x_trim_ubound(11) = x_trim_ubound(12) = 1.0;

        x_trim_lbound = -x_trim_ubound;
    }
};

/** Rocket model with gimbal kinematics / servo angles as inputs --------------------------------------------------- **/
class TvcRocketWithGimbal : public BasicTvcRocketParams,
                            public model_common::eigen_model::DynamicsBase<Scalar,
                                    TvcRocket::nx,
                                    TvcRocket::nu,
                                    TvcRocket::np,
                                    TvcRocket::ny,
                                    TvcRocket::nz>
{
public:
    TvcRocketWithGimbal() : tvcRocket()
    {
        x_default = tvcRocket.get_default_initial_state(); // Same state as previous model

        u_ubound = tvcRocket.u_ubound;
        u_lbound.segment<2>(0) << 60.0 * M_PI / 180.0, 60.0 * M_PI / 180.0; // Roll and Pitch Servo

        u_lbound = tvcRocket.u_lbound;
        u_lbound.segment<2>(0) = -u_ubound.segment<2>(0);

        u_trim_ubound = tvcRocket.u_trim_ubound;
        u_trim_lbound = tvcRocket.u_trim_lbound;
    }

    void load_params_from_yaml(const std::string &yaml_filepath) override
    {
        BasicTvcRocketParams::load_params_from_yaml(yaml_filepath);
        // update params in member instance
        tvcRocket.load_params_from_yaml(yaml_filepath);
    }

    void set_const_params(const Eigen::VectorXd &const_params)
    {
        tvcRocket.set_const_params(const_params);
        if (const_params.size() > 0) { rho = const_params(0); }
    }
    Eigen::VectorXd get_const_params() const
    {
        Eigen::VectorXd const_params = tvcRocket.get_const_params();
        return const_params;
    }

    template<typename scalar_t>
    state_t <scalar_t> dynamics(const state_t <scalar_t> &state,
                                const input_t <scalar_t> &control,
                                const param_t <scalar_t> &param,
                                dynout_t <scalar_t> &dyn_out) const
    {
        using vector3_t = Eigen::Matrix<scalar_t, 3, 1>; // for Euler

        /** Control variables **/
        scalar_t dServR = control(0);
        scalar_t dServP = control(1); //Roll and Pitch servo angles [rad]
        scalar_t dF = control(2);
        scalar_t dFdiff = control(3);

        /** ============================================================================================================ **/
        /** Start of model **/
        // Direction of thrust and differential torque vector in body frame (unit vector)
        scalar_t phi1 = dServR * 60.0 / 15.0;
        scalar_t phi2 = dServP * 60.0 / 15.0;

        const double b = 0.078;
        const double c = 0.075;

        const double a = 0.0125;
        const double d = 0.064;
        const double e = 0.0745;

        // Servo 1 and 2 attachment Points
        vector3_t s1(d + a * cos(phi1), 0, e - a * sin(phi1));
        vector3_t s2(0, d + a * cos(phi2), e - a * sin(phi2));

        // First gimbal attachment point
        scalar_t s1x = s1(0);
        scalar_t s1z = s1(2);

        scalar_t g1z = (c * c * s1z - pow(b, 2) * s1z -
                        s1x * sqrt((-b * b + 2.0 * b * c - c * c + pow(s1x, 2) + pow(s1z, 2))
                                   * (pow(b, 2) + 2.0 * b * c + pow(c, 2) - pow(s1x, 2) - pow(s1z, 2))) +
                        pow(s1x, 2) * s1z +
                        pow(s1z, 3))
                       / (2.0 * (pow(s1x, 2) + pow(s1z, 2)));
        scalar_t theta1 = asin(g1z / c);

        // Second gimbal attachment (tilted plane by theta1)
        // b projected on plane
        scalar_t bp = sqrt(b * b - pow(s2(2) * sin(theta1), 2));

        // s2 projected on plane
        scalar_t s2yp = s2(1);
        scalar_t s2zp = s2(2) * cos(theta1) - s2(0) * sin(theta1);

        scalar_t g2zp = (pow(c, 2) * s2zp - pow(bp, 2) * s2zp -
                         s2yp *
                         sqrt((-pow(bp, 2) + 2.0 * bp * c - pow(c, 2) + pow(s2yp, 2) + pow(s2zp, 2))
                              * (pow(bp, 2) + 2.0 * bp * c + pow(c, 2) - pow(s2yp, 2) - pow(s2zp, 2))) +
                         pow(s2yp, 2) * s2zp + pow(s2zp, 3))
                        / (2.0 * (pow(s2yp, 2) + pow(s2zp, 2)));
        scalar_t theta2 = asin(g2zp / c);

        scalar_t dR_gimbal = -theta1;
        scalar_t dP_gimbal = -theta2;

        input_t <scalar_t> unaug_control;
        unaug_control << dR_gimbal, dP_gimbal, dF, dFdiff;

        /** End of model **/
        /** ============================================================================================================ **/

        /** Evaluate the dynamics **/
        state_t <scalar_t> state_dot;
        state_dot = tvcRocket.dynamics<scalar_t>(state, unaug_control, param, dyn_out);
        return state_dot;
    }

    template<typename scalar_t>
    output_t <scalar_t> output(const state_t <scalar_t> &state,
                               const input_t <scalar_t> &input,
                               const param_t <scalar_t> &param) const
    {
        (void) input;
        (void) param;
        return state;
    }
private:
    TvcRocket tvcRocket;

};

} //namespace rocket
} //namespace flight_model

#endif //SRC_ROCKETDYNAMICSEIGEN_HPP
