#ifndef SRC_TVCCONTROL_HPP
#define SRC_TVCCONTROL_HPP

#include "main_control_common/ControlBase.hpp"
#include "main_control_common/ControlMath.hpp"
#include "main_control_common/ControlUtils.hpp"

#include "main_control_flight/tvc/TvcTypes.hpp"
#include "main_control_flight/tvc/TvcPositionAttitudeControl.hpp"

namespace control {
namespace flight {
namespace tvc {

using namespace control_common::math;
using namespace control_common::utils;
using namespace control_common::types;
using namespace tvc_types;

struct TestState
{
    const Vector3 posNED{4, 1, -5};
    const Quaternion q_ned_b{1, 0, 0, 0};
    const Vector3 vel_bodyFRD{0.1, -0.3, 0.4};
    const Vector3 ratesFRD{radians(20), radians(-15), radians(10)};
    const Vector3 accFRD{0.3, 0.2, -9.8};
    const Vector2 windEstNE{0.2, 0.1};

    const Manual manual{0.1, -0.05, 0.55, 0.02, 0};
};

class FlightParams
{
public:
    struct FlightState
    {
        TimePoint timestamp;

        /* Depending on global positioning (GNSS) */
        bool pos_avail{false};
        bool vel_avail{false};
        Eigen::Vector3d pos{0, 0, 0};
        Eigen::Vector3d velNED{0, 0, 0};
        Eigen::Vector3d vel_body{0, 0, 0};

        bool windEst_avail{false};
        Eigen::Vector2d windEst{0, 0};

        /* Inertial measurements (IMU) */
        bool att_avail{false};
        bool rates_avail{false};
        Eigen::Quaterniond q_nb{1, 0, 0, 0};
        Vector3 rates{0, 0, 0};              // Measured rates (angular velocity) in aircraft body-fixed frame
        Vector3 acc{0, 0, 0};                // Measured acceleration (angular velocity) in aircraft body-fixed frame

    } state{};
    Eigen::VectorXd x_comp; // composed state
};

class TvcControlMode
{
public:
    enum ControlMode
    {
        UNDEFINED, MANUAL, RATES, ATTITUDE, VELOCITY, POSITION
    };
    ControlMode get() const { return m_control_mode; }
    std::string get_string() const { return m_control_mode_string; }
    
    void set(ControlMode controlMode)
    {
        m_control_mode_prev = m_control_mode;
        m_control_mode = controlMode;
        m_control_mode_has_changed = true;
    }
    void spin_once() { m_control_mode_has_changed = false;  }
    bool has_changed() const { return m_control_mode_has_changed; }

    ControlMode operator()() { return m_control_mode; }

    /** Set the control mode by name ("manual", "rates", "attitude", "velocity", "position"). Returns false if unknown. */
    bool set(const std::string &name)
    {
        if (name == "manual") { set(MANUAL); }
        else if (name == "rates") { set(RATES); }
        else if (name == "attitude") { set(ATTITUDE); }
        else if (name == "velocity") { set(VELOCITY); }
        else if (name == "position") { set(POSITION); }
        else { return false; }

        m_control_mode_string = name; // Store most recent successfully set control mode for getting string later
        return true;
    }
    static const char *options() { return "manual, rates, attitude, velocity, position"; }
private:
    std::string m_control_mode_string{"UNDEFINED"};
    ControlMode m_control_mode{UNDEFINED};
    ControlMode m_control_mode_prev{UNDEFINED};
    bool m_control_mode_has_changed{false};
};

class TvcControl : public FlightParams, public virtual control_common::ControlBase
{
protected:
    void init_impl() override;
    void test_impl() override;

    void compute_control_impl() override;

    /** States **/
    /* Manual control */
    Manual manual{};
    bool manual_avail{false};

    /** Control **/
    TvcControlMode m_control_mode;

    PositionAttitudeControl m_posatt_control;

    TimePoint mpc_command_stamp = SteadyClock::now();
    TvcCommand mpc_command{};
    bool mpc_armed{false};
    bool mpc_wasAvail{false};
    bool mpc_active{false};
    bool mpc_wasActive{false};
    bool evaluate_mpc_active();

    TimePoint mpc_inhibit_stamp = SteadyClock::now();
    bool mpc_inhibit{false};
    bool mpc_wasInhibit{false};

    /* Control setpoints */
    bool posvel_ref_needs_update{false};
    Vector3 pos_ref{0, 0, -1.5};
    bool pos_ref_valid{false};
    double heading_ref{0};
    bool heading_ref_valid{false};

    Vector3 velNED_ref{0, 0, 0};
    bool velNED_ref_valid{false};

    Vector3 n_acc_ref{0, 0, 0};
    bool n_acc_ref_valid{false};

    Vector3 rates_ref{0, 0, 0};
    bool rates_ref_valid{false};

    struct ControlDiag
    {
        Vector3 pos_ref{0, 0, 0};
    } m_diag;

    /* Control command */
    TvcCommand command{};
    bool command_valid{false};
    void prepareCommand();

private:
    Matrix3 T_b_ned = Matrix3::Identity();  // Transformation matrix from local NED to aircraft body-fixed frame
    Vector3 att{0, 0, 0};                // Euler angles (roll, pitch, yaw) from local NED to aircraft body-fixed frame
    void updateEulerAngles();

    void control_flight_complete();
    void control_flight_high_level();
    void control_flight_low_level();

    void print_test_res_impl() override
    {
        std::cout << "Command: "
                  << command.dR << ", "
                  << command.dP << ", "
                  << command.dF << ", "
                  << command.dFdiff << "\n";
    }
};

} // namespace tvc
} // namespace racing
} // namespace control

#endif //SRC_TVCCONTROL_HPP
