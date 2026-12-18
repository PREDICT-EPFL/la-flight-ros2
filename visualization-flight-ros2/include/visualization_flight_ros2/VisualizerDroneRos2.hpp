#ifndef SRC_VISUALIZERDRONEROS2_HPP
#define SRC_VISUALIZERDRONEROS2_HPP

#include "visualization_flight_ros2/VisualizerFlightRos2Base.hpp"

#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/multi_dof_joint_state.hpp"

namespace visualization_ros2 {
namespace flight {

/**
 * Visualizer of the TVC drone/rocket (variants tvc1, tvc2).
 * Subscribes /sim/state (pose, velocity, specific force) and /sim/control (servo angles dR, dP in rad, thrust dF,
 * dFdiff) and draws the vehicle mesh together with the thrust vector of the gimbal model (TvcRocketWithGimbal).
 */
class DroneVisualizer : public VisualizerFlightRos2Base
{
public:
    explicit DroneVisualizer(const std::string &name);

protected:
    using MultiDofJointStateM = sensor_msgs::msg::MultiDOFJointState;
    using JoyM = sensor_msgs::msg::Joy;

    void init_impl() override;
    void update_in_impl() override;
    void update_out_impl() override;

private:
    /* Parameters ===================================================================== */
    double rz_thrust{0.26};      // [m] Body z coordinate where the thrust applies (tvc2.yaml: rz_thrust)
    double angle_c1{1.0};        // [-] First order angle model slope (tvc2.yaml: angle_c1)
    double angle_c0{0.0};        // [rad] First order angle model offset (tvc2.yaml: angle_c0)
    static constexpr double radians_15{15.0 * M_PI / 180.0}; // Gimbal servo input limit (same as in the simulator)
    double thrust_len_scale{0.25}; // [m/unit] Length of the displayed thrust vector per unit of dF

    Eigen::Vector4d control{0, 0, 0, 0}; // dServRoll [rad], dServPitch [rad], dF [0..1], dFdiff [-1..1]

    /* Callback functions ============================================================= */
    struct Subscribers
    {
        RosSub<MultiDofJointStateM> simState;
        RosSub<JoyM> control;
    } m_sub;
    void simulationStateCallback(const MultiDofJointStateM::SharedPtr msg);
    void controlCallback(const JoyM::SharedPtr msg);

    /* Publishing functions =========================================================== */
    struct DroneMessages
    {
        MarkerM body{};
        MarkerM control{};
    } m_dmsg;
    RosPub<MarkerM> m_pub_control;

    Eigen::Vector3d get_gimbal_thrust_direction(double dServR, double dServP) const;

    void publishBody(); // Once
    void prepareControl(); // Continuously
};

} // namespace flight
} // namespace visualization_ros2

#endif //SRC_VISUALIZERDRONEROS2_HPP
