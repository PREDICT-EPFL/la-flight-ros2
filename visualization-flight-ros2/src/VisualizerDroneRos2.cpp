#include "visualization_flight_ros2/VisualizerDroneRos2.hpp"

#include <cmath>

using namespace visualization_ros2::flight;

DroneVisualizer::DroneVisualizer(const std::string &name) : VisualizerFlightRos2Base(name)
{
    declare_parameter<double>("rz_thrust", rz_thrust);
    declare_parameter<double>("angle_c1", angle_c1);
    declare_parameter<double>("angle_c0", angle_c0);
    declare_parameter<double>("thrust_len_scale", thrust_len_scale);
    rz_thrust = get_parameter("rz_thrust").get_value<double>();
    angle_c1 = get_parameter("angle_c1").get_value<double>();
    angle_c0 = get_parameter("angle_c0").get_value<double>();
    thrust_len_scale = get_parameter("thrust_len_scale").get_value<double>();

    m_sub.simState = create_subscription<MultiDofJointStateM>(
            "/sim/state", 1, std::bind(&DroneVisualizer::simulationStateCallback, this, _1));
    m_sub.control = create_subscription<JoyM>(
            "/sim/control", 1, std::bind(&DroneVisualizer::controlCallback, this, _1));

    m_pub_control = create_publisher<MarkerM>("/vis/control", 5);

    /* Set up vehicle visual properties */
    vehicle.mesh_path = "package://visualization_flight_ros2/resources/tvc2.stl";
    vehicle.mesh_scale = 0.035 * 0.568 / 40.0;
    vehicle.q_b_mesh = Eigen::Quaterniond(0, 0, -0.7071, 0.7071);
    vehicle.mesh_body_offset(2) = 0.071;

    vehicle.force_scale = 0.05;
    vehicle.trace_scale = 0.015;
    vehicle.vel_air_scale = 0;
    vehicle.vel_geo_scale = 0.05;
    vehicle.wind_scale = 2;
}

void DroneVisualizer::init_impl()
{
    VisualizerFlightRos2Base::init_impl();

    std::cout << "Drone (TVC)\n";

    /* Set up persistent data in markers */
    publishBody();
}

void DroneVisualizer::update_in_impl()
{
    VisualizerFlightRos2Base::update_in_impl();
    m_states[0].vel_transformed = m_states[0].q_ned_b.inverse() * m_states[0].vel_in;
}

void DroneVisualizer::update_out_impl()
{
    VisualizerFlightRos2Base::update_out_impl();
    prepareControl();
}

void DroneVisualizer::simulationStateCallback(const MultiDofJointStateM::SharedPtr msg)
{
    if (msg->transforms.empty() || msg->twist.empty()) { return; }

    m_states[0].pos = {msg->transforms[0].translation.x,
                       msg->transforms[0].translation.y,
                       msg->transforms[0].translation.z};

    m_states[0].vel_in = {msg->twist[0].linear.x,
                          msg->twist[0].linear.y,
                          msg->twist[0].linear.z};

    m_states[0].q_ned_b = {msg->transforms[0].rotation.w,
                           msg->transforms[0].rotation.x,
                           msg->transforms[0].rotation.y,
                           msg->transforms[0].rotation.z};

    if (!msg->wrench.empty())
    {
        m_states[0].b_nongravForce = {msg->wrench[0].force.x,
                                      msg->wrench[0].force.y,
                                      msg->wrench[0].force.z};
    }

    if (msg->twist.size() > 1)
    {
        m_states[0].Va = msg->twist[1].linear.x;
        m_states[0].beta = msg->twist[1].linear.y;
        m_states[0].alpha = msg->twist[1].linear.z;
        m_states[0].Va_pitot = msg->twist[1].angular.x;
        sim_vW = {msg->twist[1].angular.y, msg->twist[1].angular.z};
    }
}

void DroneVisualizer::controlCallback(const JoyM::SharedPtr msg)
{
    if (msg->axes.size() < 4) { return; }
    control = {msg->axes[0], msg->axes[1], msg->axes[2], msg->axes[3]};
}

void DroneVisualizer::publishBody()
{
    /* Namespace and identifier */
    m_dmsg.body.ns = "drone";
    m_dmsg.body.id = 0;

    /* Frame and time */
    m_dmsg.body.header.stamp = RosTime(0);
    m_dmsg.body.header.frame_id = "body";
    m_dmsg.body.frame_locked = true;

    /* Color: white */
    m_dmsg.body.color.r = 1.0;
    m_dmsg.body.color.g = 1.0;
    m_dmsg.body.color.b = 1.0;
    m_dmsg.body.color.a = 1.0;

    /* Position and orientation */
    getBodyMarker(m_dmsg.body, m_states[0].q_ned_b);

    m_pub.env->publish(m_dmsg.body);
}

/* Thrust direction (unit vector, body frame, pointing out of the nozzle) for the gimbal model (TvcRocketWithGimbal).
 * Same kinematics as RocketDynamicsCasadi.hpp: servo angles -> linkage -> gimbal angles -> first order angle model. */
Eigen::Vector3d DroneVisualizer::get_gimbal_thrust_direction(double dServR, double dServP) const
{
    /* Same clipping as in the simulator */
    const double lim = radians_15;
    dServR = std::min(std::max(dServR, -lim), lim);
    dServP = std::min(std::max(dServP, -lim), lim);

    const double phi1 = dServR * 60.0 / 15.0;
    const double phi2 = dServP * 60.0 / 15.0;

    const double b = 0.078, c = 0.075, a = 0.0125, d = 0.064, e = 0.0745;

    /* Servo 1 and 2 attachment points */
    const double s1x = d + a * std::cos(phi1);
    const double s1z = e - a * std::sin(phi1);
    const Eigen::Vector3d s2(0, d + a * std::cos(phi2), e - a * std::sin(phi2));

    /* First gimbal attachment point */
    const double g1z = (c * c * s1z - b * b * s1z
                        - s1x * std::sqrt(std::max(0.0, (-b * b + 2 * b * c - c * c + s1x * s1x + s1z * s1z) *
                                                        (b * b + 2 * b * c + c * c - s1x * s1x - s1z * s1z)))
                        + s1x * s1x * s1z + std::pow(s1z, 3)) / (2 * (s1x * s1x + s1z * s1z));
    const double theta1 = std::asin(std::min(1.0, std::max(-1.0, g1z / c)));

    /* Second gimbal attachment (tilted plane by theta1) */
    const double bp = std::sqrt(std::max(0.0, b * b - std::pow(s2(2) * std::sin(theta1), 2)));
    const double s2yp = s2(1);
    const double s2zp = s2(2) * std::cos(theta1) - s2(0) * std::sin(theta1);
    const double g2zp = (c * c * s2zp - bp * bp * s2zp
                         - s2yp * std::sqrt(std::max(0.0, (-bp * bp + 2 * bp * c - c * c + s2yp * s2yp + s2zp * s2zp) *
                                                          (bp * bp + 2 * bp * c + c * c - s2yp * s2yp - s2zp * s2zp)))
                         + s2yp * s2yp * s2zp + std::pow(s2zp, 3)) / (2 * (s2yp * s2yp + s2zp * s2zp));
    const double theta2 = std::asin(std::min(1.0, std::max(-1.0, g2zp / c)));

    /* Gimbal angles go through the first order angle model of the base rocket model */
    const double dR_angle = angle_c1 * (-theta1) + angle_c0;
    const double dP_angle = angle_c1 * (-theta2) + angle_c0;

    return {std::sin(dP_angle) * std::cos(dR_angle),
            -std::sin(dR_angle),
            std::cos(dP_angle) * std::cos(dR_angle)};
}

void DroneVisualizer::prepareControl()
{
    /* Thrust vector: from the thrust application point along the exhaust direction, length proportional to dF. */
    m_dmsg.control.ns = "control";
    m_dmsg.control.id = 0;

    m_dmsg.control.header.stamp = m_pub_time;
    m_dmsg.control.header.frame_id = "body";
    m_dmsg.control.frame_locked = true;

    m_dmsg.control.pose.orientation.w = 1;

    m_dmsg.control.type = MarkerM::LINE_LIST;
    m_dmsg.control.scale.x = 0.02;

    m_dmsg.control.color.r = 1.0;
    m_dmsg.control.color.g = 1.0;
    m_dmsg.control.color.b = 1.0;
    m_dmsg.control.color.a = 1.0;

    const double dF = std::min(std::max(control(2), 0.0), 1.0); // Same clipping as in the simulator
    const Eigen::Vector3d b_eF = get_gimbal_thrust_direction(control(0), control(1));
    const Eigen::Vector3d b_r_thrust(0, 0, rz_thrust);
    const Eigen::Vector3d b_r_tip = b_r_thrust + thrust_len_scale * dF * b_eF;

    m_dmsg.control.points.resize(2);
    m_dmsg.control.points[0].x = b_r_thrust.x();
    m_dmsg.control.points[0].y = b_r_thrust.y();
    m_dmsg.control.points[0].z = b_r_thrust.z();
    m_dmsg.control.points[1].x = b_r_tip.x();
    m_dmsg.control.points[1].y = b_r_tip.y();
    m_dmsg.control.points[1].z = b_r_tip.z();

    m_pub_control->publish(m_dmsg.control);
}
