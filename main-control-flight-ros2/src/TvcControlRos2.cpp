#include "main_control_flight_ros2/TvcControlRos2.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

using namespace control_ros2::flight::tvc;

TvcControlRos2_sim::TvcControlRos2_sim(const std::string &name) : ControlRos2Base(name)
{
    std::cout << "Running TVC Control Node (ROS2 interface to SIMULATOR)\n";

    /* Register subscribers */
    m_sub_sim.state = this->create_subscription<MultiDOFJointStateM>(
            "/sim/state", 1, std::bind(&TvcControlRos2_sim::stateCallback, this, _1));
    m_sub_sim.joy = this->create_subscription<JoyM>("/joy", 1,
                                                    std::bind(&TvcControlRos2_sim::joyCallback, this, _1));

    /* Register publishers */
    m_pub_sim.joy = this->create_publisher<JoyM>("/sim/set/control", 1);

    declare_parameter<std::string>("control_mode", "attitude");
    const std::string control_mode = get_parameter("control_mode").as_string();
    if (!m_control_mode.set(control_mode))
    {
        std::cerr << "Unknown control_mode '" << control_mode << "'. Available options: "
                  << control::flight::tvc::TvcControlMode::options() << "\n";
        exit(EXIT_FAILURE);
    }

    declare_parameter<bool>("activate", false);
    if (get_parameter("activate").as_bool())
    {
        manual.buttons = 1;
    }

    activeParser.set_activation_mode(ActiveParser::TAP);

    /* Wait 1 s for publishers to be established */
    chrono_sleep(std::chrono::seconds(1));
}

/** Protected members ============================================================================ **/
void TvcControlRos2_sim::update_in()
{
    spinOnce_wrapper();
    updateStates();
}
void TvcControlRos2_sim::update_out()
{
    /* Joy message */
    JoyM joy_msg{};
    joy_msg.axes.resize(4);
    joy_msg.axes[0] = static_cast<float>(command.dR * radians(15)); // Map command to +-15 degrees
    joy_msg.axes[1] = static_cast<float>(command.dP * radians(15)); // Map command to +-15 degrees
    joy_msg.axes[2] = static_cast<float>(command.dF);
    joy_msg.axes[3] = static_cast<float>(command.dFdiff);

    m_pub_sim.joy->publish(joy_msg);
}

/** Private members ============================================================================== **/
void TvcControlRos2_sim::stateCallback(const MultiDOFJointStateM::SharedPtr msg)
{
    if (m_VERBOSE >= PrintLevel2) { std::cout << "   stateCallback\n"; }
    state.timestamp = TimePoint(std::chrono::nanoseconds(msg->header.stamp.nanosec));

    state.velNED = {msg->twist[0].linear.x,
                    msg->twist[0].linear.y,
                    msg->twist[0].linear.z};
    state.vel_avail = true;

    state.rates = {msg->twist[0].angular.x,
                   msg->twist[0].angular.y,
                   msg->twist[0].angular.z};

    state.pos = {msg->transforms[0].translation.x,
                 msg->transforms[0].translation.y,
                 msg->transforms[0].translation.z};
    state.pos_avail = true;

    state.q_nb = {msg->transforms[0].rotation.w,
                  msg->transforms[0].rotation.x,
                  msg->transforms[0].rotation.y,
                  msg->transforms[0].rotation.z};

    /* Wrench is used for acceleration */
    if (!msg->wrench.empty())
    {
        state.acc = {msg->wrench[0].force.x,
                     msg->wrench[0].force.y,
                     msg->wrench[0].force.z};
    }
}
void TvcControlRos2_sim::joyCallback(const JoyM::SharedPtr msg)
{
    if (m_VERBOSE >= PrintLevel2) { std::cout << "   joyCallback\n"; }
    /* Joy: left is positive for the horizontal axes. Manual yaw and roll are positive to the LEFT (like manual.thrust
     * and manual.pitch positive up), the high-level modes and TvcControl expect that. */
    manual.yaw = msg->axes[0];
    /* Joy axis: -1 ... 1 with 0 in the center -> 0 ... 1 with 0.5 in the center (about hover), as expected by TvcControl */
    manual.thrust = 0.5 * (msg->axes[1] + 1.0);
    manual_avail = true;
    manual.roll = msg->axes[3];
    manual.pitch = msg->axes[4];

    manual.buttons = msg->buttons[4];
}
void TvcControlRos2_sim::updateStates()
{
    if (state.vel_avail) { state.vel_body = state.q_nb.inverse() * state.velNED; }
}

void TvcControlRos2_sim::publish_test_impl()
{
    RosPub<MultiDOFJointStateM> sim_pub = this->create_publisher<MultiDOFJointStateM>("/sim/state", 5);
    RosPub<JoyM> joy_pub = this->create_publisher<JoyM>("/joy", 5);

    /* Wait for publishers/subscribers to be established */
    while (ok() && (sim_pub->get_subscription_count() < 1 ||
                    joy_pub->get_subscription_count() < 1)) { chrono_sleep(std::chrono::milliseconds(1)); }

    /* Prepare and send messages */
    const control::flight::tvc::TestState testState;
    MultiDOFJointStateM simMsg{};
    {
        simMsg.header.stamp = rclcpp::Node::now();

        simMsg.twist.resize(1);
        simMsg.twist[0].linear.x = testState.vel_bodyFRD(0);
        simMsg.twist[0].linear.y = testState.vel_bodyFRD(1);
        simMsg.twist[0].linear.z = testState.vel_bodyFRD(2);

        simMsg.twist[0].angular.x = testState.ratesFRD(0);
        simMsg.twist[0].angular.y = testState.ratesFRD(1);
        simMsg.twist[0].angular.z = testState.ratesFRD(2);

        simMsg.transforms.resize(1);
        simMsg.transforms[0].translation.x = testState.posNED(0);
        simMsg.transforms[0].translation.y = testState.posNED(1);
        simMsg.transforms[0].translation.z = testState.posNED(2);

        simMsg.transforms[0].rotation.w = testState.q_ned_b.w();
        simMsg.transforms[0].rotation.x = testState.q_ned_b.x();
        simMsg.transforms[0].rotation.y = testState.q_ned_b.y();
        simMsg.transforms[0].rotation.z = testState.q_ned_b.z();

        simMsg.wrench.resize(1);
        simMsg.wrench[0].force.x = testState.accFRD(0);
        simMsg.wrench[0].force.y = testState.accFRD(1);
        simMsg.wrench[0].force.z = testState.accFRD(2);

    }
    JoyM joyMsg{};
    {
        joyMsg.axes.resize(8);
        joyMsg.axes[0] = (float) testState.manual.yaw;
        joyMsg.axes[1] = (float) testState.manual.thrust;
        joyMsg.axes[3] = (float) testState.manual.roll;
        joyMsg.axes[4] = (float) testState.manual.pitch;

        joyMsg.buttons.resize(13);
    }

    /* Publish messages a couple of times to make sure they are received) */
    for (unsigned i = 0; i < 5; i++)
    {
        sim_pub->publish(simMsg);
        joy_pub->publish(joyMsg);

        update_in();
    }

}
void TvcControlRos2_sim::print_test_res_impl()
{
    std::cout << "Command: "
              << command.dR << ", "
              << command.dP << ", "
              << command.dF << ", "
              << command.dFdiff << "\n";
}
