#include "main_control_flight_ros2/TvcControlRos2.hpp"

int main(int argc, char **argv)
{
    /* Init node */
    rclcpp::init(argc, argv);

    using namespace control_ros2::flight::tvc;
//    {
//        TvcControlRos2_sim tvcControlRos2("tvc_control_ros2_test");
//        tvcControlRos2.test_ros();
//    }
//    std::cout << "\n";
    {
        TvcControlRos2_sim tvcControlRos2("tvc_control_test");
//        while (rclcpp::ok())
        {
            tvcControlRos2.test_ros();
            chrono_sleep(std::chrono::milliseconds(100));
        }
    }
    std::cout << "\n";

    rclcpp::shutdown();

    return EXIT_SUCCESS;
}
