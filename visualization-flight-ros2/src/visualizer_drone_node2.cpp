#include "visualization_flight_ros2/VisualizerDroneRos2.hpp"

int main(int argc, char **argv)
{
    /* Init node */
    rclcpp::init(argc, argv);

    visualization_ros2::flight::DroneVisualizer droneVisualizer("visualizer_drone");
    droneVisualizer.run();

    rclcpp::shutdown();

    return EXIT_SUCCESS;
}
