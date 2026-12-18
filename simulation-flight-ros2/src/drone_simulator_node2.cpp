#include "simulation_flight_ros2/FlightSimulatorRos2.hpp"
#include "model_flight/RocketDynamicsEigen.hpp"
// #include "model_flight/RocketDynamicsCasadi.hpp"

/* Simulator node of the TVC drone/rocket (variants tvc1, tvc2). Default model parameters: tvc2.yaml */
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    const double air_density_ground = 1.1589; // Standard atmosphere at 468 meters

    simulation_ros2::flight::FlightSimulatorRos2 droneSimRos2("drone_simulator_node");
    droneSimRos2.declare_parameter<std::string>("variant", "tvc2"); // Default variant of this node
    droneSimRos2.p_atmosphere.airDensity_ground = air_density_ground; // Static param, before aircraft setup

    /* For tvc1 use flight_model::rocket_casadi::TvcRocket and variant:=tvc1 */
    using Aircraft = flight_model::rocket::TvcRocketWithGimbal;
    droneSimRos2.setup_eigen_aircraft<Aircraft>(droneSimRos2.get_rosparam_model_params_filepath());

    // using Aircraft = flight_model::rocket_casadi::TvcRocketWithGimbal;
    // droneSimRos2.setup_casadi_aircraft<Aircraft>(droneSimRos2.get_rosparam_model_params_filepath());

    droneSimRos2.p_sim_opts.actuator_dynamics = false;
    droneSimRos2.p_sim_opts.tether = false;

    Eigen::VectorXd init_state = droneSimRos2.get_rosparam_init_state();
    droneSimRos2.set_partial_state(init_state);

    Eigen::VectorXd init_control = droneSimRos2.get_rosparam_init_control();
    droneSimRos2.set_partial_control(init_control);

    droneSimRos2.run();

    rclcpp::shutdown();

    return EXIT_SUCCESS;
}
