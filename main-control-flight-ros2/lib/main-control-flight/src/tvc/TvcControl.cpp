#include "main_control_flight/tvc/TvcControl.hpp"

using namespace control::flight::tvc;

/** Protected members ============================================================================ **/
void TvcControl::init_impl()
{
    std::cout << "[TVC Control]\n";

/* Init controllers, gains, etc. */

}
void TvcControl::test_impl()
{
    /* Populate states with meaningful values */
    const TestState testState;

    state.pos = testState.posNED;
    state.pos_avail = true;

    state.q_nb = testState.q_ned_b;

    state.vel_body = testState.vel_bodyFRD;
    state.velNED = state.q_nb * state.vel_body;
    state.timestamp = SteadyClock::now();
    state.vel_avail = true;

    state.rates = testState.ratesFRD;
    state.acc = testState.accFRD;

    state.windEst = testState.windEstNE;
    state.windEst_avail = true;

    manual = testState.manual;

    run_once();
}

void TvcControl::compute_control_impl()
{
    command = {};
    command_valid = false;

    updateEulerAngles();

    // Activate main control?
    main_control_wasActive = main_control_isActive;
    if (activeParser.activation_mode == ActiveParser::TAP)
    {
        // Variant 1: Toggle active/inactive
        bool manual_toggle = activeParser.wants_active_tap<uint>(manual.buttons, ActiveParser::GREATER, 0);
        if (manual_toggle) { main_control_isActive = !main_control_isActive; }
    }
    else //if (activeParser.activation_mode == ActiveParser::HOLD)
    {
        // Variant 2: Keep pressed = active
        bool manual_toggle = activeParser.wants_active_hold<uint>(manual.buttons, ActiveParser::GREATER, 0);
        main_control_isActive = manual_toggle;
    }

    if (main_control_isActive)
    {
        if (!main_control_wasActive)
        {
            /* Transition to ACTIVE */
            printModeChange("\nMAIN CONTROL ACTIVE ---------------------------------------\n");
            printModeChange(m_control_mode.get_string());
        }
        // Do every time while activated
        control_flight_high_level();
        control_flight_low_level();
    }
    else
    {
        if (main_control_wasActive)
        {
            /* Transition to INACTIVE */
            printModeChange("\nMAIN CONTROL INACTIVE ---------------------------------------\n");
            std::cout << "(manual passthrough)\n";
        }
        // Run controller anyway but don't publish the commands
        //control_flight_high_level();
        //control_flight_low_level();
        //command_valid = false;
    }

    // Prepare command to be published
    prepareCommand();

    // Loop modules
    m_control_mode.spin_once();
}

bool TvcControl::evaluate_mpc_active()
{
    mpc_wasInhibit = mpc_inhibit;
    mpc_wasActive = mpc_active;

    const unsigned mpc_age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            SteadyClock::now() - mpc_command_stamp).count();
    bool mpc_avail = (mpc_age_ms < 60);

    if (mpc_avail)
    {
        if (!mpc_wasAvail && (!mpc_armed || mpc_inhibit)) { std::cout << "MPC avail\n"; }

        if (mpc_inhibit)
        {
            /* Check condition for disabling inhibit */
            const unsigned mpc_inhibit_age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                    SteadyClock::now() - mpc_inhibit_stamp).count();

            if (mpc_inhibit_age_ms > 5000) // Disable inhibit after 5s (and MPC avail)
            {
                mpc_inhibit = false;
                //if (mpc_wasInhibit) { std::cout << "MPC not inhibit\n"; }
            }
        }

        /* Evaluate MPC active */
        mpc_active = (main_control_isActive && !mpc_inhibit && mpc_armed);
    }
    else
    {
        if (mpc_wasAvail && !mpc_armed) { std::cout << "MPC not avail (" << mpc_age_ms << " ms since last)\n"; }

        mpc_active = false;

        /* Inhibit MPC for a while */
        mpc_inhibit = true;
        mpc_inhibit_stamp = SteadyClock::now();
    }

    if (mpc_active && !mpc_wasActive) { std::cout << "MPC active\n"; }

    if (!mpc_active && mpc_wasActive) { std::cout << "MPC not active (" << mpc_age_ms << " ms since last)\n"; }
    if (mpc_inhibit && !mpc_wasInhibit) { std::cout << "MPC inhibit\n"; }

//    std::cout << "DEBUG MPC: avail " << mpc_avail << " (" << mpc_wasAvail << "), "
//              << "inh " << mpc_inhibit << " (" << mpc_wasInhibit << "), "
//              << "act " << mpc_active << " (" << mpc_wasActive << ")" << "\n";

    mpc_wasAvail = mpc_avail;
    return mpc_active;
}
void TvcControl::prepareCommand()
{
    //std::cout << "prep command: man, com: " << manual.roll << ", " << command.dR << "\n";
    if (!command_valid)
    {
        /* We always publish actuator_control messages, so that we can switch into PX4's offboard mode.
         * Before offboard mode is active, we give through manual controls. Like this, there is no jump switching
         * from PX4 MANUAL mode to active offboard mode.
         */
        command.dR = manual.roll;
        command.dP = manual.pitch;
        command.dF = manual.thrust;
        command.dFdiff = manual.yaw;
    }

    /* Constrain thrust command for safety */
    command.dF = constrain(command.dF, 0.3, 0.8);

    /* Ensure command is within bounds. PX4 would anyway clip it afterwards, but we will not log that,
     * so we have to ensure consistency with this command. */
    command.dR = constrain(command.dR, -1, 1);
    command.dP = constrain(command.dP, -1, 1);
    command.dF = constrain(command.dF, 0, 1);
    command.dFdiff = constrain(command.dFdiff, -1, 1);
}

/** Private use ============================================================================== **/
void TvcControl::updateEulerAngles()
{
    /* Quat to euler angles*/
    T_b_ned = state.q_nb.inverse().toRotationMatrix();
    att = {atan2(T_b_ned(1, 2), T_b_ned(2, 2)),
           -asin(T_b_ned(0, 2)),
           atan2(T_b_ned(0, 1), T_b_ned(0, 0))};
}

void TvcControl::control_flight_complete()
{
    pos_ref(0) += 0.1 * manual.pitch;
    pos_ref(1) += 0.1 * manual.roll;
    pos_ref(2) += -0.1 * manual.thrust;
    heading_ref += radians(2) * manual.yaw;

    //std::cout << "Ref pos: " << pos_ref.transpose() << ", ref hdg: " << degrees(heading_ref) << " deg\n";

    /** Control position with velocity **/
    const double pos_err_lim = 2.0;
    const Vector3 pos_errcon = constrain(pos_ref - state.pos, -pos_err_lim, pos_err_lim);

    velNED_ref = pos_errcon / 1.3;

    /** Control velocity with acceleration **/
    const double vel_err_lim = 2.0;
    const Vector3 n_vg_errcon = constrain(velNED_ref - state.velNED, -vel_err_lim, vel_err_lim);

    n_acc_ref = Vector3(0, 0, -9.81) + n_vg_errcon / 0.4;

    /** Control acceleration with force pointing (attitude) **/
    // Keep acceleration reference upward (don't accelerate faster than approx. free fall)
    const double n_accD_refcon = std::min(-0.05, n_acc_ref(2));

    // Limit pointing angle, assuming n_accD_sp_constrained is always negative
    const double pointing_lim = radians(30.0);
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

    const Vector3 pointing_ref = n_acc_refcon.normalized();

    /** Control pointing with angular velocity **/
    // Transform pointing to body frame and compute the closest angle error
    const Vector3 Gamma_ref = state.q_nb.inverse() * pointing_ref;
    const Vector3 Gamma0(0.0, 0.0, -1.0);
    const Vector3 n0ref = Gamma0.cross(Gamma_ref).normalized();

    const double angle_0ref = std::acos(Gamma0.dot(Gamma_ref));
//    std::cout << " angle_0ref " << angle_0ref << ", " << n0ref.transpose() << "\n";

    const double angle_0ref_lim = radians(30.0);
    const double rates_ref_max = radians(180.0);
    Vector3 rates_refcon(0, 0, 0);
    if (angle_0ref > 0)
    {
        rates_refcon = n0ref *
                       rates_ref_max / angle_0ref_lim * constrain(angle_0ref, -angle_0ref_lim, angle_0ref_lim);
    }

    /** Control heading with angular velocity **/
    const double heading_err_lim = radians(50);
    const double heading_err = getShortestangleErr(heading_ref, att(2));

    const double scaling = 1.0 - std::abs(constrain(angle_0ref, -angle_0ref_lim, angle_0ref_lim) / angle_0ref_lim);
    const double heading_err2 = scaling * heading_err;
    rates_refcon(2) = radians(180.0) / heading_err_lim * constrain(heading_err2, -heading_err_lim, heading_err_lim);
//        std::cout << "orth:" << orth.transpose() << ", "
//                  << "pointang: " << degrees(abs_pointing) << ", "
//                  << "hdgerr: " << heading_err << ", "
//                  << "hdgerr2: " << heading_err2 << "\n";

    /** Control angular velocity with actuators **/
    const Vector3 rates_err = rates_refcon - state.rates;
    const double dR = -0.4 * rates_err(0); // Deflection [rad]
    const double dP = -0.4 * rates_err(1); // Deflection [rad]
    command.dFdiff = -5.0 * rates_err(2); // Differential throttle [-1 ... 1]
//        std::cout << "hdg_err: " << degrees(heading_err) << ", "
//                  << "wz: " << degrees(rates_sp(2)) << ", "
//                  << "wzerr: " << degrees(rates_err(2)) << "\n";

    /** Control linear acceleration with throttle **/
    const double dF_feedforward = 0.65 * n_acc_refcon.norm() / 9.81;
    const double df_feedback = 1.0 * -n_vg_errcon(2);
    command.dF = dF_feedforward + df_feedback; // Throttle [0 ... 1]
//    std::cout << "acc_spc: " << n_acc_refcon.transpose() << ", "
//              //                  << "pointing_sp: " << pointing_sp.transpose() << ", "
//              << "rates_spc: " << rates_refcon.transpose() << ", "
//              << "dRP: " << dR << " " << dP << "\n";

//        std::cout << "Gam_sp: " << Gamma_sp.transpose().array() << ", "
//                  << "Gam: " << Gamma0.transpose() << ", "
//                  << "dR: " << degrees(dR) << "\n";

    command.dR = dR / radians(15.0); // Normalized [-1 ... 1]
    command.dP = dP / radians(15.0); // Normalized [-1 ... 1]
    command_valid = true;
}

void TvcControl::control_flight_high_level()
{
    heading_ref_valid = false;
    pos_ref_valid = false;

    velNED_ref = {0, 0, 0};
    velNED_ref_valid = false;

    n_acc_ref = {0, 0, -9.81};
    n_acc_ref_valid = false;

    rates_ref = {0, 0, 0};
    rates_ref_valid = false;

    /** High-level references **/
    const double centered_manual_thrust = (manual_avail ?
                                           (2.0 * (manual.thrust - 0.5)) : 0); // Deflection from center

    const double rate_gain = radians(60);
    //std::cout << "manual (" << (manual_avail ? "AVAIL" : "NOT AVAIL") << "): " << manual << "\n";

    /** Position reference **/
    if (m_control_mode() == TvcControlMode::POSITION)
    {
        if (m_control_mode.has_changed()) { printModeChange("POSITION"); }

        /* Position reference increments are given in the heading frame (front defined by the drone's heading),
         * and transformed to NED */
        Eigen::Vector3d hdg_pos_ref_inc(0, 0, 0);
        if (std::abs(manual.pitch) > 0.1) { hdg_pos_ref_inc(0) = 0.05 * manual.pitch; }
        if (std::abs(manual.roll) > 0.1) { hdg_pos_ref_inc(1) = 0.05 * -manual.roll; }
        if (hdg_pos_ref_inc.norm() > 0.0)
        {
            pos_ref.segment<2>(0) += (T3quat(-att(2)) * hdg_pos_ref_inc).segment<2>(0);
            posvel_ref_needs_update = true;
        }
        if (std::abs(centered_manual_thrust) > 0.2)
        {
            pos_ref(2) += -0.05 * centered_manual_thrust;
            posvel_ref_needs_update = true;
            m_diag.pos_ref = pos_ref;
        }
        pos_ref_valid = true;

        /* Constraint position ref to room limits */
        pos_ref = constrain(pos_ref, {-2, -2, -2}, {2, 2, -0.5});

        if (std::abs(manual.yaw) > 0.1)
        {
            heading_ref += radians(2) * -manual.yaw;
            if (heading_ref < 0) { heading_ref += radians(360); }
            if (heading_ref > radians(360)) { heading_ref -= radians(360); }
            posvel_ref_needs_update = true;
        }
        heading_ref_valid = true;

        if (posvel_ref_needs_update)
        {
            int defaultPrecision = std::cout.precision();
            std::cout << std::fixed << std::setprecision(2)
                      << "Pos ref - North " << pos_ref(0) << ", East " << pos_ref(1) << ", Height " << -pos_ref(2)
                      << ", Hdg " << degrees(heading_ref)
                      << std::defaultfloat << std::setprecision(defaultPrecision) << "\n";
        }
    }
    else if (m_control_mode() == TvcControlMode::VELOCITY)
    {
        if (m_control_mode.has_changed()) { printModeChange("VELOCITY"); }

        Eigen::Vector3d hdg_velNED_ref{};
        hdg_velNED_ref(0) = 5.0 * manual.pitch;
        hdg_velNED_ref(1) = 5.0 * -manual.roll;
        hdg_velNED_ref(2) = 5.0 * -centered_manual_thrust;

        /* Velocity reference given in the heading frame (front defined by the drone's heading), transformed to NED */
        velNED_ref = T3quat(-att(2)) * hdg_velNED_ref;
        velNED_ref_valid = true;

        rates_ref(2) = rate_gain * -manual.yaw;

//        if (std::abs(manual.yaw) > 0.1)
//        {
//            heading_ref += radians(2) * -manual.yaw;
//            if (heading_ref < 0) { heading_ref += radians(360); }
//            if (heading_ref > radians(360)) { heading_ref -= radians(360); }
//        }
//        heading_ref_valid = true;

//        if (velNED_ref.norm() > 0.0)
//        {
//            int defaultPrecision = std::cout.precision();
//            std::cout << std::fixed << std::setprecision(2)
//                      << "Vel ref - North " << velNED_ref(0) << ", East " << velNED_ref(1) << ", Dn " << -velNED_ref(2)
//                      << std::defaultfloat << std::setprecision(defaultPrecision) << "\n";
//        }
    }
    else if (m_control_mode() == TvcControlMode::ATTITUDE)
    {
        if (m_control_mode.has_changed()) { printModeChange("ATTITUDE"); }

        Eigen::Vector3d hdg_acc_ref{};
        hdg_acc_ref(0) = 3.0 * manual.pitch;
        hdg_acc_ref(1) = 3.0 * -manual.roll;
        hdg_acc_ref(2) = -9.81 + 9.81 * -centered_manual_thrust;

        n_acc_ref = T3quat(-att(2)) * hdg_acc_ref;
        n_acc_ref_valid = true;

        rates_ref(2) = rate_gain * -manual.yaw;

    }
    else if (m_control_mode() == TvcControlMode::RATES)
    {
        if (m_control_mode.has_changed()) { printModeChange("RATES"); }

        rates_ref(0) = rate_gain * -manual.roll;
        rates_ref(1) = rate_gain * -manual.pitch;
        rates_ref(2) = rate_gain * -manual.yaw;
        rates_ref_valid = true;
    }
    else if (m_control_mode() == TvcControlMode::MANUAL)
    {
        command.dR = manual.roll;
        command.dP = manual.pitch;
        command.dF = manual.thrust;
        command.dFdiff = manual.yaw;
        command_valid = true;
    }
}
void TvcControl::control_flight_low_level()
{
    if (evaluate_mpc_active())
    {
        command = mpc_command;
        command_valid = true;
    }

    if (command_valid) { return; } // Have already valid command

    bool pos_ref_valid_ = pos_ref_valid;
    bool velNED_ref_valid_ = velNED_ref_valid;
    bool n_acc_ref_valid_ = n_acc_ref_valid;
    bool rates_ref_valid_ = rates_ref_valid;

    //std::cout << "LL ";

    /** Control position with velocity **/
    if (pos_ref_valid_)
    {
        //std::cout << "-> POS ";
        const double pos_err_lim = 2.0;
        const Vector3 pos_errcon = constrain(pos_ref - state.pos, -pos_err_lim, pos_err_lim);

        velNED_ref = pos_errcon / 1.3;
        velNED_ref_valid_ = true;
    }

    /** Control velocity with acceleration **/
    double vert_vel_err{0};
    if (velNED_ref_valid_)
    {
        //std::cout << "-> VEL ";
        const double vel_err_lim = 2.0;
        const Vector3 n_vg_errcon = constrain(velNED_ref - state.velNED, -vel_err_lim, vel_err_lim);

        const Vector3 n_acc_ref_ = Vector3(0, 0, -9.81) + n_vg_errcon / 0.8;

        vert_vel_err = n_vg_errcon(2);

        /** Control acceleration with force pointing (attitude) **/
        const double pointing_lim = radians(30.0);
        const Vector3 n_acc_refcon = PositionAttitudeControl::get_acc_constrained_ref(n_acc_ref_, pointing_lim);

        n_acc_ref = n_acc_refcon;
        n_acc_ref_valid_ = true;
    }

    /** Control pointing and heading with angular velocity **/
    if (n_acc_ref_valid_)
    {
        //std::cout << "-> ACC ";
        const Vector3 pointing_ref = n_acc_ref.normalized();
        const Vector3 rates_refcon = PositionAttitudeControl::get_rates_ref(pointing_ref, state.q_nb,
                                                                            heading_ref, att(2),
                                                                            rates_ref(2));
        rates_ref = rates_refcon;
        rates_ref_valid_ = true;

        /** Control linear acceleration with throttle **/
//        std::cout << "n_acc_ref: " << n_acc_ref.transpose() << ", acc: "
//                  << state.acc.transpose() << ", velerr: " << vert_vel_err << "\n";
        const double dF = m_posatt_control.get_thrust(n_acc_ref.norm(), state.acc.norm(), vert_vel_err);
        command.dF = dF; // Throttle [0 ... 1]
    }
    else
    {
        command.dF = manual.thrust;
    }

    if (!rates_ref_valid && !rates_ref_valid_)
    {
        const Vector3 att_ref = {
                radians(20) * -manual.roll,
                radians(20) * -manual.pitch,
                0};
//        std::cout << "BACKUP ATT (REF " << degrees(att_ref).transpose() << "deg)\n";

        rates_ref = (att_ref - att) / 0.4;
        rates_ref(2) = radians(60) * -manual.yaw;

        command.dF = manual.thrust;
        rates_ref_valid_ = true;
    }

    /** Control angular velocity with actuators **/
    if (rates_ref_valid_)
    {
        //std::cout << "-> RATES (" << degrees(rates_ref).transpose() << "deg/s) ";
        const Vector3 dRPY = PositionAttitudeControl::get_angular_control(rates_ref, state.rates);
        command.dR = dRPY(0) / radians(15.0); // Normalized [-1 ... 1]
        command.dP = dRPY(1) / radians(15.0); // Normalized [-1 ... 1]
        command.dFdiff = dRPY(2);

        command_valid = true;
    }

//    std::cout << "\n";

//    std::cout << "acc_spc: " << n_acc_refcon.transpose() << ", "
//              //                  << "pointing_sp: " << pointing_sp.transpose() << ", "
//              << "rates_spc: " << rates_refcon.transpose() << ", "
//              << "dRP: " << dRPY(0) << " " << dRPY(1) << "\n";

//        std::cout << "Gam_sp: " << Gamma_sp.transpose().array() << ", "
//                  << "Gam: " << Gamma0.transpose() << ", "
//                  << "dR: " << degrees(dR) << "\n";

}
