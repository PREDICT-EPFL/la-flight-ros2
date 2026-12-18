#ifndef SRC_TVCTYPES_HPP
#define SRC_TVCTYPES_HPP

#include <iostream>

#include "main_control_common/ControlTypes.hpp"

namespace tvc_types {

/* Manual */
template<typename T  = double>
struct Manual_s
{
    T roll{0};          // RC roll stick position, range: -1 ... 1, positive: right
    T pitch{0};         // RC pitch stick position,  range: -1 ... 1, positive: down
    T thrust{0};        // RC throttle stick position,  range: 0 ... 1, positive: +thrust
    T yaw{0};           // RC yaw stick position,  range: -1 ... 1, positive: right
    uint buttons{0};

    Manual_s() = default;

    Manual_s(const T &rollInit, const T &pitchInit, const T &thrustInit, const T &yawInit, const uint &buttonsInit) :
            roll(rollInit), pitch(pitchInit), thrust(thrustInit), yaw(yawInit), buttons(buttonsInit) {}
};
using Manual = Manual_s<double>;

template<typename T  = double>
std::ostream &operator<<(std::ostream &os, const Manual_s<T> &manual)
{
    os << "roll: " << manual.roll << ", pitch: " << manual.pitch << ","
       << "thrust: " << manual.thrust << ", yaw: " << manual.yaw << ", buttons: " << manual.buttons;
    return os;
}

/* TvcCommand - commands to be passed through by the Flight Controller Boards to the servos */
template<typename T = double>
struct TvcCommand_s
{
    T dR{0};      // Positive: Thrust angle deflection around roll axis
    T dP{0};      // Positive: Thrust angle deflection around pitch axis
    T dF{0};      // Positive: +thrust
    T dFdiff{0};  // Positive: right?

    TvcCommand_s() = default;

    TvcCommand_s(const T &dRinit, const T &dPinit, const T &dFinit, const T &dFdiffinit) :
            dR(dRinit), dP(dPinit), dF(dFinit), dFdiff(dFdiffinit) {}
};
using TvcCommand = TvcCommand_s<double>;

template<typename T = double>
std::ostream &operator<<(std::ostream &os, const TvcCommand_s<T> &command)
{
    os << "dR: " << command.dR << ", dP: " << command.dP << ", dF: " << command.dF << ", dFdiff: " << command.dFdiff;
    return os;
}

} // namespace tvc_types

#endif //SRC_TVCTYPES_HPP
