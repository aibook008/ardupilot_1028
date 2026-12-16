// GPLv3. JT-1 static bench data used by the optional legacy JT-1 motor model.
#pragma once

#include <AP_Math/AP_Math.h>

namespace SITL {
namespace JT1MotorTable {
struct Sample { float rpm; float thrust; float power; float torque; };
static constexpr Sample fixed[] = {
    {0,0,0,0},{1778,17.485257f,146.3f,0.559f},{2110,24.487205f,228.4f,0.783f},
    {2369,30.439842f,312.7f,0.980f},{2621,37.235851f,415.4f,1.196f},
    {2874,44.257412f,533.0f,1.428f},{3150,53.54431f,700.6f,1.731f},
    {3423,63.478447f,896.5f,2.051f},{3671,73.079155f,1117.2f,2.386f},
    {3902,82.258179f,1343.8f,2.701f},{4124,91.172424f,1594.7f,3.020f},
    {4326,100.5672f,1870.3f,3.353f},{4527,110.86418f,2172.0f,3.684f},
    {4713,119.28809f,2495.9f,4.019f},{4886,129.3301f,2856.1f,4.363f},
    {5101,141.89242f,3387.7f,4.812f},
};
static constexpr Sample tilt[] = {
    {0,0,0,0},{2827,13.474337f,141.8f,0.369f},{3229,17.495064f,201.9f,0.473f},
    {3680,22.790655f,285.4f,0.609f},{4119,28.684452f,397.5f,0.763f},
    {4495,35.009739f,520.6f,0.925f},{4853,40.658371f,659.0f,1.088f},
    {5232,47.003273f,821.0f,1.252f},{5638,54.691689f,1035.0f,1.466f},
    {6032,61.860348f,1248.6f,1.633f},{6357,69.7547f,1529.4f,1.865f},
    {6714,79.002373f,1818.4f,2.124f},{7001,87.622421f,2120.3f,2.342f},
    {7319,94.742043f,2445.2f,2.551f},{7610,101.263466f,2770.1f,2.741f},
    {7994,109.775642f,3262.5f,3.002f},
};
inline Sample lookup(float command, bool tilting)
{
    const Sample *table = tilting ? tilt : fixed;
    const float pct = constrain_float(command, 0, 1) * 100;
    const uint8_t hi = pct <= 30 ? 1 : MIN(15, 1 + uint8_t(ceilf((pct - 30) / 5)));
    const float lo_pct = hi == 1 ? 0 : 30 + (hi - 2) * 5;
    const float hi_pct = 30 + (hi - 1) * 5;
    const float f = (pct - lo_pct) / (hi_pct - lo_pct);
    const Sample &a = table[hi-1];
    const Sample &b = table[hi];
    return {a.rpm + f*(b.rpm-a.rpm), a.thrust + f*(b.thrust-a.thrust),
            a.power + f*(b.power-a.power), a.torque + f*(b.torque-a.torque)};
}
} // namespace JT1MotorTable
} // namespace SITL
