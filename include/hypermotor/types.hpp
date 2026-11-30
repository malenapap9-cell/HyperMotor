#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace hypermotor {

inline constexpr double R_UNIV = 8314.462618;   // J / (kmol * K)
inline constexpr double G0 = 9.80665;           // m / s^2
inline constexpr double P_ATM = 101325.0;       // Pa
inline constexpr double PI = 3.14159265358979323846;

enum class AlertLevel {
    Info = 0,
    Warning = 1,
    Error = 2
};

enum class AlertType {
    Geometry = 0,
    Constraint = 1,
    Value = 2
};

struct SimAlert {
    AlertLevel level = AlertLevel::Info;
    AlertType type = AlertType::Value;
    std::string location;
    std::string message;
};

enum class InhibitedEnds {
    Neither = 0,
    Top = 1,
    Bottom = 2,
    Both = 3
};

inline std::string inhibitedEndsToString(InhibitedEnds ends) {
    switch (ends) {
        case InhibitedEnds::Neither: return "Neither";
        case InhibitedEnds::Top:     return "Top";
        case InhibitedEnds::Bottom:  return "Bottom";
        case InhibitedEnds::Both:    return "Both";
    }
    return "Neither";
}

inline InhibitedEnds inhibitedEndsFromString(const std::string& s) {
    if (s == "Top") return InhibitedEnds::Top;
    if (s == "Bottom") return InhibitedEnds::Bottom;
    if (s == "Both") return InhibitedEnds::Both;
    return InhibitedEnds::Neither;
}

enum class UnitSystem {
    SI = 0,
    Imperial = 1
};

} // namespace hypermotor
