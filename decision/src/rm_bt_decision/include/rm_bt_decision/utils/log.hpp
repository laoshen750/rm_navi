#pragma once

#include <string>

namespace rm_bt_decision::detail {
enum class TreeKind { NAV, STANCE, RESOURCE };
inline void logTransition(TreeKind, const std::string &, bool, const std::string &, const std::string & = {}) {}
}
