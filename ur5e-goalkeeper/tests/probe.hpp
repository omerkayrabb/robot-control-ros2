/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2
Summary: Stream-based FK probe for independent XML-chain verification.
*/
#pragma once
#include "keeperbot/kinematics.hpp"
namespace keeperbot {
inline constexpr int kProbePrecision = 16;
inline constexpr char kProbeSpace[] = " ";
inline constexpr char kProbeNewline[] = "\n";
int run_probe();
}
