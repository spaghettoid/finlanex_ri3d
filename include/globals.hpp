#pragma once
#include "main.h"

pros::MotorGroup left_mg({1, 2, 3});
pros::MotorGroup right_mg({4, 5, 6});

pros::Controller master(pros::E_CONTROLLER_MASTER);

pros::Motor cascade_motor(15);
pros::Motor arm_motor(8);
pros::Rotation arm_rotation(9);

pros::ADIDigitalOut clamp('A');