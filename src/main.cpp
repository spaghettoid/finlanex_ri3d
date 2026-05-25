#include "main.h"

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Hello PROS User!");

	pros::lcd::register_btn1_cb(on_center_button);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */

void opcontrol() {
	PID arm_pid(0.5, 0, 15.0);
	int arm_out_deg = -2150;
	int arm_in_deg = 0;
	int arm_set_point;
	bool arm_in = true;

	PID  cascade_pid(0.3, 0, 0.0);
	int  cascade_high_deg = 6300;
	int  cascade_low_deg = 0;
	int  cascade_set_point = cascade_low_deg;
	bool cascade_low = true;

	bool claw_closed = false;

	while (true) {
		// cascade.move(master.get_analog(ANALOG_LEFT_Y));

		if (master.get_digital_new_press(DIGITAL_R1)) {
			arm_in = !arm_in;
		}

		if (arm_in) {
			arm_set_point = arm_in_deg;
		} else {
			arm_set_point = arm_out_deg;
		}

		double arm_error = arm_set_point - arm_motor.get_position();
		arm_motor.move(arm_pid.update(arm_error, 20));

		// if (master.get_digital_new_press(DIGITAL_L2)) {
		// 	cascade_low = !cascade_low;
		// }

		// if (cascade_low) {
		// 	cascade_set_point = cascade_low_deg;
		// } else {
		// 	cascade_set_point = cascade_high_deg;
		// }

		if (master.get_digital(DIGITAL_L2)) { //lift up
			cascade_set_point += 50;
			if (cascade_set_point > cascade_high_deg) {
				cascade_set_point = cascade_high_deg;
			}
		} else if (master.get_digital(DIGITAL_L1)) { //score down
			cascade_set_point = cascade_low_deg;
		}

		//actuate clamp
		if (master.get_digital(DIGITAL_R2)) {
			claw_closed = !claw_closed;
			clamp.set_value(claw_closed);
		}

		double cascade_error = cascade_set_point - cascade_motor.get_position();
		cascade_motor.move(cascade_pid.update(cascade_error, 20));

		pros::lcd::print(3, "%lf pos%lf", cascade_error, cascade_motor.get_position());

		pros::delay(20);                               // Run for 20 ms then update
	}
}