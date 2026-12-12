#include "main.h"
#include "lemlib/api.hpp"
#include "lemlib-tarball/api.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/rtos.hpp"
#include <math.h>
#include <algorithm>
#include <cmath>


#pragma region keep

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::MotorGroup left_mg({-1,-2, -3});
pros::MotorGroup right_mg({-4, -5, -6});

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_mg, // left motor group
                              &right_mg, // right motor group
                              10, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
                              360, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);

pros::Imu imu(10);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
pros::Rotation horizontalEnc(1);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(2);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.5);

// lateral motion controller
lemlib::ControllerSettings linearController(10, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            3, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20); // maximum acceleration (slew)

lemlib::ControllerSettings angularController(2, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             10, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0); // maximum acceleration (slew)

lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);


#pragma endregion

#pragma region DR4B

void dr4b_pid(double target_deg, double manual_voltage = 0.0) {
    static pros::Motor left_motor(1);
    static pros::Motor right_motor(-2);
    static pros::Rotation left_rot(3);
    static pros::Rotation right_rot(4);

    constexpr double kP = 180.0;
    constexpr double kI = 2.0;
    constexpr double kD = 12.0;
    constexpr double kF = 0.0;
    constexpr double i_zone = 8.0;
    constexpr double max_i = 1500.0;
    constexpr double slew_rate = 3.0;
    constexpr double deadband = 0.75;
    constexpr double min_angle = 0.0;
    constexpr double max_angle = 110.0;

    static bool initialized = false;
    static double ramped_target = 0.0;
    static double integral = 0.0;
    static double prev_angle = 0.0;

    if (!initialized) {
        left_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        right_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        left_rot.reset_position();
        right_rot.reset_position();
        initialized = true;
    }

    double l_deg = left_rot.get_position() / 100.0;
    double r_deg = right_rot.get_position() / 100.0;
    double current_deg = (l_deg + r_deg) / 2.0;

    if (std::abs(manual_voltage) > 500.0) {
        ramped_target = std::clamp(current_deg, min_angle, max_angle);
        integral = 0.0;
        prev_angle = current_deg;
        double manual_output = std::clamp(manual_voltage, -12000.0, 12000.0);
        left_motor.move_voltage(static_cast<int>(manual_output));
        right_motor.move_voltage(static_cast<int>(manual_output));
        return;
    }

    target_deg = std::clamp(target_deg, min_angle, max_angle);
    double diff = target_deg - ramped_target;
    if (std::abs(diff) > slew_rate) {
        ramped_target += (diff > 0.0 ? slew_rate : -slew_rate);
    } else {
        ramped_target = target_deg;
    }

    double error = ramped_target - current_deg;

    if (std::abs(target_deg - current_deg) < deadband && std::abs(diff) < 0.1) {
        integral = 0.0;
        prev_angle = current_deg;
        left_motor.move_voltage(static_cast<int>(kF));
        right_motor.move_voltage(static_cast<int>(kF));
        return;
    }

    if (std::abs(error) < i_zone) {
        integral += error;
        double max_integral = max_i / std::max(kI, 0.001);
        integral = std::clamp(integral, -max_integral, max_integral);
    } else {
        integral = 0.0;
    }

    double velocity = (current_deg - prev_angle) / 0.01;
    prev_angle = current_deg;

    double output = (kP * error) + (kI * integral) - (kD * velocity) + kF;
    output = std::clamp(output, -12000.0, 12000.0);

    left_motor.move_voltage(static_cast<int>(output));
    right_motor.move_voltage(static_cast<int>(output));
}

#pragma endregion

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Calibrating IMU");
	imu.reset();
    pros::delay(2000);
	pros::lcd::set_text(1, "IMU Calibrated");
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
ASSET(path_auton_v1_2_txt);

void autonomous() {
    int n = 1; // 1-based path number

    static const char* path_names[] = {"Path 1", "Path 2", "Path 3", "Path 4", "Path 5"};
    lemlib_tarball::Decoder decoder(path_auton_v1_2_txt);

    chassis.setPose(-32.777, -163.537, 120);

    constexpr int path_count = sizeof(path_names) / sizeof(path_names[0]);
    n = std::clamp(n, 1, path_count);

    chassis.follow(decoder[path_names[n - 1]], 10, 4000);
}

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
	while (true) {
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // move the robot
        chassis.arcade(leftY, rightX);                   // Sets right motor voltage
		pros::delay(10);                               // Run for 20 ms then update
	}
}