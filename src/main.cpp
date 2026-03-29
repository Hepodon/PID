#include "main.h"
#include "liblvgl/llemu.hpp"
#include "pros/misc.h"

using namespace pros;

Motor leftM(0);
Motor rightM(0);

IMU imu(0);
IMU imu2(0);

Controller userInput(E_CONTROLLER_MASTER);

double kP = 1.0;
double kI = 0.0;
double kD = 0.0;

double integral = 0;
double last_error = 0;

enum PIDType { P, PI, PD, PID };
PIDType mode = P;

void resetPID() {
  integral = 0;
  last_error = 0;
}

double computePID(double target, double current) {
  double dt = 0.005;
  double error = target - current;

  double P_term = kP * error;
  double I_term = 0;
  double D_term = 0;

  if (mode == PI || mode == PID) {
    integral += error * dt;
    I_term = kI * integral;
  }

  if (mode == PD || mode == PID) {
    double derivative = (error - last_error) / dt;
    D_term = kD * derivative;
  }

  last_error = error;

  return P_term + I_term + D_term;
}

void initialize() {
  pros::lcd::initialize();
  imu.reset();
  imu2.reset();

  while (imu.is_calibrating() && imu2.is_calibrating()) {
    delay(20);
  }
}

double power = 0;
double angle = 0;

Task printer([] {
  while (true) {
    lcd::print(2, "Mode: %d", mode);
    lcd::print(3, "Angle: %.2f", angle);
    lcd::print(4, "Power: %.2f", power);

    delay(100);
  }
});

double target = 0;
double turn = 0;

void opcontrol() {
  while (true) {

    if (userInput.get_digital_new_press(DIGITAL_UP)) {
      mode = P;
      resetPID();
    }
    if (userInput.get_digital_new_press(DIGITAL_RIGHT)) {
      mode = PI;
      resetPID();
    }
    if (userInput.get_digital_new_press(DIGITAL_DOWN)) {
      mode = PD;
      resetPID();
    }
    if (userInput.get_digital_new_press(DIGITAL_LEFT)) {
      mode = PID;
      resetPID();
    }

    target = userInput.get_analog(ANALOG_LEFT_Y) / 10.0;
    turn = userInput.get_analog(ANALOG_RIGHT_X) / 12.7;

    angle = (imu.get_pitch() + imu2.get_pitch()) / 2.0;

    power = computePID(target, angle);

    leftM.move(power + turn);
    rightM.move(power - turn);

    delay(5);
  }
}