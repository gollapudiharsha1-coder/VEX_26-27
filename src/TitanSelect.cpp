#include "main.h"
#include "titanselect/titanselect.hpp"
#include "lemlib/api.hpp" // IWYU pragma: keep
extern lemlib::Chassis chassis;
#include "TitanReset/TitanReset.hpp"
extern tr_chassis dsr_system;

void red_left_auton()
{
dsr_system.perform_dsr_init(tr_quadrant::NEG_NEG, 90);
claw_rotator.set_zero_position(0);
claw.move(127);
claw_rotator.move_absolute(330, 127);
chassis.moveToPose(-51, -17, 150, 10000);
claw.move(-127);

}

void blue_right_auton()
{
    //Some super cool auton code.
}

void blue_left_auton()
{
    //Some super cool auton code.
}

void red_right_auton()
{
    //Some super cool auton code.
}
void SAWP()
{
    //Some super cool auton code.
}
void Angular_PID_test()
{
    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    // turn to face heading 90 with a very long timeout
    chassis.turnToHeading(90, 100000);
}
void Lateral_PID_test()
{
    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    // move 48" forwards
    chassis.moveToPoint(0, 48, 10000);
}

ts::auton rl("Red Left", red_left_auton);
ts::auton br("Blue Right", blue_right_auton);
ts::auton rr("Red Right", red_right_auton);
ts::auton bl("Blue Left", blue_left_auton);
ts::auton sawp("SAWP", SAWP);
ts::auton angular_pid_test("Angular PID Test", Angular_PID_test);
ts::auton lateral_pid_test("Lateral PID Test", Lateral_PID_test);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void autonomous() {
	ts::selector::get()->run_selected_auton();
}
