#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep


pros::Controller controller(pros::E_CONTROLLER_MASTER);

// setup variables
int driveControlSelection = 0;  // 0 -> tank drive, 1 -> single stick arcade, 2 -> dual stick arcade
int autonSelection = 0;         // 0 -> normal, 1 -> skills

bool driveControlSelector = false;
bool colorSelector = false;
bool autonSelector = false;
bool compImage = false;

std::string allianceColor;

//LV_IMAGE_DECLARE(axolotlFire);

// motors + motor groups
pros::Motor rightDrive1(1, pros::MotorGearset::blue);
pros::Motor rightDrive2(2, pros::MotorGearset::blue);
pros::Motor rightDrive3(3, pros::MotorGearset::green);
pros::Motor leftDrive1(4, pros::MotorGearset::blue);
pros::Motor leftDrive2(5, pros::MotorGearset::blue);
pros::Motor leftDrive3(7, pros::MotorGearset::green);

pros::MotorGroup rightDrive({-1, -2, -3});
pros::MotorGroup leftDrive({4, 5, 7});

pros::Motor leftLift(8);
pros::Motor rightLift(-9);

pros::MotorGroup lift({8, -9});

pros::Motor toggle(10);
pros::Motor clawSpinning(11);

// sensors
pros::Optical toggleOptical(12);
pros::Rotation horizontalEncoder(13);
pros::Rotation liftRotation(14);
pros::Distance clawDistance(15);
pros::IMU inertial(16);

// pneumatics
//pros::adi::DigitalOut clawClosing('A');

// using LemLib for drivetrain setup and PID

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftDrive,                   // left motor group
							  &rightDrive,                  // right motor group
							  12.5,                         // 12.5 inch track width
							  lemlib::Omniwheel::NEW_275,   // using new 2.75 inch omnis
							  450,                          // drivetrain rpm is 450 rpm
							  2                             // horizontal drift is 2
);

lemlib::TrackingWheel horizontalTracking(&horizontalEncoder, lemlib::Omniwheel::NEW_2, 0 /*offset to be found*/);

// odometry settings
lemlib::OdomSensors sensors(nullptr,                // vertical tracking wheel 1, unused
  							nullptr,                // vertical tracking wheel 2, unused
  							&horizontalTracking,    // horizontal tracking wheel 1
  							nullptr,                // horizontal tracking wheel 2, unused
  							&inertial               // inertial sensor
);


// lateral PID controller
lemlib::ControllerSettings lateral_controller(0,    // proportional gain (kP)
                                              0,    // integral gain (kI)
                                              0,    // derivative gain (kD)
                                              0,    // anti windup
                                              0,    // small error range, in inches
                                              0,    // small error range timeout, in milliseconds
                                              0,    // large error range, in inches
                                              0,    // large error range timeout, in milliseconds
                                              0     // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(0,    // proportional gain (kP)
                                              0,    // integral gain (kI)
                                              0,    // derivative gain (kD)
                                              0,    // anti windup
                                              0,    // small error range, in inches
                                              0,    // small error range timeout, in milliseconds
                                              0,    // large error range, in inches
                                              0,    // large error range timeout, in milliseconds
                                              0     // maximum acceleration (slew)
);


// create the chassis
lemlib::Chassis chassis(drivetrain,         // drivetrain settings
						lateral_controller, // lateral PID settings
						angular_controller, // angular PID settings
						sensors             // odometry sensors
);

// lift PID
lemlib::PID liftPID(0,      // proportional gain (kP)
                    0,      // integral gain (kI)
                    0,      // derivative gain (kD)
                    0,      // anti windup
                    false   // no sign flip
);

// lift movement using rotational sensor
float desiredPos = 0;
void liftMovement(int liftLevel){
    switch(liftLevel){
        case 0:
            desiredPos = 3100000;
        case 1:
            desiredPos = 1200000;
        case 2:
            desiredPos = -880000;
        case 3:
            desiredPos = -150000;
    }
    float currentPos = liftRotation.get_position();
    float error = desiredPos - currentPos;

    float PIDOutput = liftPID.update(error);
    
    if(PIDOutput > 75){
        PIDOutput = 75;
    }
    else if(PIDOutput < -50){
        PIDOutput = -50;
    }

    lift.move(PIDOutput);
}

// rumbles the controller every 60ms
void controllerRumble() {
    int count = 0;
    if(count % 3 == 0){
        controller.rumble(".");
    }
    count++;
}

void initialize() {
	chassis.calibrate();        // calibrate sensors
	pros::lcd::initialize();    // initialize the lcd
}

void disabled() {}

void competition_initialize() {
    lvgl_init; // initialize lvgl for image display
    compImage = true; // displays the image only during competition
}

void autonomous() {
    if(autonSelection == 1){

    }
}

void opcontrol() {
    // pre-control setup
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    liftRotation.reset();
    toggleOptical.set_led_pwm(75);

    bool clawActive = false;
    float driveTrainConstant = 1;

    int liftLevelCounter = 0;
    bool yNotBeenPressed;
    bool xNotBeenPressed;
    int countY = 0;
    int countX = 0;

    pros::screen::set_pen(RGB2COLOR(255, 255, 255));

    // selector for drivetrain type, alliance color, and autonomous position/type
    while((driveControlSelector && colorSelector && autonSelector) == false){
        pros::screen::erase();

        if(driveControlSelector == false){
            pros::screen::print(pros::E_TEXT_LARGE, 1, "Press A for Tank");
            pros::screen::print(pros::E_TEXT_LARGE, 4, "Press B for Arcade-1S");
            pros::screen::print(pros::E_TEXT_LARGE, 7, "Press X for Arcade-2S");
            controller.print(0, 0, "A = Tank");
            controller.print(1, 0, "B = Arcade-1S");
            controller.print(2, 0, "X = Arcade-2S");
            if(controller.get_digital(DIGITAL_A)){
                driveControlSelection = 0;
                driveControlSelector = true;
                pros::delay(500);
                controller.clear();
            }
            if(controller.get_digital(DIGITAL_B)){
                driveControlSelection = 1;
                driveControlSelector = true;
                pros::delay(500);
                controller.clear();
            }
            if(controller.get_digital(DIGITAL_X)){
                driveControlSelection = 2;
                driveControlSelector = true;
                pros::delay(500);
                controller.clear();
            }
        }
        else if(colorSelector == false){
            pros::screen::print(pros::E_TEXT_LARGE, 1, "Press A for Blue");
            pros::screen::print(pros::E_TEXT_LARGE, 4, "Press B for Red");
            controller.print(0, 0, "A = Blue");
            controller.print(1, 0, "B = Red");
            if(controller.get_digital(DIGITAL_A)){
                allianceColor = "blue";
                colorSelector = true;
                pros::delay(500);
                controller.clear();
            }
            if(controller.get_digital(DIGITAL_B)){
                allianceColor = "red";
                colorSelector = true;
                pros::delay(500);
                controller.clear();
            }
        }
        else if(autonSelector == false){
            pros::screen::print(pros::E_TEXT_LARGE, 1, "Press A for Normal");
            pros::screen::print(pros::E_TEXT_LARGE, 4, "Press B for Skills");
            controller.print(0, 0, "A = Normal");
            controller.print(1, 0, "B = Skills");
            if(controller.get_digital(DIGITAL_A)){
                autonSelection = 0;
                autonSelector = true;
                pros::delay(250);
                controller.clear();
            }
            if(controller.get_digital(DIGITAL_B)){
                autonSelection = 1;
                autonSelector = true;
                pros::delay(250);
                controller.clear();
            }
        }
        pros::delay(55);
    }

    // displays the image only during competition
    /*
    if(compImage == true){
        pros::screen::erase();
        lv_obj_t * img1 = lv_image_create(lv_screen_active());
        lv_image_set_src(img1, &axolotlFire);
        lv_obj_align(img1, LV_ALIGN_CENTER, 0, 0);  
    }
        */

	while((driveControlSelector && colorSelector && autonSelector) == true) {

        if(compImage == false){ 
            double rightDrivePower1 = rightDrive1.get_power(); // outputs the power from the first motor in the right motor group in watts
            double rightDrivePower2 = rightDrive2.get_power(); // outputs the power from the second motor in the right motor group in watts
            double rightDrivePower3 = rightDrive3.get_power(); // outputs the power from the third motor in the right motor group in watts

            double leftDrivePower1 = leftDrive1.get_power(); // outputs the power from the first motor in the left motor group in watts
            double leftDrivePower2 = leftDrive2.get_power(); // outputs the power from the second motor in the left motor group in watts
            double leftDrivePower3 = leftDrive3.get_power(); // outputs the power from the third motor in the left motor group in watts

            double leftLiftPower = leftLift.get_power(); // outputs the power from the left motor in the lift motor group in watts
            double rightLiftPower = rightLift.get_power(); // outputs the power from the right motor in the lift motor group in watts

            // converts all powers into milliwatts (to keep decimals)
            rightDrivePower1 = rightDrivePower1*1000;
            rightDrivePower2 = rightDrivePower2*1000;
            rightDrivePower3 = rightDrivePower3*1000;
            leftDrivePower1 = leftDrivePower1*1000;
            leftDrivePower2 = leftDrivePower2*1000;
            leftDrivePower3 = leftDrivePower3*1000;
            leftLiftPower = leftLiftPower*1000;
            rightLiftPower = rightLiftPower*1000;

            int rightDrivePower1Conversion = rightDrivePower1;
            int rightDrivePower2Conversion = rightDrivePower2;
            int rightDrivePower3Conversion = rightDrivePower3;
            int leftDrivePower1Conversion = leftDrivePower1;
            int leftDrivePower2Conversion = leftDrivePower2;
            int leftDrivePower3Conversion = leftDrivePower3;
            int leftLiftPowerConversion = leftLiftPower;
            int rightLiftPowerConversion = rightLiftPower;

            // uses battery percentage to color the brain screen
            int batteryPercent = pros::battery::get_capacity();

            int red, green;

            if(batteryPercent > 50){
                green = 255;
                red = 510 - (batteryPercent*5.1);
            }
            else if(batteryPercent < 50){
                green = batteryPercent*5.1;
                red = 255;
            }
            else{
                green = 255;
                red = 255;
            }

            // draws the background as the color corresponding to battery charge
            pros::screen::erase();
            pros::screen::set_pen(RGB2COLOR(red, green, 20));
            pros::screen::fill_rect(0, 0, 479, 239);
            pros:: screen::set_pen(RGB2COLOR(255, 255, 255));

            // display data on brain screen
            pros::screen::print(pros::E_TEXT_SMALL, 1, "Data n' Stuff:");
            //pros::screen::print(pros::E_TEXT_SMALL, 2, "Right Drive Motor 1 (Port 1) Power: %dmW", rightDrivePower1Conversion);
            
            pros::screen::print(pros::E_TEXT_SMALL, 2, "Rotational Sensor Angle: %d", liftRotation.get_angle());
            pros::screen::print(pros::E_TEXT_SMALL, 2, "Rotational Sensor Pos: %d", liftRotation.get_position());

            //pros::screen::print(pros::E_TEXT_SMALL, 3, "Right Drive Motor 2 (Port 2) Power: %dmW", rightDrivePower2Conversion); 
            pros::screen::print(pros::E_TEXT_SMALL, 4, "Right Drive Motor 3 (Port 3) Power: %dmW", rightDrivePower3Conversion);
            pros::screen::print(pros::E_TEXT_SMALL, 5, "Left Drive Motor 1 (Port 4) Power: %dmW", leftDrivePower1Conversion);
            pros::screen::print(pros::E_TEXT_SMALL, 6, "Left Drive Motor 2 (Port 5) Power: %dmW", leftDrivePower2Conversion);
            pros::screen::print(pros::E_TEXT_SMALL, 7, "Left Drive Motor 3 (Port 6) Power: %dmW", leftDrivePower3Conversion);
            pros::screen::print(pros::E_TEXT_SMALL, 8, "Left Lift Motor (Port 7) Power: %dmW", leftLiftPowerConversion);
            pros::screen::print(pros::E_TEXT_SMALL, 9, "Right Lift Motor(Port 8) Power: %dmW", rightLiftPowerConversion);
            pros::screen::print(pros::E_TEXT_SMALL, 10, "Battery Percentage: %d%", batteryPercent);
        }

        // slow down for easier claw
        if(clawActive){
            driveTrainConstant = 0.5;
        }
        else{
            driveTrainConstant = 1;
        }
        
        // set up drivetrain control
        if(driveControlSelection == 0){
            int tankLeftY = controller.get_analog(ANALOG_LEFT_Y)*driveTrainConstant;
            int tankRightY = controller.get_analog(ANALOG_RIGHT_Y)*driveTrainConstant;        
            chassis.tank(tankRightY, tankLeftY);    // creates a tank drive scheme
        }
        else if(driveControlSelection == 1){
            int arcadeLeftY = controller.get_analog(ANALOG_LEFT_Y)*driveTrainConstant;
            int arcadeLeftX = controller.get_analog(ANALOG_LEFT_X)*driveTrainConstant;
            chassis.arcade(arcadeLeftY, arcadeLeftX);   // creates a single stick arcade drive scheme
        }
        else if(driveControlSelection == 2){
            int arcadeLeftY = controller.get_analog(ANALOG_LEFT_Y)*driveTrainConstant;
            int arcadeRightX = controller.get_analog(ANALOG_RIGHT_X)*driveTrainConstant;
            chassis.arcade(arcadeLeftY, arcadeRightX);  // creates a dual stick arcade drive scheme
        }

        // basic lift control
        if(controller.get_digital(DIGITAL_R1)){
            lift.move(75);
        }
        else if(controller.get_digital(DIGITAL_R2)){
            lift.move(-50);
        }
        else{
            lift.move(0);
        }

        // auto lift control
        if(controller.get_digital(DIGITAL_Y)){
            countY++;
            if(countY % 10 == 0){
                yNotBeenPressed = true;
            }
            else{
                yNotBeenPressed = false;
            }
        }

        if(controller.get_digital(DIGITAL_X)){
            countX++;
            if(countX % 10 == 0){
                xNotBeenPressed = true;
            }
            else{
                xNotBeenPressed = false;
            }
        }

        if(controller.get_digital(DIGITAL_Y)){
            if(yNotBeenPressed){
                liftLevelCounter++;
            }
            liftMovement(liftLevelCounter);
        }

        if(controller.get_digital(DIGITAL_X)){
            if(xNotBeenPressed){
                liftLevelCounter--;
            }
            liftMovement(liftLevelCounter);
        }

        pros::screen::print(pros::E_TEXT_SMALL, 11, "Lift Counter Mem: %d", liftLevelCounter);

        // automatically toggles until it reaches the desired color
        if(controller.get_digital(DIGITAL_A)){
            if(allianceColor == "blue"){
                if(toggleOptical.get_hue() < 100 || toggleOptical.get_hue() > 220){
                    toggle.move(-127);
                }
                else{
                    controllerRumble();
                    toggle.move(0);
                }
            }
            else if(allianceColor == "red"){
                if(toggleOptical.get_hue() < 5 || toggleOptical.get_hue() > 20){
                    toggle.move(-127);
                }
                else{
                    controllerRumble();
                    toggle.move(0);
                }
            }
        }
        else{
            toggle.move(0);
        }

        // basic claw control
        if(controller.get_digital(DIGITAL_L1)){
            clawSpinning.move(127);
            clawActive = true;
        }
        else if(controller.get_digital(DIGITAL_L2)){
            clawSpinning.move(-127);
            clawActive = true;
        }
        else{
            clawSpinning.move(0);
            clawActive = false;
        }

		pros::delay(20);	// 20 ms delay to save resources
	}
}