#include "vex.h"
#include "architecture/robot.h"
#include <iostream> 

#include "streams/supersystem.h"
#include "subsystems/drivebase.h"
#include "streams/odometry.h"
#include "subsystems/claw.h" 
#include "subsystems/elevator.h"
#include "subsystems/toggle.h"
#include "subsystems/blocker.h" 

#include "gui/dashboard.h" 

#include "gui/graph.h"  
//#include "gui/pathBoard.h" 


using namespace vex;

competition Competition;
Robot robot;  

//----------------PROTOCOLS TO RUN--------------------

void runTelemetry()
{
  robot.runTelemetryThread();
}

int scheduleCallbacks()
{
  Competition.autonomous([]()
                         { robot.autonControl(); });
  Competition.drivercontrol([]()
                            { robot.driverControl(false); });

  //drawLogo(RobotState::getStateOf("is_team_color_blue"));
  return 0;
}

void testDrive()
{   
  //drawLogo(RobotState::getStateOf("is_team_color_blue"));
  thread telemetryThread = thread(runTelemetry); 
  robot.driverControl(true);
}

void testAuto(vector<CommandInterface *> auton)
{
  robot.setAutonomousCommand(auton);
  thread telemThread = thread(runTelemetry);
  robot.autonControl();
  robot.driverControl(false);
}

void startCommandMatch()
{
  robot.configurateAutonomous();
  thread callBackTrigger = thread(scheduleCallbacks); 
  drawLogo(RobotState::getStateOf("is_team_color_blue"));
  robot.runTelemetryThread();
}

void startSkills(vector<CommandInterface*> auton){ 
   robot.setAutonomousCommand(auton);
   scheduleCallbacks();
   RobotState::manuallyModifyState("is_team_color_blue", false); 
   RobotState::manuallyModifyState("starting_left", true); 
   drawLogo(false);
   runTelemetry();
}

int runGraphics(){   
 
  
  DataSupplier error; 
  error.directory = "graph_data"; 
  error.name = "error"; 
  error.label = "err"; 

  DataSupplier setpoint; 
  setpoint.directory = "graph_data"; 
  setpoint.name = "setpoint"; 
  setpoint.label = "goal"; 

  Graph g = Graph(  
    "Tuning Graph",
    { 
      error, setpoint
    }
  ); 
  

  //Dashboard d = Dashboard(); 
  Sprite::frameLoop(); 
  return 0; 
}

//------------------------------>-------------------------------------------------------------------------------------------------------------------


int main()
{
  Telemetry::inst.registerSubtable( 
    "graph_data", 
    { 
      (EntrySet){"error", EntryType::DOUBLE}, 
      (EntrySet){"setpoint", EntryType::DOUBLE}
    }
  ); 

  vexcodeInit(); 
  
  //--------------------SUBSYSTEM CREATION----------------- 
  
  Odometry odom = Odometry();
  Drivebase drive = Drivebase();
  SuperSystem ss = SuperSystem();
  Claw claw = Claw();
  Elevator elevator = Elevator();
  Toggle toggle = Toggle();
  Blocker blocker = Blocker(); 

  //------------------------------------------------------- 
  
  robot.initialize();
  
  //-------------------RUN PROTOCOLS HERE------------------- 
  
  RobotState::manuallyModifyState("starting_left", false);
  thread g = thread(runGraphics);
  //testDrive();  
  
  testAuto( 
      //elim_wall_run_right() 
      alliance_split_right() 
      //two_pin_alliance_right()
  );   
  
  
  
  
   
 
  
  
  /*
  testAuto( 
    RoutineWrap( 
       {
         ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}), 
         WaitForToggle(),
         FrontRunElevatorSetpoint::getCommand(2.25, 25.4), 
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, -100)), 
         Score(), 

         ManualDrive::driveTank(-50, -25, 350),   
         TurnToHeading::getCommand(207.5),  
         ManualDrive::driveArcade(65, 0, 250), 
         ManualDrive::driveTank(-30, 50, 250),  
         ManualDrive::driveArcade(60, 0, 250),
         Clench(), 
         FrontRunElevatorSetpoint::getCommand(4, 25.4), 
         ManualDrive::driveArcade(0, 77.5, 150), 
         //ManualDrive::driveArcade(-65, 0, 500),  
         DriveForward::getCommand(-500),
         TurnToHeading::getCommand(190),
         DriveIntoGoal(DriveForward::getCommand(TILE_SIZE_MM/2)), 
         Score(),
         ResetPose::getCommand({ResetFace::LEFT}),
         ManualDrive::driveArcade(-60, 0, 250),
         ModifyRobotState::getCommand("robot_state", "inverted", true),
         DriveToSetpoint::getCommand(TILE_SIZE_MM * 3.65, TILE_SIZE_MM * 0.25, RouteType::EUCLIDEAN), 
         ModifyRobotState::getCommand("robot_state", "inverted", false),
         TurnToHeading::getCommand(270 + (270 - 207.5) + 5),  
         ManualDrive::driveArcade(65, 0, 250),
         ManualDrive::driveTank(50, -30, 250),
         ManualDrive::driveArcade(60, 0, 250),

         Clench(), 
         FrontRunElevatorSetpoint::getCommand(4, 25.4), 
         ManualDrive::driveArcade(0, -77.5, 150), 
         ManualDrive::driveArcade(-60, 0, 600),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.4, true, -150)), 
         Score(),
         
       }
    ) 
  );     
  */ 

  
  
  
 
} 
