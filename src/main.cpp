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
  robot.driverControl(true); 
}

void runAuto(vector<CommandInterface *> auton, bool startingLeft, bool colorBlue){  
  RobotState::manuallyModifyState("starting_left", startingLeft); 
  RobotState::manuallyModifyState("is_team_color_blue", colorBlue);
  robot.setAutonomousCommand(auton); 
  Competition.autonomous([]()
                         { robot.autonControl(); }); 
  Competition.drivercontrol([](){robot.stopEverything();});
  runTelemetry();
}

void startCommandMatch()
{
  robot.configurateAutonomous();
  thread callBackTrigger = thread(scheduleCallbacks); 
  drawLogo(RobotState::getStateOf("is_team_color_blue"));
  robot.runTelemetryThread();
}

void startSkills(){ 
   RobotState::manuallyModifyState("is_team_color_blue", false); 
   RobotState::manuallyModifyState("starting_left", true);
   robot.setAutonomousCommand(RobotState::getStateOf("field_type_is_vex") ? vex_auto_skills() : recf_auto_skills());
   scheduleCallbacks(); 
   drawLogo(false);
   runTelemetry();
}

int runGraphics(){   
  /*
  DataSupplier error; 
  error.directory = "graph_data"; 
  error.name = "error";
  error.label = "err";
 
  
  DataSupplier setpoint;
  setpoint.directory = "graph_data"; 
  setpoint.name = "setpoint";
  setpoint.label = "goal";
  */  

  DataSupplier xRes;
  xRes.directory = "graph_data"; 
  xRes.name = "x_residual";
  xRes.label = "XR"; 

  DataSupplier yRes;
  yRes.directory = "graph_data"; 
  yRes.name = "y_residual";
  yRes.label = "YR"; 

  DataSupplier wallDiff; 
  wallDiff.directory = "graph_data"; 
  wallDiff.name = "candidate_diff"; 
  wallDiff.label = "wall_diff"; 


  Graph g = Graph(
    "Tuning Graph",
    {
      xRes, yRes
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
      (EntrySet){"setpoint", EntryType::DOUBLE},
      (EntrySet){"x_residual", EntryType::DOUBLE}, 
      (EntrySet){"y_residual", EntryType::DOUBLE}, 
      (EntrySet){"candidate_diff", EntryType::DOUBLE}
    }
  );

  vexcodeInit();
  
  //--------------------SUBSYSTEM CREATION-----------------   

    
  Drivebase drive = Drivebase();  
  Odometry odom = Odometry();
  SuperSystem ss = SuperSystem();
  Claw claw = Claw(); 
  Elevator elevator = Elevator(); 
  Toggle toggle = Toggle();
  Blocker blocker = Blocker();  
  
  robot.initialize(); 
  //thread g = thread(runGraphics); 
  //------------------------------------------------------- 
  
  //-------------------RUN PROTOCOLS HERE-------------------  
  
  //testDrive();  
  RobotState::manuallyModifyState("starting_left", true);   
  RobotState::manuallyModifyState("is_team_color_blue", true); 
  //testDrive();   
  
  //startCommandMatch();  
  //startSkills(); 
  
  
  testAuto(  
    alliance_split_left()
    /*
    RoutineWrap( 
      { 
        MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 2, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0),  
        MoveToPoint::getCommand(TILE_SIZE_MM * 5.5, TILE_SIZE_MM * 1, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 5.75, TILE_SIZE_MM * 3, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 3, false, 250), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 4, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 5, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 1, TILE_SIZE_MM * 5, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 1, TILE_SIZE_MM * 2, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 2, false, 0),  
        MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0),  
        MoveToPoint::getCommand(TILE_SIZE_MM * 5.5, TILE_SIZE_MM * 1, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 5.75, TILE_SIZE_MM * 3, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 3, false, 250), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 4, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 5, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 1, TILE_SIZE_MM * 5, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 1, TILE_SIZE_MM * 2, false, 0), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 2, false, 0)
      } 
    ) 
      */
  );  
  
  
  
} 
