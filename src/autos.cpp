#include "autos.h"


/* 
-------------------------------------------------------------------------------------------------------------------------------------------------
     _              _______   _____    _____
    / \    |     |     |     |     |   |
   /___\   |     |     |     |     |   -----
  /     \  |_____|     |     |_____|   ____|
----------------------------------------------------------------------------------------------------------------------------------------------------
*/


AutonOption convertRoutineToOption(Routine routine, int index)
{
  AutonOption option;
  option.description = routine.desc;
  option.name = routine.name;
  option.hasLeftSide = !routine.autos.at(0).empty();
  option.hasRightSide = !routine.autos.at(1).empty();
  option.index = index;
  return option;
}

vector<AutonOption> getOptionVector(vector<Routine> routines)
{
  vector<AutonOption> res;
  for (int index = 0; index < routines.size(); index++)
  {
    res.push_back(convertRoutineToOption(routines.at(index), index));
  }
  return res;
}

vector<Routine> generateRoutinePool(){ 
  vector<Routine> routines;
  
  Routine toggPin;
  toggPin.name = "4 Pin"; 
  toggPin.desc = "2 Yellow on Alliance goal (alliance line) left > right";
  toggPin.autos = {
    three_pin_alliance_right(),
    three_pin_alliance_left()
  };
  
  Routine togg;
  togg.name = "Toggle + Preload";
  togg.desc = "Basic and reliable";
  togg.autos = { 
    toggle_right(), 
    toggle_left()
  }; 


  routines.push_back(toggPin); 
  routines.push_back(togg); 
 
  return routines;
}

//-------------------------------------------------------------------------------------- 

vector<CommandInterface*> three_pin_alliance_right(){ 
  return RoutineWrap( 
         {
         ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),  
         WaitForToggle(),
         FrontRunElevatorSetpoint::getCommand(0), 
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, 0)), 
         Score(), 

         ManualDrive::driveTank(-50, -25, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 1.895, TILE_SIZE_MM * 2, RouteType::EUCLIDEAN, -50)), 
         FrontRunElevatorSetpoint::getCommand(1),  
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 1.9, TILE_SIZE_MM, false, 0)), 
         Score(), 

         ManualDrive::driveTank(-50, -25, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 1.045, TILE_SIZE_MM, RouteType::EUCLIDEAN, -50)),
         FrontRunElevatorSetpoint::getCommand(2.5),
         WaitFor::getCommand(300),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.9, false, 0)), 
         Score(),  
    
         ManualDrive::driveArcade(-50, -50, 600),  
         TurnToHeading::getCommand(180)
 
       }
    );
} 

vector<CommandInterface*> three_pin_alliance_left(){ 
  return RoutineWrap({     

         ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),  
         WaitForToggle(),
         FrontRunElevatorSetpoint::getCommand(0), 
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 1, false, -100)), 
         Score(), 
         
         ManualDrive::driveTank(-25, -50, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 4.15, TILE_SIZE_MM * 2, RouteType::EUCLIDEAN, -25)), 
         FrontRunElevatorSetpoint::getCommand(1),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4.2, TILE_SIZE_MM, false, -75)), 
         Score(),  
        
         ManualDrive::driveTank(-25, -50, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5, TILE_SIZE_MM, RouteType::EUCLIDEAN, -25)),
         FrontRunElevatorSetpoint::getCommand(2.5),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.9, false, -75)), 
         Score(),  

         ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), 
         AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI),  
         
         });
}   

vector<CommandInterface*> alliance_split_right(){ 
  return RoutineWrap(  
      {    
       ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),
       WaitForToggle(),
       FrontRunElevatorSetpoint::getCommand(0),  
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2.1, TILE_SIZE_MM, false, -150)), 
       Score(),
       //DriveForward::getCommand(), 
       ManualDrive::driveArcade(-50, 0, 220), 
       TurnToHeading::getCommand(215), 
       ManualDrive::driveArcade(50, 0, 250), 
       ManualDrive::driveTank(-30, 100, 200), 
       ManualDrive::driveArcade(50, 0, 150), 
       Clench(), 
       TurnToHeading::getCommand(225),  
       FrontRunElevatorSetpoint::getCommand(1), 
       //DriveForward::getCommand(-500), 
       ManualDrive::driveArcade(-60,0, 500), 
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, -100), 500),  
       Score(), 
       ManualDrive::driveArcade(-50,0,250),   
       ModifyRobotState::getCommand("robot_state", "inverted", true),
       DriveToSetpoint::getCommand(TILE_SIZE_MM * 3.5, TILE_SIZE_MM * 0.5, RouteType::EUCLIDEAN, 150), 
       ModifyRobotState::getCommand("robot_state", "inverted", false), 
       TurnToHeading::getCommand(330),  
       ManualDrive::driveArcade(50, 0, 300), 
       ManualDrive::driveTank(95, -35, 200), 
       ManualDrive::driveArcade(50, 0, 200), 
       Clench(), 
       TurnToHeading::getCommand(315),  
       FrontRunElevatorSetpoint::getCommand(1),
       ManualDrive::driveArcade(-60,0, 600),
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.675, false, -100), 500),  
       Score(),  
      }
    );
} 

vector<CommandInterface*> alliance_split_left(){ 
  return RoutineWrap(  
      {    
       ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),
       WaitForToggle(),
       FrontRunElevatorSetpoint::getCommand(0),  
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM, false, -150)), 
       Score(),  

       ManualDrive::driveArcade(-50, 0, 300),  
       TurnToHeading::getCommand(345), 
       ManualDrive::driveArcade(50, 25, 500), 
       ManualDrive::driveTank(60, 0, 300), 
       Clench(), 
       
       TurnToHeading::getCommand(335), 
       ManualDrive::driveArcade(-50,0, 600),  
       FrontRunElevatorSetpoint::getCommand(1), 
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.9, false, -100), 500),  
       Score(),   
       
       ManualDrive::driveArcade(-50,0,250),   
       ModifyRobotState::getCommand("robot_state", "inverted", true),
       DriveToSetpoint::getCommand(TILE_SIZE_MM * 2.5, TILE_SIZE_MM * 0.4, RouteType::EUCLIDEAN, 150), 
       ModifyRobotState::getCommand("robot_state", "inverted", false),   
       
 
       TurnToHeading::getCommand(200),  
       ManualDrive::driveArcade(60, -25, 300), 
       ManualDrive::driveTank(0, 60, 400),  
       Clench(),
       TurnToHeading::getCommand(195), 
       ManualDrive::driveArcade(-60,0, 600), 
       FrontRunElevatorSetpoint::getCommand(2.5),
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.65, false, -100))     
       
      }
    );
} 

vector<CommandInterface*> elim_wall_run_left(){ 
  return RoutineWrap(  
      {    
       ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),
       WaitForToggle(),
       FrontRunElevatorSetpoint::getCommand(0),  
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM, false, -150)), 
       Score(),

       ManualDrive::driveArcade(-50, 0, 300),  
       TurnToHeading::getCommand(345), 
       ManualDrive::driveArcade(50, 25, 500), 
       ManualDrive::driveTank(60, 0, 300), 
       Clench(),

       TurnToHeading::getCommand(335), 
       ManualDrive::driveArcade(-50,0, 600),  
       FrontRunElevatorSetpoint::getCommand(1), 
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.9, false, -100), 500),  
       Score(),   
       
       ManualDrive::driveArcade(-50,0,250),   
       ModifyRobotState::getCommand("robot_state", "inverted", true),
       DriveToSetpoint::getCommand(TILE_SIZE_MM * 2.5, TILE_SIZE_MM * 0.4, RouteType::EUCLIDEAN, 150), 
       ModifyRobotState::getCommand("robot_state", "inverted", false),   
       
 
       TurnToHeading::getCommand(200),  
       ManualDrive::driveArcade(60, -25, 300), 
       ManualDrive::driveTank(0, 60, 400),  
       Clench(),
       TurnToHeading::getCommand(195), 
       ManualDrive::driveArcade(-60,0, 600), 
       FrontRunElevatorSetpoint::getCommand(2.5),
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.6, false, -100))  

      }
    );
}

vector<CommandInterface*> elim_wall_run_right(){ 
  return RoutineWrap(  
      {    
       ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),
       WaitForToggle(),
       FrontRunElevatorSetpoint::getCommand(0),  
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2.1, TILE_SIZE_MM, false, -150)), 
       Score(),
       //DriveForward::getCommand(), 
       ManualDrive::driveArcade(-50, 0, 220), 
       TurnToHeading::getCommand(215), 
       ManualDrive::driveArcade(50, 0, 250), 
       ManualDrive::driveTank(-30, 100, 200), 
       ManualDrive::driveArcade(50, 0, 150), 
       Clench(), 
       TurnToHeading::getCommand(225),  
       FrontRunElevatorSetpoint::getCommand(1), 
       //DriveForward::getCommand(-500),  
       ManualDrive::driveArcade(-60,0, 500),
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, -100), 500),  
       Score(), 
       ManualDrive::driveArcade(-50,0,250),   
       ModifyRobotState::getCommand("robot_state", "inverted", true),
       DriveToSetpoint::getCommand(TILE_SIZE_MM * 3.5, TILE_SIZE_MM * 0.5, RouteType::EUCLIDEAN, 150), 
       ModifyRobotState::getCommand("robot_state", "inverted", false), 
      
       TurnToHeading::getCommand(330),  
       ManualDrive::driveArcade(50, 0, 300), 
       ManualDrive::driveTank(95, -35, 200), 
       ManualDrive::driveArcade(50, 0, 200), 
       Clench(),  

       TurnToHeading::getCommand(315),  
       ManualDrive::driveArcade(-50, 1, 500), 
       FrontRunElevatorSetpoint::getCommand(2.5), 
       DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.675, false, -100)),  
       Score(),  
      }
    );
} 

vector<CommandInterface*> four_pin_alliance_left(){  
  return {  
         ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),  
         WaitForToggle(),
         FrontRunElevatorSetpoint::getCommand(0), 
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 1, false, -100)), 
         Score(), 
         
         ManualDrive::driveTank(-25, -50, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 4.15, TILE_SIZE_MM * 2, RouteType::EUCLIDEAN, -25)), 
         FrontRunElevatorSetpoint::getCommand(1),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4.2, TILE_SIZE_MM, false, -75)), 
         Score(),  
        
         ManualDrive::driveTank(-25, -50, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5, TILE_SIZE_MM, RouteType::EUCLIDEAN, -25)),
         FrontRunElevatorSetpoint::getCommand(2.5),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.9, false, -75)), 
         Score(),   

         //-------------------------------------------------------------- 
         
         ManualDrive::driveArcade(-50, 0, 250),
         TurnToHeading::getCommand(200),  
         ManualDrive::driveArcade(60, -25, 300), 
         ManualDrive::driveTank(0, 60, 400),  
         Clench(), 

         TurnToHeading::getCommand(195), 
         ManualDrive::driveArcade(-60,0, 600), 
         FrontRunElevatorSetpoint::getCommand(3.9),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.6, false, -100))

  };
} 

vector<CommandInterface*> four_pin_alliance_right(){  
  return {   

         ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),  
         WaitForToggle(),
         FrontRunElevatorSetpoint::getCommand(0), 
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, 0)), 
         Score(),

         ManualDrive::driveTank(-50, -25, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 1.895, TILE_SIZE_MM * 2, RouteType::EUCLIDEAN, -50)), 
         FrontRunElevatorSetpoint::getCommand(1),  
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 1.9, TILE_SIZE_MM, false, 0)), 
         Score(),

         ManualDrive::driveTank(-50, -25, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 1.045, TILE_SIZE_MM, RouteType::EUCLIDEAN, -50)),
         FrontRunElevatorSetpoint::getCommand(2.5),
         WaitFor::getCommand(300),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.9, false, 0)), 
         Score(), 

         //-----------------------------------------------------------------
         
         TurnToHeading::getCommand(330),  
         ManualDrive::driveArcade(50, 0, 300), 
         ManualDrive::driveTank(95, -35, 200), 
         ManualDrive::driveArcade(50, 0, 200), 
         Clench(),

         TurnToHeading::getCommand(315),  
         ManualDrive::driveArcade(-50, 1, 500), 
         FrontRunElevatorSetpoint::getCommand(2.5), 
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.675, false, -100)),  
         Score(),
  };
}

vector<CommandInterface*> toggle_left(){ 
  return {
    RoutineWrap( 
       { 
        WaitForToggle(), 
        FrontRunElevatorSetpoint::getCommand(0),  
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * (6 - 2/*1.75*/), TILE_SIZE_MM, false, 0)), 
        Score(), 
        DriveForward::getCommand(-300)
       }
    )
  };
}   

vector<CommandInterface*> toggle_right(){ 
  return {
    RoutineWrap( 
       {
        WaitForToggle(),
        FrontRunElevatorSetpoint::getCommand(0),  
        WaitFor::getCommand(300),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 1.5, TILE_SIZE_MM, false, 0)), 
        Score(),
        DriveForward::getCommand(-300),
       }
    )
  };
} 

vector<CommandInterface*> auto_skills(){ 
  return RoutineWrap({     

         ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT, ResetFace::BACK}),  
         WaitForToggle(),
         FrontRunElevatorSetpoint::getCommand(0), 
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 1, false, -100)), 
         Score(), 
         
         ManualDrive::driveTank(-25, -50, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 4.15, TILE_SIZE_MM * 2, RouteType::EUCLIDEAN, -25)), 
         FrontRunElevatorSetpoint::getCommand(1),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4.2, TILE_SIZE_MM, false, -75)), 
         Score(),  
        
         ManualDrive::driveTank(-25, -50, 600),
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5, TILE_SIZE_MM, RouteType::EUCLIDEAN, -25)),
         FrontRunElevatorSetpoint::getCommand(2.5),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.9, false, -75)), 
         Score(), 
         
         //-------------------------------------------------------------------------------------------
         
         ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), 
         Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI), 850),  
         DriveIntoMatchloader(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.4, 0, RouteType::EUCLIDEAN, -150)), 
         Snip(AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 1000),
         FrontRunElevatorSetpoint::getCommand(4.25),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.8, false, -75)),
         Score(),

         ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), 
         Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI), 850), 
         DriveIntoElement(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.4, 0, RouteType::EUCLIDEAN, -150)),
         Snip(AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 1000),  
         FrontRunElevatorSetpoint::getCommand(5.1),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.8, false, -50)),
         Score(),  
         
         //--------------------------------------------------------------------------------- 

         ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), //Preload
         AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI), 
         DriveIntoMatchloader(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.4, 0, RouteType::EUCLIDEAN)), 
         ManualDrive::driveArcade(-50, 0, 250),
         ModifyRobotState::getCommand("robot_state", "inverted", true),  
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 4.7, TILE_SIZE_MM, true, 0), 700),  
         FrontRunElevatorSetpoint::getCommand(1),
         ModifyRobotState::getCommand("robot_state", "inverted", false),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4.7, TILE_SIZE_MM * 2, false, 0)), 
         Score(),  

         ResetPose::getCommand({ResetFace::BACK, ResetFace::RIGHT}),    
         ManualDrive::driveArcade(-50, 0, 250),   
         ModifyRobotState::getCommand("robot_state", "inverted", true),  
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 5.9, TILE_SIZE_MM, true, 0), 700),
         ModifyRobotState::getCommand("robot_state", "inverted", false), 
         DriveIntoMatchloader(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.6, 0, RouteType::EUCLIDEAN, -150)),
         ManualDrive::driveArcade(-50, -25, 250),
         ModifyRobotState::getCommand("robot_state", "inverted", true),
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 4.85, TILE_SIZE_MM, true, 0), 700),  
         FrontRunElevatorSetpoint::getCommand(2.5),
         ModifyRobotState::getCommand("robot_state", "inverted", false),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 5.2, TILE_SIZE_MM * 2, false, -100)), 
         Score(), 
         
         ResetPose::getCommand({ResetFace::BACK, ResetFace::RIGHT}),    
         ManualDrive::driveArcade(-50, 0, 250),   
         ModifyRobotState::getCommand("robot_state", "inverted", true),  
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 5.9, TILE_SIZE_MM, true, 0), 700),
         ModifyRobotState::getCommand("robot_state", "inverted", false), 
         DriveIntoMatchloader(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.5, 0, RouteType::EUCLIDEAN, -150)),
         ManualDrive::driveArcade(-50, -25, 250),
         ModifyRobotState::getCommand("robot_state", "inverted", true),
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 4.85, TILE_SIZE_MM, true, 0), 700),  
         FrontRunElevatorSetpoint::getCommand(2.5),
         ModifyRobotState::getCommand("robot_state", "inverted", false),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 5.3, TILE_SIZE_MM * 2, false, -100)), 
         Score(), 

         ResetPose::getCommand({ResetFace::BACK, ResetFace::RIGHT}),    
         ManualDrive::driveArcade(-50, 0, 250),   
         ModifyRobotState::getCommand("robot_state", "inverted", true),  
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 5.9, TILE_SIZE_MM, true, 0), 700),
         ModifyRobotState::getCommand("robot_state", "inverted", false), 
         DriveIntoMatchloader(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.4, 0, RouteType::EUCLIDEAN, -150)),
         ManualDrive::driveArcade(-50, -25, 250),
         ModifyRobotState::getCommand("robot_state", "inverted", true),
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 4.8, TILE_SIZE_MM, true, 0), 700),  
         FrontRunElevatorSetpoint::getCommand(2.5),
         ModifyRobotState::getCommand("robot_state", "inverted", false),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 5.3, TILE_SIZE_MM * 2, false, -100)), 
         Score(), 
         
         ResetPose::getCommand({ResetFace::BACK, ResetFace::RIGHT}),    
         ManualDrive::driveArcade(-50, 0, 250),   
         ModifyRobotState::getCommand("robot_state", "inverted", true),  
         Snip(MoveToPoint::getCommand(TILE_SIZE_MM * 5.9, TILE_SIZE_MM, true, 0), 700),
         ModifyRobotState::getCommand("robot_state", "inverted", false),  
         DriveIntoMatchloader(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.3, 0, RouteType::EUCLIDEAN, -150)),
         ManualDrive::driveArcade(-50, 25, 250),
         ModifyRobotState::getCommand("robot_state", "inverted", true),
         Snip(DriveToSetpoint::getCommand(TILE_SIZE_MM * 5.95, TILE_SIZE_MM * 2, RouteType::EUCLIDEAN), 700),   
         ModifyRobotState::getCommand("robot_state", "inverted", false),
         ManualDrive::driveTank(-20, -100, 600), 
         WaitForToggle(),
         FrontRunElevatorSetpoint::getCommand(2.5),
         DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 3.25, false, 300)), 
         Score(),
         
         });
}

//======================================================================== 

vector<CommandInterface*> fill_er_up_right(){ 
  return   
    RoutineWrap( 
      { 
        ResetPose::getCommand({ResetFace::RIGHT, ResetFace::BACK}),  
        FrontRunElevatorSetpoint::getCommand(0),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)),  
        Score(),

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)),  
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.4, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)), 
        Score()

      }
    ); 
}

vector<CommandInterface*> fill_er_up_left(){ 
  return  
    RoutineWrap( 
      { 
        ResetPose::getCommand({ResetFace::LEFT, ResetFace::BACK}),  
        FrontRunElevatorSetpoint::getCommand(0),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.6, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::RIGHT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.6, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::RIGHT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.6, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::RIGHT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.6, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::RIGHT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 2, false, 0)), 
        Score()
      }
    );  
} 

vector<CommandInterface*> recf_auto_skills(){ 
  return RoutineWrap( 
      { 
        ResetPose::getCommand({ResetFace::RIGHT, ResetFace::BACK}),  
        FrontRunElevatorSetpoint::getCommand(0),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)),  
        Score(),

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)),  
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 2, false, 0)), 
        Score(), 
        
        //------------------------------------------------------------------------------ 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 3, false, 0)), 
        Score(),  
        ResetPose::getCommand({ResetFace::LEFT}),
         
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 3,  false, 0)), 
        Score(),
        ResetPose::getCommand({ResetFace::LEFT}), 

        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 3, false, 0)), 
        Score(),
        ResetPose::getCommand({ResetFace::LEFT}), 

        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),  
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::LEFT}), 
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT),   
        FrontRunElevatorSetpoint::getCommand(1),
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 3, TILE_SIZE_MM * 3, false, 0)), 
        Score(),
        ResetPose::getCommand({ResetFace::LEFT}),
        
        //---------------------------------------------------------------------------------- 

        ManualDrive::driveArcade(-50, 0, 300), 

        //-------------------------------------------------------------------------------------- 
 
        TurnToHeading::getCommand(180), 
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI), 
        TurnToHeading::getCommand(270), 
        ResetPose::getCommand({ResetFace::RIGHT}),
        DriveIntoMatchloader(AlignWithAxis::getCommand(0, AlignmentAxis::VERT)), 
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, 0)),  
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI), 
        TurnToHeading::getCommand(270),  
        ResetPose::getCommand({ResetFace::RIGHT}),
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)),
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, 0)), 
        Score(),  

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI), 
        TurnToHeading::getCommand(270),  
        ResetPose::getCommand({ResetFace::RIGHT}),
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)),
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI), 
        TurnToHeading::getCommand(270),  
        ResetPose::getCommand({ResetFace::RIGHT}),
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)),
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, 0)), 
        Score(), 

        ResetPose::getCommand({ResetFace::BACK}),
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI), 
        TurnToHeading::getCommand(270),  
        ResetPose::getCommand({ResetFace::RIGHT}),
        DriveIntoMatchloader(DriveForward::getCommand(TILE_SIZE_MM)),
        AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM, false, 0)), 
        Score(), 

      }
    );
}
