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
  
  Routine threePin;
  threePin.name = "3 Pin Alliance Goal"; 
  threePin.desc = "3 Yellow on Alliance goal (alliance line)";
  threePin.autos = {
    three_pin_alliance_right(),
    three_pin_alliance_left()
  };
  
  Routine mogThem; 
  mogThem.name = "4 Pin Alliance Goal"; 
  mogThem.desc = "4 Yellow on Alliance goal (alliance line and near wall stack)";
  mogThem.autos = {
    four_pin_alliance_right(),
    four_pin_alliance_left()
  };  

  Routine lovejoy; 
  lovejoy.name = "Lovejoy's Wet Dream"; 
  lovejoy.desc = "3 Yellow pins (preload + both wall stacks on neutral and alliance goals"; 
  lovejoy.autos = {
    alliance_split_right(),
    alliance_split_left()
  }; 

  Routine oneWorld; 
  oneWorld.name = "Elims Wall Rush"; 
  oneWorld.desc = "3 Yellow Pins (preload + both wall stacks on alliance goal)";
  oneWorld.autos = {
     elim_wall_run_right(), 
     elim_wall_run_left()
  };

  Routine fill_er_up; 
  fill_er_up.name = "Fill-er up";
  fill_er_up.desc = "Matchload as much as we can (skills preview)"; 
  fill_er_up.autos = {
    fill_er_up_right(),
    fill_er_up_left()
  };

  Routine toggler;
  toggler.name = "Toggle + Preload";
  toggler.desc = "Basic and reliable";
  toggler.autos = {
    toggle_right(),
    toggle_left()
  };
  
  if (RobotState::getStateOf("field_type_is_vex")){ 
    routines.push_back(threePin);
    routines.push_back(mogThem);
    routines.push_back(lovejoy);
    routines.push_back(oneWorld);
    routines.push_back(toggler);
  } else { 
    routines.push_back(fill_er_up);
  }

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

vector<CommandInterface*> vex_auto_skills(){ 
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

//---------------------------------------------------------------------

vector<CommandInterface*> fill_er_up_right(){ 
  return   
    RoutineWrap( 
      { 
        ResetPose::getCommand({ResetFace::RIGHT, ResetFace::BACK}),  
        FrontRunElevatorSetpoint::getCommand(0), 
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 1250), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 1, false, -75)),  
        Score(),  
        
        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), 
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI), 
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),     
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(500), 
                FrontRunElevatorSetpoint::getCommand(1)
              }
            ),  
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -75))
          }
        ), 
        Score(),  

        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), 
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI), 
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(500), 
                FrontRunElevatorSetpoint::getCommand(2)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -75))
          }
        ),  
        Score(), 


        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}),  
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                //WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(4)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -75))
          }
        ),
        Score(), 
        
        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}),  
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                //WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(5.2)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -25))
          }
        ),
        Score(),
      }
    ); 
}

vector<CommandInterface*> fill_er_up_left(){ 
  return  
    RoutineWrap( 
      { 
        ResetPose::getCommand({ResetFace::LEFT, ResetFace::BACK}),  
        FrontRunElevatorSetpoint::getCommand(0), 
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM, AlignmentAxis::VERT), 1250), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 1, false, -75)),  
        Score(),  

        ResetPose::getCommand({ResetFace::BACK, ResetFace::RIGHT}), 
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI), 
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 0.5075, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),     
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(500), 
                FrontRunElevatorSetpoint::getCommand(1)
              }
            ),  
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.975, false, -75))
          }
        ), 
        Score(),  

        ResetPose::getCommand({ResetFace::BACK, ResetFace::RIGHT}), 
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI), 
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 0.5075, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(500), 
                FrontRunElevatorSetpoint::getCommand(2)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.975, false, -75))
          }
        ),  
        Score(), 


        ResetPose::getCommand({ResetFace::BACK, ResetFace::RIGHT}),  
        AlignWithAxis::getCommand(TILE_SIZE_MM * 0.5, AlignmentAxis::HORI),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 0.5075, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(3.75)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2, TILE_SIZE_MM * 0.975, false, -25))
          }
        ),
        Score()
      }
    );  
} 

vector<CommandInterface*> recf_auto_skills(){ 
  return RoutineWrap( 
      { 
        ResetPose::getCommand({ResetFace::RIGHT, ResetFace::BACK}),  
        FrontRunElevatorSetpoint::getCommand(0), 
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 1250), 
        DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 1, false, -75)),  
        Score(),  
        
        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), 
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI), 
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),     
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(500), 
                FrontRunElevatorSetpoint::getCommand(1)
              }
            ),  
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -75))
          }
        ), 
        Score(),  

        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}), 
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI), 
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(500), 
                FrontRunElevatorSetpoint::getCommand(2)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -75))
          }
        ),  
        Score(), 


        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}),  
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                //WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(4)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -75))
          }
        ),
        Score(), 
        
        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}),  
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.9, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                //WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(5.2)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 4, TILE_SIZE_MM * 0.95, false, -25))
          }
        ),
        Score(),
        

        //------------------------------------------------------------------------------ 
        
        ResetPose::getCommand({ResetFace::BACK, ResetFace::LEFT}),  
        AlignWithAxis::getCommand(TILE_SIZE_MM * 5.5, AlignmentAxis::HORI),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)),
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.75, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(2.75)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2.925, TILE_SIZE_MM * 3, false, -75))
          }
        ),
        Score(), 
       
        ModifyRobotState::getCommand("robot_state", "inverted", true), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 5.45, TILE_SIZE_MM * 0.75, true, 0),  
        ModifyRobotState::getCommand("robot_state", "inverted", false),  
        ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT}),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.425, 0, false, -50)), 
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.75, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(3.75)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2.925, TILE_SIZE_MM * 3, false, -50))
          }
        ),
        Score(),  

        ModifyRobotState::getCommand("robot_state", "inverted", true), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 5.45, TILE_SIZE_MM * 0.75, true, 0),  
        ModifyRobotState::getCommand("robot_state", "inverted", false),  
        ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT}),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.45, 0, false, -50)), 
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.75, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(5.1)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2.925, TILE_SIZE_MM * 3, false, -25))
          }
        ),
        Score(), 

        ModifyRobotState::getCommand("robot_state", "inverted", true), 
        MoveToPoint::getCommand(TILE_SIZE_MM * 5.45, TILE_SIZE_MM * 0.75, true, 0),  
        ModifyRobotState::getCommand("robot_state", "inverted", false),  
        ResetPose::getCommand({ResetFace::LEFT, ResetFace::RIGHT}),
        DriveIntoMatchloader(MoveToPoint::getCommand(TILE_SIZE_MM * 5.45, 0, false, -50)), 
        Snip(AlignWithAxis::getCommand(TILE_SIZE_MM * 0.75, AlignmentAxis::VERT), 750),   
        ParallelCommandGroup::makeGroup( 
          { 
            SequentialCommandGroup::makeGroup( 
              { 
                WaitFor::getCommand(250), 
                FrontRunElevatorSetpoint::getCommand(6.7)
              }
            ), 
            DriveIntoGoal(MoveToPoint::getCommand(TILE_SIZE_MM * 2.925, TILE_SIZE_MM * 3, false, 0))
          }
        ),
        Score()
      }
    );
}
