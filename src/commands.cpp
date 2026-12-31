#include "commands.h" 


void ModifyRobotState::periodic(){ 
    Telemetry::inst.placeValueAt<bool>(entryVal, modDirectory, modName); 
    ran = true;
} 


bool ModifyRobotState::isOver(){ 
    return ran;
} 

//------------------------------------------------------------------------------------- 

void SetSuperState::periodic(){ 
    Telemetry::inst.placeValueAt<int>(state, "ss_manager", "position"); 
    ran = true;
} 


bool SetSuperState::isOver(){ 
    return ran;
} 

//-------------------------------------------------------------------------- 

bool WaitUntil::isOver(){ 
    return Telemetry::inst.getValueAt<bool>(directory, name) == desiredBool; 
}  

//-------------------------------------------------------------------------- 

bool WaitUntilValue::isOver(){
    double currentVal = Telemetry::inst.getValueAt<double>(directory, name); 
    return ((currentVal - comparisonValue) * transform) > 0;
}

//--------------------------------------------------------------------------

void WaitFor::start(){ 
    startingTimestamp = Brain.Timer.time(); 
} 

bool WaitFor::isOver(){ 
    return Brain.Timer.time() - startingTimestamp > duration;
} 

//-------------------------------------------------------------------------------------- 

void WaitForSSState::start(){ 
    return;
} 

void WaitForSSState::periodic(){ 
    return; 
}

bool WaitForSSState::isOver(){ 
    return Telemetry::inst.getValueAt<int>("ss_manager", "position") == state;
} 

void WaitForSSState::end(){ 
    return; 
}   

//-------------------------------------------------------------------------------------- 

void ResetPose::start(){  
   Telemetry::inst.placeValueAt<bool>(true, "odometry", "dr_reset_triggered");
   for (ResetFace face : faces){ 
      if (face == ResetFace::FRONT){ 
         Telemetry::inst.placeValueAt<bool>(true, "odometry", "factor_front");
      } else if (face == ResetFace::LEFT){ 
         Telemetry::inst.placeValueAt<bool>(true, "odometry", "factor_left");
      } else if (face == ResetFace::BACK){ 
         Telemetry::inst.placeValueAt<bool>(true, "odometry", "factor_back");
      } else { 
         Telemetry::inst.placeValueAt<bool>(true, "odometry", "factor_right");
      }
   }
}

void ResetPose::periodic(){ 
    return;
}

bool ResetPose::isOver(){ 
    return !Telemetry::inst.getValueAt<bool>("odometry", "dr_reset_triggered");
}

void ResetPose::end(){ 
    return;
}

//-------------------------------------------------------------------------------------- 


CommandInterface* Score(){  
    return SequentialCommandGroup::makeGroup( 
            {  
             WaitUntil::getCommand("odometry", "tipsy", false),
             ModifyRobotState::getCommand("ss_manager", "macro_requested", true), 
             WaitUntil::getCommand("ss_manager", "task_completed", true)  
            }
           );
}   

CommandInterface* WaitForToggle(){  
    return SequentialCommandGroup::makeGroup({ 
             ModifyRobotState::getCommand("toggle", "auto_spin_enabled", true),
             WaitUntil::getCommand("toggle", "must_flip", false),
             ModifyRobotState::getCommand("toggle", "auto_spin_enabled", false)
           }); 
} 

CommandInterface* DriveIntoElement(CommandInterface* driveComm){ 
    
    return SequentialCommandGroup::makeGroup( 
        {  
           ModifyRobotState::getCommand("claw", "auto_clamp_enabled", true),
           RaceCommandGroup::makeGroup(
            { 
             driveComm, 
             WaitUntil::getCommand("claw", "in_possession", true)
            }
           ), 
           SetSuperState::getCommand(SuperStructurePosition::PRIMED),
           ModifyRobotState::getCommand("claw", "auto_clamp_enabled", false),  
        }
    ); 
    
} 

CommandInterface* DriveIntoGoal(CommandInterface* driveComm, int timeout){ 
    return SequentialCommandGroup::makeGroup( 
        {   
            WaitUntil::getCommand("odometry", "obstructed", false),
            RaceCommandGroup::makeGroup( 
            { 
              driveComm,
              SequentialCommandGroup::makeGroup( 
                 { 
                    WaitFor::getCommand(timeout),    
                    WaitUntil::getCommand("odometry", "cemented", true)
                 }
              )
            }
            )
        }
    ); 
}   

CommandInterface* Clench(){ 
    return SetSuperState::getCommand(SuperStructurePosition::PRIMED);
}

CommandInterface* DriveIntoMatchloader(CommandInterface* driveComm, CommandInterface* followUp){ 
    return SequentialCommandGroup::makeGroup( 
        { 
           RaceCommandGroup::makeGroup( 
            {   
              driveComm,  
              SequentialCommandGroup::makeGroup( 
                    { 
                            WaitUntil::getCommand("odometry", "cemented", false),  
                            WaitFor::getCommand(750),
                            WaitUntil::getCommand("odometry","cemented", true), 
                    }
               )
                /*
               ParallelCommandGroup::makeGroup( 
                  { 
                     driveComm
                  }
               )->addBackgroundTasks( 
                {  
                    SequentialCommandGroup::makeGroup( 
                        { 
                         WaitUntil::getCommand("claw", "in_possession", true),   
                         SetSuperState::getCommand(SuperStructurePosition::PRIMED)
                        }
                    )
                }
               )
               , 
               SequentialCommandGroup::makeGroup( 
                    { 
                            WaitUntil::getCommand("odometry", "cemented", false),  
                            WaitFor::getCommand(750),
                            WaitUntil::getCommand("odometry","cemented", true), 
                    }
               ), 
               */
            }
           ), 
           WaitFor::getCommand(250),  
           ManualDrive::driveArcade(-10, 0, 150),
           SetSuperState::getCommand(SuperStructurePosition::PRIMED), 
           followUp
        }
    );
}

CommandInterface* Snip(CommandInterface* driveComm, double minVelocity){ 
  return RaceCommandGroup::makeGroup( 
    { 
        driveComm, 
        SequentialCommandGroup::makeGroup( 
            {
                WaitFor::getCommand(1000),
                WaitUntilValue::isLessThan("odometry", "velocity_ms", minVelocity)
            }
        )
    }
  );
}

CommandInterface* SnapHeading(){ 
    return SequentialCommandGroup::makeGroup( 
        { 
          ModifyRobotState::getCommand("odometry", "ang_reset_triggered", true), 
          WaitUntil::getCommand("odometry", "ang_reset_triggered", false)
        }
    );
}

vector<CommandInterface*> RoutineWrap(vector<CommandInterface*> content){  
  content.insert( 
     content.begin(), 
     SequentialCommandGroup::makeGroup( 
        { 
           WaitUntil::getCommand("odometry", "opened", true)
        }
     )
  );
  return { 
     ParallelCommandGroup::makeGroup({
        SequentialCommandGroup::makeGroup( 
            { 
                content 
            }) 
     })->addBackgroundTasks(
        { 
         RunSuperStructure::getCommand()
        } 
     )
  }; 
};





