#include "claw.h" 

Claw* Claw::globalPtr = nullptr; 

const double Claw::MAXIMUM_TOLERABLE_DISTANCE = 100; 
const int Claw::SCORE_DELAY_MILLIS = 0;
const double Claw::MIN_CLEARANCE = 100;

Claw::Claw() : 
Subsystem( 
   "claw", 
   {   
    (EntrySet){"active", EntryType::BOOL}, 
    (EntrySet){"in_possession", EntryType::BOOL},
    (EntrySet){"waiting", EntryType::BOOL}, 
    (EntrySet){"clamped", EntryType::BOOL}, 
    (EntrySet){"auto_clamp_enabled", EntryType::BOOL}
   }
),
clamp(vex::pneumatics(Brain.ThreeWirePort.A)),
objectDetector(vex::distance(vex::PORT12))
{
   globalPtr = this; 
};

Claw& Claw::getObject(){ 
    return *globalPtr;
}

void Claw::init(){  
    clamp.set(true);  
    clearance = MIN_CLEARANCE;
}

void Claw::periodic(){  
    clamp.set(get<bool>("clamped"));
} 

void Claw::stop(){
   clamp.set(true); 
}

bool Claw::sensesObject(){ 
    double tolerableThreshold = MAXIMUM_TOLERABLE_DISTANCE; 
    if (RobotState::getStateOf("focus_mode")){ 
      tolerableThreshold *= 0.65;
    }
    return objectDetector.objectDistance(vex::distanceUnits::mm) < tolerableThreshold;
}

void Claw::updateDrivercontrol(){   
   if (RobotState::getStateOf("focus_mode")){ 
      set<bool>("clamped", get<bool>("clamped") || get<bool>("in_possession"));
   } else { 
      set<bool>("clamped", RobotState::getStateOf("clamp")); 
   } 
} 

void Claw::updateAuto(){
   SuperStructurePosition pos = static_cast<SuperStructurePosition>(Telemetry::inst.getValueAt<int>("ss_manager", "position"));
   switch (pos){ 
      case IDLE:
        set<bool>("clamped", get<bool>("in_possession") && get<bool>("auto_clamp_enabled"));
        break;
      case PRIMED: 
        set<bool>("clamped", true); 
        break; 
      case AUTO:
        if (get<bool>("waiting")){
          if (Brain.Timer.time() - lastTransitionStamp >= SCORE_DELAY_MILLIS){ 
            set<bool>("active", false);
            set<bool>("waiting", false);
            Telemetry::inst.placeValueAt<bool>(true, "ss_manager", "task_completed"); 
            clearance = 0;
          } 
        } else if (get<bool>("active")){ 
           set<bool>("waiting", true);
           set<bool>("clamped", false);
           lastTransitionStamp = Brain.Timer.time();
        }
        break;
   }
}

void Claw::updateTelemetry(){ 
   set<bool>("in_possession", sensesObject());  
   
   if (RobotState::getStateOf("in_autonomous")){ 
      updateAuto();
   } else { 
      updateDrivercontrol();
   }  

   if (get<bool>("clamped") && get<bool>("in_possession") && !triggeredPoach){ 
      Telemetry::inst.placeValueAt<bool>(true, "elevator", "poach_requested"); 
      triggeredPoach = true;
   } else if(!get<bool>("clamped")){
      triggeredPoach = false;
   } 

}  

void RunClaw::start(){ 
  return;
}

void RunClaw::periodic(){ 
   clawRef.periodic();
} 

bool RunClaw::isOver(){ 
    return false;
} 

void RunClaw::end(){ 
    return;
} 

//------------------------------------------------

