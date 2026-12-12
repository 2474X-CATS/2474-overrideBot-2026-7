#include "claw.h" 

Claw* Claw::globalPtr = nullptr; 

const double Claw::MAXIMUM_TOLERABLE_DISTANCE = 85; 
const int Claw::SCORE_DELAY_MILLIS = 0;
const double Claw::MIN_CLEARANCE = 150;

Claw::Claw() : 
Subsystem( 
   "claw", 
   {
    (EntrySet){"active", EntryType::BOOL}, 
    (EntrySet){"in_possession", EntryType::BOOL},
    (EntrySet){"waiting", EntryType::BOOL},
    (EntrySet){"scoop", EntryType::BOOL}, //0 none //1 clamped //2 spinning
    (EntrySet){"auto_clamp_enabled", EntryType::BOOL},  
    (EntrySet){"open", EntryType::BOOL}
   }
),
clamp(vex::motor(vex::PORT1)),
objectDetector(vex::distance(vex::PORT12))
{
   globalPtr = this; 
};

Claw& Claw::getObject(){ 
    return *globalPtr;
}

void Claw::init(){  
    clamp.setBrake(vex::brakeType::coast); 
    clamp.setPosition(0, vex::rotationUnits::rev); 
    clearance = MIN_CLEARANCE; 
    lastTransitionStamp = Brain.Timer.time();  
}

void Claw::periodic(){
  if (get<bool>("open")){ 
    clamp.spin(vex::directionType::rev, 12, vex::voltageUnits::volt);
  } else if (get<bool>("scoop")){
    clamp.spin(vex::directionType::fwd, 12, vex::voltageUnits::volt);
  } else {
    clamp.stop(); 
  }
} 

void Claw::stop(){
   clamp.stop(); 
}

bool Claw::sensesObject(){
    return objectDetector.objectDistance(vex::distanceUnits::mm) < MAXIMUM_TOLERABLE_DISTANCE;
}

void Claw::updateDrivercontrol(){ 
   set<bool>("open", RobotState::getStateOf("opening")); 
   set<bool>("scoop", RobotState::getStateOf("scooping"));
} 

void Claw::updateAuto(){
   SuperStructurePosition pos = static_cast<SuperStructurePosition>(Telemetry::inst.getValueAt<int>("ss_manager", "position"));
   switch (pos){ 
      case STANDING:
        set<bool>("scoop", get<bool>("in_possession"));
        set<bool>("open", !get<bool>("in_possession"));
        break;
      case MATCHLOADING:
        set<bool>("scoop", true);  
        set<bool>("open", false);
        break;
      case PRIMED:
      case IDLE:
        set<bool>("open", false); 
        set<bool>("scoop", false); 
        break;
      case AUTO:
        if (get<bool>("waiting")){
          if (Brain.Timer.time() - lastTransitionStamp >= SCORE_DELAY_MILLIS){ 
            set<bool>("active", false);
            set<bool>("waiting", false); 
            set<bool>("open", true);
            Telemetry::inst.placeValueAt<bool>(true, "ss_manager", "task_completed"); 
            clearance = 0;
          } 
        } else if (get<bool>("active")){ 
           set<bool>("waiting", true);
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

   bool signalPoach = get<bool>("in_possession") && !get<bool>("scoop"); 

   if (signalPoach && !triggeredPoach){ 
      Telemetry::inst.placeValueAt<bool>(true, "elevator", "poach_requested"); 
      triggeredPoach = true;
   } else if(!get<bool>("in_possession") && get<bool>("scoop")){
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

