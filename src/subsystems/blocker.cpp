#include "blocker.h" 

Blocker::Blocker():  
Subsystem( 
   "blocker", 
   { 
    (EntrySet){"is_on", EntryType::BOOL}
   }
),
piston(vex::pneumatics(Brain.ThreeWirePort.B))
{  
  set<bool>("is_on", true); 
}

void Blocker::init(){ 
   //piston.close();  
   return;
} 

void Blocker::periodic(){ 
   if (RobotState::getStateOf("transmit_std")){ 
      piston.open();
   } else {
      piston.close();
   } 
} 

void Blocker::updateTelemetry(){ 
    return;
} 

void Blocker::stop(){ 
    return;
    //piston.close(); 
}