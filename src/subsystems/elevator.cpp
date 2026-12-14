#include "elevator.h" 
#include "../utilities/functools.h"

Elevator* Elevator::globalPtr = nullptr;

const double Elevator::MAX_HEIGHT = (40 * 25.4); 
const double Elevator::PRIMING_SPEED = 12;
const int Elevator::MACRO_DURATION = 250;

const double Elevator::SPOOL_DIAMETER = Elevator::MAX_HEIGHT / (4.34/*2.08*/ * M_PI);

Elevator& Elevator::getObject(){
  return *globalPtr;
}

Elevator::Elevator() : 
    Subsystem( 
        "elevator", 
        { 
            (EntrySet){"active", EntryType::BOOL}, //In a macro?
            (EntrySet){"requested_setpoint", EntryType::DOUBLE},
            (EntrySet){"requesting_setpoint", EntryType::BOOL},
            (EntrySet){"percentage_extended", EntryType::DOUBLE}, 
            (EntrySet){"poach_requested", EntryType::BOOL},  
            (EntrySet){"reached", EntryType::BOOL}, 
            (EntrySet){"stuck", EntryType::BOOL}
        }
    ),
    lifterTL(vex::motor(vex::PORT2, vex::ratio18_1)),
    lifterBL(vex::motor(vex::PORT9, vex::ratio18_1)),
    lifterTR(vex::motor(vex::PORT10, vex::ratio18_1, true)),
    rot(vex::rotation(vex::PORT3))
    {
        globalPtr = this;
    };

void Elevator::init(){

    lifterTL.setStopping(vex::brakeType::hold);  
    lifterBL.setStopping(vex::brakeType::hold);  
    lifterTR.setStopping(vex::brakeType::hold);   
    
    //rot.setReversed(true);
    rot.setPosition(0, vex::rotationUnits::rev); 
    
    PIDConstants elevPID; 
    elevPID.P = 0.025;
    elevPID.I = 4.75;
    PIDConstants elevPID;

    elevPID.P = 0.018;
    elevPID.I = 5.5;
    elevPID.D = 0.001;
    elevPID.iLimit = 1;
    elevPID.errorTolerance = 2.5;
    elevPID.maximumOutput = 12;
    
    currentSetpoint = 0;
    controller = new pidcontroller(elevPID, 0); 
}

void Elevator::stop(){ 
   move(0);
}

void Elevator::toggle(){
  double toggleSpeed = Telemetry::inst.getValueAt<double>("toggle", "speed"); 
  lifterBL.spin(vex::directionType::fwd, -toggleSpeed, vex::voltageUnits::volt); 
  lifterBR.spin(vex::directionType::fwd, -toggleSpeed, vex::voltageUnits::volt);    
  lifterTL.stop();
  //lifterTR.stop();
  
  lifterBL.spin(vex::directionType::fwd, -toggleSpeed, vex::voltageUnits::volt);     
  lifterTL.stop();
  lifterTR.stop();
}

void Elevator::move(double output){  
  lifterTL.spin(vex::directionType::fwd, output, vex::voltageUnits::volt); 
  lifterBL.spin(vex::directionType::fwd, output, vex::voltageUnits::volt); 
  lifterBR.spin(vex::directionType::fwd, output, vex::voltageUnits::volt); 
}

void Elevator::move(double output){   
  lifterTL.spin(vex::directionType::fwd, output, vex::voltageUnits::volt); 
  lifterTR.spin(vex::directionType::fwd, output, vex::voltageUnits::volt);  
  lifterBL.spin(vex::directionType::fwd, output, vex::voltageUnits::volt); 
} 

void Elevator::periodic(){
   double elevatorOutput = 0;
   if (poached){
      if (Brain.Timer.time() - poachTimestamp > 100){ 
         poached = false;
      }
   } else if (get<bool>("poach_requested") && !RobotState::getStateOf("in_autonomous")){ 
      poached = true; 
      poachTimestamp = Brain.Timer.time();
      set<bool>("poach_requested", false);
   }

   if (poached){
       elevatorOutput = 5; 
   } else if (currentState == ElevatorState::E_PURSUING){    
     //Telemetry::inst.placeValueAt<double>(controller->getSetpoint(), "graph_data", "setpoint");
     //Telemetry::inst.placeValueAt<double>(getPosition(), "graph_data", "error"); 
     elevatorOutput = controller->calculate(getPosition(), Brain.Timer.time()); 
   } else if (currentState == ElevatorState::E_HOLDING){ 
     if (RobotState::getStateOf("in_autonomous")){ 
      if (currentSetpoint <= 0){ 
         elevatorOutput = -12;
      } 
     } else { 
      elevatorOutput = PRIMING_SPEED * raisingDirection; 
      if (elevatorOutput < 0 && Telemetry::inst.getValueAt<bool>("claw", "in_possession")){ 
        elevatorOutput *= 0.5; 
      }
     }
     
   } else if (currentState == ElevatorState::E_SCORING){ 
     elevatorOutput = -6;
   } 
   
   if (elevatorOutput == 0){  
    toggle();
   } else { 
    move(elevatorOutput);  
   }  

}

void Elevator::updateDrivercontrol(){  
  currentState = E_HOLDING;
  if (RobotState::getStateOf("rise")){ 
     raisingDirection = 1;
  } else if (RobotState::getStateOf("fall")){ 
     raisingDirection = -1;
  } else { 
     raisingDirection = 0;
  }   
} 

void Elevator::updateAuto(){  
    if (currentState == ElevatorState::E_PURSUING){
      if (reachedSetpoint()){
        currentState = ElevatorState::E_HOLDING;  
      }
    } else if (currentState == ElevatorState::E_SCORING){ 
        regulatePriming();
    } else {
        findNextSetpoint(); 
    }     
    set<bool>("reached", currentState != ElevatorState::E_PURSUING);
}

void Elevator::updateTelemetry(){   
    set<double>("percentage_extended", rot.position(vex::rotationUnits::rev) / 2.22);
    set<bool>("stuck", (get<double>("percentage_extended") > 0.75) && getVelocity() < 100);  
    //Brain.Screen.printAt(20, 120, "Rotations: %.2f", rot.position(vex::rotationUnits::rev));
void Elevator::updateTelemetry(){
    set<double>("percentage_extended", rot.position(vex::rotationUnits::rev) / 2.22);  
    Brain.Screen.printAt(20, 120, "Percent: %.2f", get<double>("percentage_extended")); 
    if (RobotState::getStateOf("in_autonomous")){ 
      updateAuto();
    } else {
      updateDrivercontrol();
    } 
} 

double Elevator::getPosition(){ 
    return (rot.position(vex::rotationUnits::rev) * M_PI * SPOOL_DIAMETER); 
}  

double Elevator::getVelocity(){ 
    return (rot.velocity(vex::velocityUnits::rpm) * M_PI * SPOOL_DIAMETER);
}

void Elevator::setSetpoint(double setpoint){   
   if (currentSetpoint == setpoint){ 
      return;
   } 
   controller->reset();
   controller->setSetpoint(setpoint); 
   controller->setLastTimestamp(Brain.Timer.time());
   currentSetpoint = setpoint;
   currentState = ElevatorState::E_PURSUING;
}

bool Elevator::reachedSetpoint(){
   return controller->atSetpoint(getPosition()) || get<bool>("stuck");
}

void Elevator::findNextSetpoint(){ 
   SuperStructurePosition pos = static_cast<SuperStructurePosition>(Telemetry::inst.getValueAt<int>("ss_manager", "position"));
   switch (pos){
      case MATCHLOADING:
      case STANDING:
      case IDLE:
          setSetpoint(-2);
          break;
      case AUTO:
          if (get<bool>("active")){
            currentState = ElevatorState::E_SCORING;
            scoreStamp = Brain.Timer.time(); 
          } 
          break;
      case PRIMED:
          if (get<bool>("requesting_setpoint")){
            setSetpoint(get<double>("requested_setpoint"));
            set<bool>("requesting_setpoint", false);
          } 
          break;
      default: 
          break;
    }
} 

void Elevator::regulatePriming(){
  if (Brain.Timer.time() - scoreStamp >= MACRO_DURATION){
      currentState = ElevatorState::E_HOLDING;
      set<bool>("active", false);
      Telemetry::inst.placeValueAt<bool>(true, "claw", "active");
  }
}

//--------------------------------------- 

void RunElevator::start(){ 
  return;
} 

void RunElevator::periodic(){ 
  elevatorRef.periodic();
} 

bool RunElevator::isOver(){ 
  return false;
} 

void RunElevator::end(){ 
  return;
} 

//--------------------------------------------------------------------------------------------- 

const double FrontRunElevatorSetpoint::STACK_HEIGHT =  6.5 * 25.4; 

void FrontRunElevatorSetpoint::start(){ 
  return;
  return;
} 

void FrontRunElevatorSetpoint::periodic(){ 
  Telemetry::inst.placeValueAt<bool>(true, "elevator", "requesting_setpoint");  
  Telemetry::inst.placeValueAt<double>(stacks * STACK_HEIGHT + offset, "elevator", "requested_setpoint");  
  ran = true;
} 

bool FrontRunElevatorSetpoint::isOver(){ 
  return ran;
} 

void FrontRunElevatorSetpoint::end(){ 
  return;
} 