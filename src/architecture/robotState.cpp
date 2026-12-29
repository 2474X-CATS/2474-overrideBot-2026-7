#include "robotState.h"
#include "vex.h" 

vex::controller Controller1 = vex::controller(vex::controllerType::primary);
vex::controller Controller2 = vex::controller(vex::controllerType::partner);

bool RobotState::axisesEnabled = false;
ControlType RobotState::mode = ControlType::INITIALIZATION;

string RobotState::vibrationCode = ":)";

void RobotState::updateState()
{
   switch (mode)
   {
   case DRIVER:
      updateRegular();
      break;
   case STOPPED:
      updateStopped();
      break;
   case INITIALIZATION:
      updateInitializing();
      break;
   case MANUAL: 
   default:
      break;
   }
};

void RobotState::initializeState()
{ 
   Telemetry::inst.registerSubtable(
       "robot_state",
       {
           (EntrySet){"in_autonomous", EntryType::BOOL}, 
           (EntrySet){"inverted", EntryType::BOOL},
           (EntrySet){"is_team_color_blue", EntryType::BOOL},
           (EntrySet){"rise", EntryType::BOOL},
           (EntrySet){"fall", EntryType::BOOL},
           (EntrySet){"transmit_std", EntryType::BOOL},
           (EntrySet){"field_type_is_vex", EntryType::BOOL}, // True = VEX, False = RECF 
           (EntrySet){"starting_left", EntryType::BOOL},  
           (EntrySet){"front_toggle", EntryType::BOOL}, 
           (EntrySet){"toggle", EntryType::BOOL}, 
           (EntrySet){"clamp", EntryType::BOOL},
           (EntrySet){"multistack", EntryType::BOOL},
           (EntrySet){"k_multi", EntryType::BOOL}, 
           (EntrySet){"in_skills", EntryType::BOOL}, 
           (EntrySet){"focus_mode", EntryType::BOOL}
       });
   manuallyModifyState("field_type_is_vex", true);  
}

void RobotState::updateRegular()
{ 
   manuallyModifyState("rise", Controller1.ButtonR2.pressing()); 
   manuallyModifyState("fall", Controller1.ButtonR1.pressing());   
   manuallyModifyState("toggle", Controller1.ButtonY.pressing());    
   
   manuallyModifyState("front_toggle", Controller1.ButtonRight.pressing());
   
   manuallyModifyState("clamp", Controller1.ButtonL2.pressing());
   manuallyModifyState("focus_mode", Controller1.ButtonL1.pressing());

   if (Controller1.ButtonA.pressing() && !getStateOf("field_type_is_vex")){ 
      manuallyModifyState("k_multi", true);
   } else if (getStateOf("k_multi")){
      manuallyModifyState("k_multi", false);  
      manuallyModifyState("multistack", !getStateOf("multistack")); 
   }   
   
   manuallyModifyState("transmit_std", Controller1.ButtonB.pressing() || Controller1.ButtonDown.pressing() );  

};

void RobotState::updateStopped() { 

}; 

ControlType RobotState::getMode(){ 
   return mode;
}

void RobotState::updateInitializing()
{
   return;
}

bool RobotState::getStateOf(string key)
{
   return Telemetry::inst.getValueAt<bool>("robot_state", key);
};

bool RobotState::getExternalState(string subtable, string key)
{
   return Telemetry::inst.getValueAt<bool>(subtable, key);
};

void RobotState::vibrate()
{
   if (vibrationCode != ":)")
      Controller1.rumble(vibrationCode.c_str());
};

void RobotState::setVibrationCode(string code)
{
   vibrationCode = code;
};

void RobotState::disableVibrations()
{
   vibrationCode = ":)";
}

int RobotState::getAxisState(AxisType axisType)
{
   int axisVal = 0;
   if (axisesEnabled)
   {
      switch (axisType)
      {
      case M_LEFT_HORIZONTAL:
         axisVal = Controller1.Axis4.position();
         break;
      case M_LEFT_VERTICAL:
         axisVal = Controller1.Axis3.position();
         break;
      case M_RIGHT_HORIZONTAL:
         axisVal = Controller1.Axis1.position();
         break;
      case M_RIGHT_VERTICAL:
         axisVal = Controller1.Axis2.position();
         break; 
      case S_LEFT_HORIZONTAL:
         axisVal = Controller2.Axis4.position();
         break;
      case S_LEFT_VERTICAL:
         axisVal = Controller2.Axis3.position();
         break;
      case S_RIGHT_HORIZONTAL:
         axisVal = Controller2.Axis1.position();
         break;
      case S_RIGHT_VERTICAL:
         axisVal = Controller2.Axis2.position();
         break;
      }
   }
   return axisVal;
};

void RobotState::setMode(ControlType mod)
{
   mode = mod;
   updateStopped();
   if (mode == ControlType::DRIVER)
      axisesEnabled = true;
   else
   {
      axisesEnabled = false;
   };
};

void RobotState::manuallyModifyState(string key, bool val)
{
   Telemetry::inst.placeValueAt<bool>(val, "robot_state", key);
}; 

