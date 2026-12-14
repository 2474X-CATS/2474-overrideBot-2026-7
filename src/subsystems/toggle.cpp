#include "toggle.h" 

Toggle::Toggle(): 
    DataStream(
      "toggle",
      {
         (EntrySet){"is_on", EntryType::BOOL}, 
         (EntrySet){"must_flip", EntryType::BOOL}, 
         (EntrySet){"auto_spin_enabled", EntryType::BOOL}, 
         (EntrySet){"speed", EntryType::DOUBLE}
      }
    ),
    colorSensor(vex::optical(vex::PORT8))
    {};

void Toggle::init(){   
    set<double>("speed", 0);
    set<bool>("must_flip", true);
    colorSensor.setLight(vex::ledState::on); 
    colorSensor.setLightPower(100);
}

void Toggle::refreshData(){  
    if (!RobotState::getStateOf("in_autonomous")){ 
      set<bool>("auto_spin_enabled", true);
    } 

    vex::color color = colorSensor.color();
    
    if (colorSensor.isNearObject()){
      if (RobotState::getStateOf("is_team_color_blue")){ 
         set<bool>("must_flip", color != vex::color::blue); 
      } else { 
         set<bool>("must_flip", color != vex::color::red); 
      } 
    } else {
      set<bool>("must_flip", false);
    }

    if (RobotState::getStateOf("toggle") || (get<bool>("auto_spin_enabled") && get<bool>("must_flip"))){  
      set<double>("speed", 12);
      if (!RobotState::getStateOf("toggle")){   
         set<double>("speed", 8);
      } 
    } else {
      set<double>("speed", 0); 
    }

}


