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
    //set<bool>("must_flip", true);
    colorSensor.setLight(vex::ledState::on); 
    colorSensor.setLightPower(100);  
} 

void Toggle::initializeGrid(){ 
  desiredColor = RobotState::getStateOf("is_team_color_blue") ? vex::color::blue : vex::color::red;
  unwantedColor = desiredColor == vex::color::blue ? vex::color::red : vex::color::blue;   
  
  speedyGrid[0] = 0; //90 deg facing ^  
  speedyGrid[3] = -1; //270 deg facing

  if (RobotState::getStateOf("starting_left")){ //Must remember that toggles face opposite direction of drivebase
     speedyGrid[1] = 0;//180 deg facing <-
     speedyGrid[2] = -1;//0 deg facing ->
  } else { 
     speedyGrid[1] = -1;//180 deg facing <-
     speedyGrid[2] = 0;//0 deg facing ->
  } 
}

int Toggle::findQuadrant(){  
  int quadrant;
  double heading = Telemetry::inst.getValueAt<double>("odometry", "heading_deg"); 
  if (heading >= 45 && heading < 135){ 
    quadrant = 0;
  } else if (heading >= 135 && heading < 225){ 
    quadrant = 1;
  } else if (heading >= 225 && heading < 315){ 
    quadrant = 2;
  } else { 
    quadrant = 3;
  } 
  return quadrant;
}

void Toggle::refreshData(){ 
    
  if (!initialized){ 
      initializeGrid();  
      initialized = true;
    }   

    if (!RobotState::getStateOf("in_autonomous")){ 
      set<bool>("auto_spin_enabled", true);
    }  

    bool fastMode = true;

    if (get<bool>("auto_spin_enabled") && colorSensor.isNearObject()){ 
      vex::color color = colorSensor.color();
      if (color != desiredColor){
         set<bool>("must_flip", true);
         int code = color == unwantedColor ? -1 : 0;
         int fastCode = speedyGrid[findQuadrant()]; 
         fastMode = fastCode == code;
      } else {
         set<bool>("must_flip", false);
      }
    } else {
      set<bool>("must_flip", false);
    }  

    fastMode = fastMode || RobotState::getStateOf("toggle");
   
    if (RobotState::getStateOf("toggle") || get<bool>("must_flip")){  
      double toggleSpeed = fastMode ? 12 : 7.5;
      set<double>("speed", toggleSpeed);
    } else {
      set<double>("speed", 0); 
    }

}


