#include "toggle.h" 

Toggle::Toggle(): 
    Subsystem(
      "toggle",
      {
         (EntrySet){"is_on", EntryType::BOOL}, 
         (EntrySet){"must_flip", EntryType::BOOL}, 
         (EntrySet){"auto_spin_enabled", EntryType::BOOL}, 
         (EntrySet){"speed", EntryType::DOUBLE}
      }
    ),
    colorSensor(vex::optical(vex::PORT8)), 
    frontToggle(vex::pneumatics(Brain.ThreeWirePort.C))
    { 
       return;
    };


void Toggle::init(){   
    set<double>("speed", 0);
    //set<bool>("must_flip", true);
    colorSensor.setLight(vex::ledState::on); 
    colorSensor.setLightPower(100);    
    frontToggle.set(false); 
} 

void Toggle::initializeGrid(){    
  //speedyGrid[0] = 0; //90 deg facing ^  
  //speedyGrid[3] = -1; //270 deg facing 
  if (RobotState::getStateOf("is_team_color_blue")){ 
    desiredColor = vex::color::blue; 
    unwantedColor = vex::color::red; 
  } else { 
    desiredColor = vex::color::red; 
    unwantedColor = vex::color::blue; 
  } 

  if (RobotState::getStateOf("starting_left")){ //Must remember that toggles face opposite direction of drivebase
     leftFast = -1; 
     rightFast = 0;
  } else {
     leftFast = 0; 
     rightFast = -1;
  }   
  
}

int Toggle::findFastCode(){  
  int quadrant;
  double heading = Telemetry::inst.getValueAt<double>("odometry", "heading_deg"); 
  if (heading >= 45 && heading < 135){ 
    quadrant = 0;
  } else if (heading >= 135 && heading < 225){ 
    quadrant = leftFast;
  } else if (heading >= 225 && heading < 315){ 
    quadrant = -1;
  } else { 
    quadrant = rightFast;
  } 
  return quadrant;
}

int Toggle::getColorCode(vex::color color){ 
   int code; 
   if (color == desiredColor){ 
      code = 1;
   } else if (color == unwantedColor){ 
      code = -1;
   } else { 
      code = 0; 
   }
   return code;
} 

void Toggle::updateTelemetry(){ 
    
    if (!initialized){ 
      initializeGrid();  
      initialized = true;
    }   

    if (!RobotState::getStateOf("in_autonomous")){ 
      set<bool>("auto_spin_enabled", true);
    }  

    bool fastMode = true;

    if (get<bool>("auto_spin_enabled") && colorSensor.isNearObject()){ 
      //vex::color color = colorSensor.color(); 
      int code = getColorCode(colorSensor.color());  
      //Brain.Screen.printAt(20, 100, "Color code: %d", code);
      if (code != 1){
         set<bool>("must_flip", true);
         //int fastCode = speedyGrid[findQuadrant()]; 
         fastMode = code == findFastCode(); 
      } else {
         set<bool>("must_flip", false);
      }
    } else {
      set<bool>("must_flip", false); 
      //Brain.Screen.clearLine(100);
    }  

    fastMode = fastMode || RobotState::getStateOf("toggle");
   
    if (RobotState::getStateOf("toggle") || get<bool>("must_flip")){  
      double toggleSpeed = fastMode ? 12 : 7.5;
      set<double>("speed", toggleSpeed);
    } else {
      set<double>("speed", 0); 
    } 

}

void Toggle::periodic(){ 
  frontToggle.set(RobotState::getStateOf("front_toggle"));
}

void Toggle::stop(){ 
  frontToggle.set(false);
}