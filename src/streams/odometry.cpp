#include "odometry.h" 
#include "../utilities/functools.h" 

const double Odometry::INERTIAL_WHEEL_RADIUS = 25.4; 
const double Odometry::ANG_ROT_DIST_FROM_CENTER = 2.880412 * 25.4; //
const double Odometry::GOAL_WIDTH = 6 * 25.4; 
const double Odometry::MATCHLOAD_CLEARANCE_MM = 225;   

const double Odometry::OFFSET_COR_X = 0;
const double Odometry::OFFSET_COR_Y = 0.25 * 25.4;

//const Odometry* Odometry::obj = nullptr;

Location* Odometry::locations[13] = { 
   new Location(
     "all_nat_neu",
     TILE_SIZE_MM * 4, TILE_SIZE_MM, 
     Odometry::GOAL_WIDTH/2
   ),
   new Location(
     "all_nat_all", 
     TILE_SIZE_MM * 2, TILE_SIZE_MM * 1, 
     Odometry::GOAL_WIDTH/2
   ),  
   new Location( 
     "all_for_all", 
     TILE_SIZE_MM *1, TILE_SIZE_MM * 2, 
     Odometry::GOAL_WIDTH/2
   ),  
   new Location(
     "all_for_neu", 
     TILE_SIZE_MM *1, TILE_SIZE_MM * 4,
     Odometry::GOAL_WIDTH/2
   ),   
   new Location( 
     "opp_nat_neu", 
     TILE_SIZE_MM *5, TILE_SIZE_MM * 2, 
     Odometry::GOAL_WIDTH/2
   ),  
   new Location(
     "opp_nat_all", 
     TILE_SIZE_MM *5, TILE_SIZE_MM * 4, 
     Odometry::GOAL_WIDTH/2
   ),   
   new Location( 
     "opp_for_all", 
     TILE_SIZE_MM *4, TILE_SIZE_MM * 5, 
     Odometry::GOAL_WIDTH/2
   ),   
   new Location( 
     "opp_for_neu", 
     TILE_SIZE_MM * 2, TILE_SIZE_MM * 5, 
     Odometry::GOAL_WIDTH/2
   ),  
   new Location(
     "central_goal", 
     TILE_SIZE_MM * 3, TILE_SIZE_MM * 3, 
     Odometry::GOAL_WIDTH/2
   ),  
   new Location( 
     "matchloader_bottom_left",
     TILE_SIZE_MM * 0.5, TILE_SIZE_MM * 0.5, 
     TILE_SIZE_MM / 2
   ),  
   new Location(
     "matchloader_bottom_right", 
     TILE_SIZE_MM * 5.5, TILE_SIZE_MM * 0.5, 
     TILE_SIZE_MM / 2
   ),   
   new Location( 
     "matchloader_top_left", 
     TILE_SIZE_MM * 0.5, TILE_SIZE_MM * 5.5,
     TILE_SIZE_MM / 2
   ),   
   new Location(
     "matchloader_top_right", 
     TILE_SIZE_MM * 5.5, TILE_SIZE_MM * 5.5,
     TILE_SIZE_MM / 2
   )
};

Location* Odometry::getLocation(int index){ 
   return locations[index];
}

Odometry::Odometry(bool usingTendy):
    DataStream(
      "odometry",
       {  
           //(EntrySet){"starting_left", EntryType::BOOL},
           (EntrySet){"x_position_mm", EntryType::DOUBLE},
           (EntrySet){"y_position_mm", EntryType::DOUBLE},
           (EntrySet){"tip_x_position_mm", EntryType::DOUBLE},
           (EntrySet){"tip_y_position_mm", EntryType::DOUBLE},
           (EntrySet){"heading_deg", EntryType::DOUBLE}, 
           (EntrySet){"velocity_ms", EntryType::DOUBLE},  
           (EntrySet){"immediate_distance", EntryType::DOUBLE},
           (EntrySet){"oriented_c", EntryType::BOOL},
           //(EntrySet){"forward_acceleration", EntryType::DOUBLE}, 
           (EntrySet){"obstructed", EntryType::BOOL},  
           (EntrySet){"dr_reset_triggered", EntryType::BOOL},  
           (EntrySet){"ang_reset_triggered", EntryType::BOOL}, 
           (EntrySet){"proxy_reset_triggered", EntryType::BOOL}, 
           (EntrySet){"goal_index", EntryType::INT},
           (EntrySet){"factor_left", EntryType::BOOL},
           (EntrySet){"factor_right", EntryType::BOOL},
           (EntrySet){"factor_front", EntryType::BOOL},
           (EntrySet){"factor_back", EntryType::BOOL},
           (EntrySet){"opened", EntryType::BOOL}
       }
    ),
    gyro(vex::inertial(vex::PORT12)), 
    linRot(vex::rotation(vex::PORT11)),
    angRot(vex::rotation(vex::PORT16)),
    frontDist(vex::distance(vex::PORT7)),
    leftDist(vex::distance(vex::PORT18)),
    rightDist(vex::distance(vex::PORT9)), 
    backDist(vex::distance(vex::PORT21))
    { 
       set<bool>("oriented_c", true); 
    };

Odometry::Odometry():
    DataStream(
      "odometry",
       {
           //(EntrySet){"starting_left", EntryType::BOOL},  
           (EntrySet){"x_position_mm", EntryType::DOUBLE}, 
           (EntrySet){"y_position_mm", EntryType::DOUBLE},  
           (EntrySet){"tip_x_position_mm", EntryType::DOUBLE},
           (EntrySet){"tip_y_position_mm", EntryType::DOUBLE},
           (EntrySet){"heading_deg", EntryType::DOUBLE}, 
           (EntrySet){"velocity_ms", EntryType::DOUBLE},  
           (EntrySet){"immediate_distance", EntryType::DOUBLE},
           (EntrySet){"oriented_c", EntryType::BOOL},
           //(EntrySet){"forward_acceleration", EntryType::DOUBLE}, 
           (EntrySet){"obstructed", EntryType::BOOL},
           (EntrySet){"dr_reset_triggered", EntryType::BOOL},  
           (EntrySet){"ang_reset_triggered", EntryType::BOOL}, 
           (EntrySet){"goal_index", EntryType::INT},
           (EntrySet){"factor_left", EntryType::BOOL}, 
           (EntrySet){"factor_right", EntryType::BOOL}, 
           (EntrySet){"factor_front", EntryType::BOOL}, 
           (EntrySet){"factor_back", EntryType::BOOL},
           (EntrySet){"opened", EntryType::BOOL},
           (EntrySet){"cemented", EntryType::BOOL}, 
           (EntrySet){"tipsy", EntryType::BOOL}
       }
    ),
    gyro(vex::inertial(vex::PORT14)), 
    linRot(vex::rotation(vex::PORT7)),
    angRot(vex::rotation(vex::PORT6)),
    frontDist(vex::distance(vex::PORT5)),
    leftDist(vex::distance(vex::PORT13)),
    rightDist(vex::distance(vex::PORT4)), 
    backDist(vex::distance(vex::PORT21))
    {
       set<bool>("oriented_c", true);  
       //set<bool>("dr_reset_triggered", true); 
       //set<bool>("factor_left", true); 
       //set<bool>("factor_right", true); 
       //set<bool>("factor_back", true); 
    };

void Odometry::init(){  
   linRot.setReversed(true);  
   linRot.setPosition(0, vex::rotationUnits::rev); 
   angRot.setPosition(0, vex::rotationUnits::rev);
   gyro.calibrate();
   while (gyro.isCalibrating()){ 
    vex::this_thread::yield();
   } 
   vex::wait(100, vex::msec);
   gyro.setHeading(90, vex::rotationUnits::deg);
   lastFwdPos = 0;
   lastStrafePos = 0;
} 

double Odometry::getHeading(){ 
  double heading = gyro.heading(); 
  if (get<bool>("oriented_c")){ 
      heading = flipOrientation(heading); 
  }  
  return heading;
}    

double Odometry::getProcessedHeading(){
  double heading = getHeading();  
  if (RobotState::getStateOf("inverted")){ 
        heading = angleSum(heading, 180);
  } 
  return heading; 
}

double Odometry::getTheta(){ 
  double currentHeading = getHeading();
  double trans = angleDifference(currentHeading, lastHeading);
  lastHeading = currentHeading;
  return trans;
}

double Odometry::getStrafeTrans(){ 
  double currentPos = angRot.position(vex::rotationUnits::rev);
  double trans = (currentPos - lastStrafePos) * 2 * M_PI * INERTIAL_WHEEL_RADIUS;  
  lastStrafePos = currentPos;
  return 0;//trans;
}

double Odometry::getForwardTrans(){  
  double currentPos = linRot.position(vex::rotationUnits::rev);
  double trans = (currentPos - lastFwdPos) * 2 * M_PI * INERTIAL_WHEEL_RADIUS;  
  lastFwdPos = currentPos;
  return trans;
}

void Odometry::deriveSimpleTranslations(double& xTrans, double &yTrans, double forwardDist, double strafeDist, double heading){ 
   xTrans = cos(toRadians(heading)) * forwardDist + sin(toRadians(heading)) * strafeDist; 
   yTrans = sin(toRadians(heading)) * forwardDist + cos(toRadians(heading)) * strafeDist; 
} 

void Odometry::deriveArcTranslations(double& xTrans, double& yTrans, double forwardDist, double strafeDist, double thetaTrans, double heading){ 
  if (fabs(thetaTrans) < 0.001){ 
    deriveSimpleTranslations(xTrans, yTrans, forwardDist, strafeDist, heading); 
  } else { 
    thetaTrans = toRadians(thetaTrans); 
    double radsHeading = toRadians(heading);

    double rFwd = forwardDist / thetaTrans;
    double rStr = strafeDist / thetaTrans;
    
    double xTransFwd = rFwd * sin(thetaTrans); 
    double yTransFwd = rFwd * (1 - cos(thetaTrans));  

    double xTransStr = rStr * (1 - cos(thetaTrans)); 
    double yTransStr = rStr * sin(thetaTrans);  
    
    double relX = xTransFwd + xTransStr; 
    double relY = yTransFwd + yTransStr;
    
    xTrans = relX * cos(radsHeading) + relY * sin(radsHeading); 
    yTrans = relX * sin(radsHeading) + relY * cos(radsHeading);
  }
}

void Odometry::generateReckoningTranslations(double& xTrans, double& yTrans, double delta){ 
  
  double currentHeading = getHeading(); 
  double strafeTrans = getStrafeTrans();
  double fwdTrans = getForwardTrans();  
  double theta = getTheta();

  set<double>("heading_deg", RobotState::getStateOf("inverted") ? angleSum(currentHeading, 180) : currentHeading); 
  set<double>("velocity_ms",  (RobotState::getStateOf("inverted") ? fwdTrans * -1 : fwdTrans) / delta); 
  set<double>("immediate_distance", fwdTrans);
  
  deriveArcTranslations(xTrans, yTrans, fwdTrans, strafeTrans, theta, currentHeading);
};

void Odometry::refreshData(){  
    set<bool>("obstructed", frontDist.objectDistance(vex::distanceUnits::mm) <= 125);  
    double currentTimestamp = Brain.Timer.time();   

    if (initialized){
      double delta = (currentTimestamp - lastTimestamp) / 1000.0;    
      
      double xTrans;
      double yTrans;

      generateReckoningTranslations(xTrans, yTrans, delta);
       
      if (stillStamp == -1 || fabs(get<double>("velocity_ms")) > 150){ 
        stillStamp = Brain.Timer.time();
      } 
      
      set<bool>("cemented", fabs(get<double>("velocity_ms")) < 150 && get<bool>("obstructed"));
      set<bool>("tipsy", fabs(gyro.gyroRate(vex::axisType::yaxis, vex::velocityUnits::dps)) > 5);

      Brain.Screen.printAt(20, 200, "Heading: %.2f", getHeading());

      xCenterOfRot += xTrans;
      yCenterOfRot += yTrans;

      if (get<bool>("dr_reset_triggered")){
        laserCalibrate(xCenterOfRot, yCenterOfRot); 
        set<bool>("dr_reset_triggered", false); 
      }

      double headingRads = toRadians(getHeading());
      
      set<double>("x_position_mm", xCenterOfRot - (cos(headingRads) * OFFSET_COR_Y + sin(headingRads) * OFFSET_COR_X));
      set<double>("y_position_mm", yCenterOfRot - (cos(headingRads) * OFFSET_COR_X + sin(headingRads) * OFFSET_COR_Y));
       
      set<double>("tip_x_position_mm", get<double>("x_position_mm") + cos(headingRads) * (ROBOT_LENGTH_MM/2.0)); 
      set<double>("tip_y_position_mm", get<double>("y_position_mm") + sin(headingRads) * (ROBOT_LENGTH_MM/2.0));  

      if (get<bool>("ang_reset_triggered")){ 
       snapHeading();
       set<bool>("ang_reset_triggered", false);
      } 

      set<bool>("opened", true);
    } else {
      calibratePerspective(); 
      initialized = true;
    }
    lastTimestamp = currentTimestamp; 
} 

void Odometry::laserCalibrate(double& resX, double& resY){ 
  double xAccum = 0;
  int xCount = 0;
  double yAccum = 0;
  int yCount = 0; 
  
  if (get<bool>("factor_front")){ 
     Brain.Screen.print("Front"); 
     Brain.Screen.newLine();
     findTranslations(xAccum, yAccum, xCount, yCount, frontDist, 0, 0, (25.4 * 3.501)); 
     set<bool>("factor_front", false);
  }

  if (get<bool>("factor_left")){  
     Brain.Screen.print("Left"); 
     Brain.Screen.newLine();
     findTranslations(xAccum, yAccum, xCount, yCount, leftDist, 90, (ROBOT_WIDTH_MM/2.0) - (2.136526 * 25.4), 0); 
     set<bool>("factor_left", false);
  }

  if (get<bool>("factor_right")){  
     Brain.Screen.print("Right"); 
     Brain.Screen.newLine();
     findTranslations(xAccum, yAccum, xCount, yCount, rightDist, -90, (ROBOT_WIDTH_MM/2.0) - (2.136526 * 25.4), 0); 
     set<bool>("factor_right", false); 
  }   

  if (get<bool>("factor_back")){ 
     Brain.Screen.print("Back"); 
     Brain.Screen.newLine();
     findTranslations(xAccum, yAccum, xCount, yCount, backDist, 180, (ROBOT_LENGTH_MM/2.0) - ((5.0625 + 2.5) * 25.4), 0);  
     set<bool>("factor_back", false); 
  } 

  Brain.Screen.newLine();
  
  if (xCount > 0){ 
    resX = (xAccum * 1.0) / xCount;
  }   

  if (yCount > 0){ 
    resY = (yAccum * 1.0) / yCount;
  } 

  distCapped = true;

}

void Odometry::snapHeading(){  
   double resultantHeading;
   double rawHeading = gyro.heading(); 
   if (rawHeading > 45 && rawHeading < 135){  
     resultantHeading = 90;
   } else if (rawHeading > 135 && rawHeading < 225) { 
     resultantHeading = 180; 
   } else if (rawHeading > 225 && rawHeading < 315){ 
     resultantHeading = 270;
   } else { 
     resultantHeading = 0;
   } 
   gyro.setHeading(resultantHeading, vex::rotationUnits::deg); 
}

double Odometry::getApplicableWallHeading(double currentHeading){ 
  double res = 0;   

  if (distCapped){ 
     double coords[2] = {get<double>("x_position_mm"), get<double>("y_position_mm")};   
     double headingRads = toRadians(currentHeading);
  
     double anchors[4][2] = { 
     {TILE_SIZE_MM * 3, TILE_SIZE_MM * 6},  //top
     {TILE_SIZE_MM * 6, TILE_SIZE_MM * 3},  //right
     {0, TILE_SIZE_MM * 3},  //left
     {TILE_SIZE_MM * 3, 0} //bottom
     }; 
   
     double minDist = -1;  
     int wall = -1;
     double projectedPoint[2] = {0,0};
     for (int i = 0; i < 4; i ++){  
       double distFromCoords = hypot(anchors[i][0] - coords[0], anchors[i][1] - coords[1]);
       projectedPoint[0] = coords[0] + cos(headingRads) * distFromCoords;
       projectedPoint[1] = coords[1] + sin(headingRads) * distFromCoords; 
       double midDist = hypot(anchors[i][0] - projectedPoint[0], anchors[i][1] - projectedPoint[1]);
       if (minDist == -1 || midDist < minDist){ 
        minDist = midDist; 
        wall = i;
       }
     } 

    switch (wall){ 
      case 0: 
        res = 90;  
        break;
      case 1:  
        res = 180; 
        break;
      case 2:  
        res = 180; 
        break;
      case 3: 
        res = 90; 
        break;
    }
  } else {   
    Brain.Screen.print("Capped"); 
    Brain.Screen.newLine();
    if (currentHeading > 45 && currentHeading < 135){
     res = 90;
    } else if (currentHeading > 135 && currentHeading < 225){ 
     res = 180;
    } else if (currentHeading > 225 && currentHeading < 315){ 
     res = 90;
    } else { 
     res = 180;
    }
  }

  
  return res;
}

void Odometry::findTranslations(double& xCoords, double& yCoords, int& xCount, int& yCount, vex::distance& sensor, double angleOffset, double xOffset, double yOffset){ 
   
   double originHeading = getHeading();
   double sensorHeading = angleSum(originHeading, angleOffset);
   double wallHeading = getApplicableWallHeading(sensorHeading);
   
   Brain.Screen.print("Origin Heading: %.2f, Sensor Heading: %.2f, Distance from Wall: %.2f", originHeading, sensorHeading, sensor.objectDistance(vex::distanceUnits::mm)); 
   Brain.Screen.newLine(); 

   sensorHeading = toRadians(angleSum(sensorHeading, wallHeading));  

   double distance = cos(sensorHeading) * (sensor.objectDistance(vex::distanceUnits::mm) + xOffset) + sin(sensorHeading) * yOffset; 
   
   double normPosition = distance < 0 ? (TILE_SIZE_MM*6) + distance : distance;  
   
   double headingRads = toRadians(originHeading); 
  
   if (wallHeading == 90){
      yCoords += normPosition + (cos(headingRads) * OFFSET_COR_X + sin(headingRads) * OFFSET_COR_Y); 
      Brain.Screen.print("Y Position estimated: %.2f", normPosition + (cos(headingRads) * OFFSET_COR_X + sin(headingRads) * OFFSET_COR_Y)); 
      yCount++;
   } else { 
      xCoords += normPosition + (cos(headingRads) * OFFSET_COR_Y + sin(headingRads) * OFFSET_COR_X); 
      Brain.Screen.print("X Position estimated: %.2f", normPosition + (cos(headingRads) * OFFSET_COR_Y + sin(headingRads) * OFFSET_COR_X));
      xCount++; 
   }  
   Brain.Screen.newLine(); 
}

void Odometry::calibratePerspective(){ 
  gyro.setHeading(90, vex::rotationUnits::deg); 

  if (RobotState::getStateOf("starting_left")){
   for (int i = 0; i < 8; i++){
     Location* currentLocation = getLocation(i);  
     string name = currentLocation->getName(); 
     bool vertical = (name[0] == 'a' && name[4] == 'f') || (name[0] == 'o' && name[4] == 'n');
     if (vertical){  
       currentLocation->setY((TILE_SIZE_MM * 6) - currentLocation->getY()); 
     } 
     currentLocation->setX((TILE_SIZE_MM * 6) - currentLocation->getX()); 
   } 
   xCenterOfRot = (TILE_SIZE_MM * 3) - (2.551 * 25.4);
  } else { 
   xCenterOfRot = (TILE_SIZE_MM * 3) - ROBOT_WIDTH_MM + (2.551 * 25.4); 
  }  

  lastHeading = 90;
 
  yCenterOfRot = (ROBOT_LENGTH_MM/2.0); 

  xCenterOfRot += OFFSET_COR_X; 
  yCenterOfRot += OFFSET_COR_Y;

  lastTimestamp = Brain.Timer.time();
}