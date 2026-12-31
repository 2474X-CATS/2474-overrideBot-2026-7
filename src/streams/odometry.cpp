
#include "odometry.h" 
#include "../utilities/functools.h"  
#include "../subsystems/drivebase.h"

const double Odometry::INERTIAL_WHEEL_RADIUS = 25.4;
const double Odometry::TRACK_WIDTH_MM = ROBOT_WIDTH_MM - (2 * 2 * 25.4); 

const double Odometry::GOAL_WIDTH = 6 * 25.4; 
const double Odometry::GOAL_CLEARANCE_MM = 75;

const double Odometry::OFFSET_COR_X = 0;
const double Odometry::OFFSET_COR_Y = 0; 

const double Odometry::INERTIAL_ANGLE_CONSTANT = 7200/7172.04; 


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
       initializeOffsets();  
       initializeProcessNoise();
    };

void Odometry::init(){ 
   linRot.setReversed(true);
   linRot.setPosition(0, vex::rotationUnits::rev); 
   angRot.setPosition(0, vex::rotationUnits::rev);
   gyro.calibrate();
   while (gyro.isCalibrating()){
    vex::this_thread::yield();
   }
   gyro.setHeading(90, vex::rotationUnits::deg);
   
   lastFwdPos = linRot.position(vex::rotationUnits::rev);
   lastStrafePos = angRot.position(vex::rotationUnits::rev);
   //-------------------------------------- 
   initializeState(); 
   //laserCalibrate(xCenterOfRot, yCenterOfRot);   

}

double Odometry::getInertialHeading(){  
  double heading = gyro.heading(vex::rotationUnits::deg);
  
  if (get<bool>("oriented_c")){ 
      heading = flipOrientation(heading); 
  }  

  return toRadians(heading);
}

double Odometry::getProcessedHeading(){
  double heading = getInertialHeading();  
  if (RobotState::getStateOf("inverted")){ 
        heading = angleSum(heading, 180);
  } 
  return heading; 
}

double Odometry::getThetaTrans(){ 
 return Telemetry::inst.getValueAt<double>("drivebase", "angular_trans");
}

double Odometry::getStrafeTrans(){ 
  double currentPos = angRot.position(vex::rotationUnits::rev);
  double trans = (currentPos - lastStrafePos) * 2 * M_PI * INERTIAL_WHEEL_RADIUS;  
  lastStrafePos = currentPos; 
  return trans;
}

double Odometry::getForwardTrans(){
  double currentPos = linRot.position(vex::rotationUnits::rev);
  double trans = (currentPos - lastFwdPos) * 2 * M_PI * INERTIAL_WHEEL_RADIUS;  
  set<double>("velocity_ms", trans / (20 / 1000.0)); 
  lastFwdPos = currentPos;
  return trans;
}

void Odometry::deriveSimpleTranslations(double& xTrans, double &yTrans, double forwardDist, double strafeDist, double heading){ 
   xTrans = cos(toRadians(heading)) * forwardDist + sin(toRadians(heading)) * strafeDist; 
   yTrans = sin(toRadians(heading)) * forwardDist - cos(toRadians(heading)) * strafeDist; 
} 

void Odometry::deriveArcTranslations(double& xTrans, double& yTrans, double forwardDist, double strafeDist, double thetaTrans, double heading){ 
  if (fabs(thetaTrans) < 0.001){ 
    deriveSimpleTranslations(xTrans, yTrans, forwardDist, strafeDist, heading); 
  } else { 
    thetaTrans = toRadians(thetaTrans); 
    double radsHeading = toRadians(heading);

    double rFwd = forwardDist / thetaTrans;
    double rStr = strafeDist / thetaTrans;
    
    double yTransFwd = rFwd * sin(thetaTrans); 
    double xTransFwd = -rFwd * (1 - cos(thetaTrans));  

    double yTransStr = rStr * (1 - cos(thetaTrans)); 
    double xTransStr = rStr * sin(thetaTrans);  
    
    double relX = xTransFwd + xTransStr; 
    double relY = yTransFwd + yTransStr;
    
    xTrans = relX * cos(radsHeading) + relY * sin(radsHeading); 
    yTrans = relX * sin(radsHeading) - relY * cos(radsHeading); 
  }
}

void Odometry::generateReckoningTranslations(double& xTrans, double& yTrans, double delta){ 
  
  double currentHeading = getInertialHeading(); 
  double strafeTrans = getStrafeTrans();
  double fwdTrans = getForwardTrans();  
  double theta = getThetaTrans();

  set<double>("heading_deg", RobotState::getStateOf("inverted") ? angleSum(currentHeading, 180) : currentHeading); 
  set<double>("velocity_ms",  (RobotState::getStateOf("inverted") ? fwdTrans * -1 : fwdTrans) / delta); 
  set<double>("immediate_distance", fwdTrans);
  
  deriveArcTranslations(xTrans, yTrans, fwdTrans, strafeTrans, theta, currentHeading);
};

void Odometry::refreshData(){ 

    set<bool>("obstructed", frontDist.objectDistance(vex::distanceUnits::mm) <= GOAL_CLEARANCE_MM);   
    set<bool>("cemented",  
      (fabs(linRot.velocity(vex::velocityUnits::rpm) * 2 * M_PI / 60 * INERTIAL_WHEEL_RADIUS) < 75) &&  
      (fabs(toDegrees(getThetaTrans())) / 0.02 < 10)
    );
    set<bool>("tipsy", fabs(gyro.gyroRate(vex::axisType::yaxis, vex::velocityUnits::dps)) > 5); 
     
    double currentTimestamp = Brain.Timer.time();   

    if (initialized){
      double delta = (currentTimestamp - lastTimestamp) / 1000.0;     
      updateEKF(); 

      double headingDeg = toDegrees(robotPose(2));   

      if (RobotState::getStateOf("inverted")){ 
        headingDeg = angleSum(headingDeg, 180);
      } 
      
      set<double>("x_position_mm", robotPose(0) - (OFFSET_COR_Y * cos(robotPose(2)) + OFFSET_COR_X * sin(robotPose(2))));
      set<double>("y_position_mm", robotPose(1) - (OFFSET_COR_Y * sin(robotPose(2)) - OFFSET_COR_X * cos(robotPose(2))));
      set<double>("heading_deg", headingDeg); 
      
      Brain.Screen.printAt(20, 20, "Pose: (%.2f, %.2f, %.2f)", get<double>("x_position_mm"), get<double>("y_position_mm"), get<double>("heading_deg"));
      
      int sign = RobotState::getStateOf("inverted") ? -1 : 1; 

      set<double>("tip_x_position_mm", get<double>("x_position_mm") + (cos(robotPose(2)) * (ROBOT_LENGTH_MM/2.0)) * sign); 
      set<double>("tip_y_position_mm", get<double>("y_position_mm") + (sin(robotPose(2)) * (ROBOT_LENGTH_MM/2.0)) * sign);  

      set<bool>("opened", true);
    } else {
      lastTimestamp = Brain.Timer.time();
    }
    lastTimestamp = currentTimestamp; 
} 

void Odometry::laserCalibrate(double& resX, double& resY){   
  return;
}

void Odometry::snapHeading(){    
  return;
}

double Odometry::getApplicableWallHeading(double currentHeading){  
   double res; 

   if (currentHeading > 45 && currentHeading < 135){
     res = 90;
   } else if (currentHeading > 135 && currentHeading < 225){ 
     res = 180;
   } else if (currentHeading > 225 && currentHeading < 315){ 
     res = 90;
   } else { 
     res = 180;
   } 
   return res;
}

void Odometry::findTranslations(double& xCoords, double& yCoords, double& xCovs, double& yCovs, int& xCount, int& yCount, vex::distance& sensor, double angleOffset, double xOffset, double yOffset){ 
   double originHeading = 90; //toDegrees(getInertialHeading()); //Set specifically for this case
   double sensorHeading = angleSum(originHeading, angleOffset);
   double wallHeading = getApplicableWallHeading(sensorHeading);
   
   sensorHeading = toRadians(angleSum(sensorHeading, wallHeading));  
    
   double sensorDist = sensor.objectDistance(vex::distanceUnits::mm); 

   if (sensorDist > 2000){ 
    return;
   } 

   double distance = cos(sensorHeading) * (sensor.objectDistance(vex::distanceUnits::mm) + xOffset) + sin(sensorHeading) * yOffset; 
   
   double normPosition = distance < 0 ? (TILE_SIZE_MM*6) + distance : distance;   

   double distCovariance = pow(sensorDist >= 200 ? sensorDist * 0.05 : 15, 2) / 3.0; 
   double laserCovariance = pow(cos(sensorHeading), 2) * distCovariance;
  
   if (wallHeading == 90){
      yCoords += normPosition;   
      yCovs += laserCovariance; 
      yCount++;
   } else { 
      xCoords += normPosition;   
      xCovs += laserCovariance;
      xCount++; 
   }   
} 

//-------------------------------------------------------------------------------------- 

void Odometry::initializeOffsets(){   

   rightDistOffset.horizontalOffset = 4.363 * 25.4; 
   rightDistOffset.verticalOffset = -0.738 * 25.4; 
   rightDistOffset.angleOffset = -90;
   
   leftDistOffset.horizontalOffset = -4.363 * 25.4;   
   leftDistOffset.verticalOffset = -0.738 * 25.4;
   leftDistOffset.angleOffset = 90;

   backDistOffset.horizontalOffset = 0;
   backDistOffset.verticalOffset = -0.714 * 25.4; 
   backDistOffset.angleOffset = 180;

} 

void Odometry::initializeState(){ 
  double xAccum = 0; 
  double xVarianceSum = 0; 
  double yVarianceSum = 0;
  int xCount = 0;
  double yAccum = 0;
  int yCount = 0; 
 
  findTranslations(xAccum, yAccum, xVarianceSum, yVarianceSum, xCount, yCount, leftDist, leftDistOffset.angleOffset, fabs(leftDistOffset.horizontalOffset), leftDistOffset.verticalOffset); 
       
  findTranslations(xAccum, yAccum, xVarianceSum, yVarianceSum, xCount, yCount, rightDist, rightDistOffset.angleOffset, fabs(rightDistOffset.horizontalOffset), rightDistOffset.verticalOffset); 
    
  findTranslations(xAccum, yAccum, xVarianceSum, yVarianceSum, xCount, yCount, backDist, backDistOffset.angleOffset, fabs(backDistOffset.verticalOffset), backDistOffset.horizontalOffset);  
  
  double x = (xAccum * 1.0) / xCount;
  double y = (yAccum * 1.0) / yCount;    

  double xCov = xVarianceSum / pow(xCount, 2); 
  double yCov = yVarianceSum / pow(yCount, 2); 

  x += OFFSET_COR_X; 
  y += OFFSET_COR_Y;  
  
  robotPose << x, y, M_PI/2; 
  
  robotCovariance.setZero();
  robotCovariance.diagonal() << xCov, yCov, pow(toRadians(0.2), 2); //Fill later with uncertainty for x, y, and theta starting position 

  initialized = true;
} 

Eigen::Matrix4d Odometry::getMeasurementNoise(){  
  //Valid read struct will automatically crop these to the valid sensors
  Eigen::Matrix4d res; 
  res.setZero();
   
  const double backFactor = 1.25;  
  const double rightFactor = 2.25;  
  const double leftFactor = 1.7; 

  double backDistance = backDist.objectDistance(vex::distanceUnits::mm); 
  double rightDistance = rightDist.objectDistance(vex::distanceUnits::mm); 
  double leftDistance = leftDist.objectDistance(vex::distanceUnits::mm);  

  double backVariance = (backDistance < 200 ? 15 : backDistance * 0.05) * backFactor; 
  double rightVariance = (rightDistance < 200 ? 15 : rightDistance * 0.05) * rightFactor; 
  double leftVariance = (leftDistance < 200 ? 15 : leftDistance * 0.05) * leftFactor; 

  res.diagonal() << pow(toRadians(0.1), 2), pow(backVariance, 2) / 3, pow(leftVariance, 2) / 3, pow(rightVariance, 2) / 3;
  return res;
}

void Odometry::initializeProcessNoise(){  
  defaultProcessNoise.setZero();
  defaultProcessNoise.diagonal() << 5.4463, 82.16251, 0.060225;
}

//----------------------------------------------------------------------------------------- 

Eigen::Matrix3d Odometry::deriveAdaptiveQU(){ 
   return defaultProcessNoise; 
} 

Eigen::Matrix3d Odometry::getStateJacobian(double relXDelta, double relYDelta, double prevTheta){ 
   Eigen::Matrix3d result; 
   result << 1, 0, -(relYDelta * sin(prevTheta)) + (relXDelta * cos(prevTheta)), 
             0, 1, (relYDelta * cos(prevTheta)) + (relXDelta * sin(prevTheta)),
             0, 0, 1;
   return result;
} 

Eigen::Matrix3d Odometry::getInputJacobianLinear(double theta){ 
   Eigen::Matrix3d result; 
   result << cos(theta), sin(theta), 0, 
             sin(theta), -cos(theta), 0, 
             0, 0, 1;  
   return result;
} 

Eigen::Matrix3d Odometry::getInputJacobianArc(double fwdDisp, double strDisp, double theta, double thetaTrans){  
  Eigen::Matrix3d result;   

  double fullRadius = sin(thetaTrans) / thetaTrans; 
  double partialRadius = (1 - cos(thetaTrans)) / thetaTrans;  

  double fullRadPrime = (thetaTrans * cos(thetaTrans) - sin(thetaTrans))/pow(thetaTrans, 2); 
  double partRadPrime = (thetaTrans * sin(thetaTrans) - (1 - cos(thetaTrans)))/pow(thetaTrans,2);
  
  double relXPrime = fwdDisp * fullRadPrime + strDisp * partRadPrime; 
  double relYPrime = -fwdDisp * partRadPrime + strDisp * fullRadPrime;

  result << (fullRadius * cos(theta) - partialRadius * sin(theta)), partialRadius * cos(theta) + fullRadius * sin(theta), relXPrime * cos(theta) + relYPrime * sin(theta),
            (fullRadius * sin(theta) + partialRadius * cos(theta)), partialRadius * sin(theta) - fullRadius * cos(theta), relXPrime * sin(theta) - relYPrime * cos(theta),
            0, 0, 1;
            
  return result;
} 

Eigen::Matrix3d Odometry::calculateProcessNoise(const Eigen::Matrix3d& inpJacobian, const Eigen::Matrix3d& rawNoise){ 
  return inpJacobian * rawNoise * inpJacobian.transpose();
}

void Odometry::calculateMotion(double fwdDist, double strDist, double theta, double thetaTrans, double& xDisp, double &yDisp, Eigen::Matrix3d& stateJacobian, Eigen::Matrix3d& inpJacobian){ 
  bool isLinear = fabs(thetaTrans) < 0.001; 

  inpJacobian = isLinear ? getInputJacobianLinear(theta) : getInputJacobianArc(fwdDist, strDist, theta, thetaTrans); 
   
  double relXTrans;
  double relYTrans;

  if (isLinear){    
    relYTrans = fwdDist; 
    relXTrans = strDist; 

  } else { 
    double radiusFwd = fwdDist / thetaTrans; 
    double radiusStr = strDist / thetaTrans; 

    double fwdYDisp = radiusFwd * sin(thetaTrans);
    double fwdXDisp = -radiusFwd * (1 - cos(thetaTrans));  

    double strYDisp = radiusStr * (1 - cos(thetaTrans)); 
    double strXDisp = radiusStr * sin(thetaTrans);

    relXTrans = fwdXDisp + strXDisp; 
    relYTrans = fwdYDisp + strYDisp; 
  }  
  
  xDisp = cos(theta) * relYTrans + sin(theta) * relXTrans;
  yDisp = sin(theta) * relYTrans - cos(theta) * relXTrans;    

  stateJacobian = getStateJacobian(relXTrans, relYTrans, theta);
} 

void Odometry::predict(Eigen::Vector3d& prediction, Eigen::Matrix3d& stateCov){  
  double currentX = robotPose(0);
  double currentY = robotPose(1); 
  double theta = robotPose(2); //Radians

  double angleChange = getThetaTrans(); //Radians
  double fwdDist = getForwardTrans(); //MMs
  double strDist = getStrafeTrans(); //MMs   

  double newTheta = fmod(theta + angleChange, 2 * M_PI); 
  
  if (newTheta < 0){ 
    newTheta += (2 * M_PI);
  }
  
  double xDelta, yDelta;  
   
  Eigen::Matrix3d transitionJacobian; 
  Eigen::Matrix3d inputJacobian;

  calculateMotion(fwdDist, strDist, theta, angleChange, xDelta, yDelta, transitionJacobian, inputJacobian);

  prediction << currentX + xDelta, currentY + yDelta, newTheta; 
  
  Eigen::Matrix3d term1 =
    transitionJacobian * robotCovariance *
    transitionJacobian.transpose();

  Eigen::Matrix3d term2 = calculateProcessNoise(inputJacobian, deriveAdaptiveQU());
    
  stateCov = term1 + term2; 

  if (!distCapped){ 
   
  }
  
}

//============================================================================================ 


bool Odometry::getMeasurementPair(Eigen::Vector3d predictedState, vex::distance& sensor, const SensorOffset& offset, vector<double>& realDistances, vector<double>& predictedDistances, vector<array<double,3>>& cumulativeJacobian){  
   double sensorDistance = sensor.objectDistance(vex::distanceUnits::mm); 

   if (sensorDistance > 2000){ 
     return false;
   }

   const double EPSILON = 1e-6;
   double angleOffset = toRadians(offset.angleOffset);
    
   double theta = predictedState(2);
   double sensorTheta = theta + angleOffset; 

   double forwardOffset = offset.verticalOffset - Odometry::OFFSET_COR_Y; 
   double rightWardOffset = offset.horizontalOffset - Odometry::OFFSET_COR_X;

   double xSensor = predictedState(0) + forwardOffset * cos(theta) + rightWardOffset * sin(theta);
   double ySensor = predictedState(1) + forwardOffset * sin(theta) - rightWardOffset * cos(theta); 
    
   double wallVert = cos(sensorTheta) > 0 ? TILE_SIZE_MM * 6 : 0; 
   double wallHori = sin(sensorTheta) > 0 ? TILE_SIZE_MM * 6 : 0;  
   
   double distFromVert = INFINITY;
   double distFromHori = INFINITY;

   if (fabs(cos(sensorTheta)) > EPSILON){ 
     distFromVert = (wallVert - xSensor) / cos(sensorTheta);
   }
   
   if (fabs(sin(sensorTheta)) > EPSILON){ 
     distFromHori = (wallHori - ySensor) / sin(sensorTheta);
   } 

   bool validVert = isfinite(distFromVert) && distFromVert >= 0; 
   bool validHori = isfinite(distFromHori) && distFromHori >= 0;  

   bool hitsVertical = validVert && (!validHori || distFromVert < distFromHori);    
   
   //Telemetry::inst.placeValueAt<double>(hitsVertical ? 500 : -500, "graph_data", "candidate_diff");
   //Telemetry::inst.placeValueAt<double>(0, "graph_data", "candidate_diff"); 

   if (validVert && validHori){  
    double wallTolerance = fabs(distFromHori - distFromVert); 
    if (wallTolerance <= TILE_SIZE_MM){ 
      return false;
    }
   } else if (!(validVert || validHori)){ 
    return false;
   }

   array<double, 3> measurementFuncJacobian =  
   hitsVertical ?
   getVertWallJacobian(wallVert - xSensor, forwardOffset, rightWardOffset, theta, sensorTheta) : 
   getHoriWallJacobian(wallHori - ySensor, forwardOffset, rightWardOffset, theta, sensorTheta); 
   
   cumulativeJacobian.push_back(measurementFuncJacobian);   
   predictedDistances.push_back(hitsVertical ? distFromVert : distFromHori);  
   realDistances.push_back(sensorDistance);

   return true;
   
} 

array<double, 3> Odometry::getVertWallJacobian(double coordinateResidual, double offsetForward, double offsetSideways, double robotTheta, double sensorTheta){ 
  return { 
     -sec(sensorTheta),  
     0,
     (offsetForward * sin(robotTheta) - offsetSideways * cos(robotTheta))*sec(sensorTheta) + coordinateResidual * sec(sensorTheta) * tan(sensorTheta)
  };
}

array<double, 3> Odometry::getHoriWallJacobian(double coordinateResidual, double offsetForward, double offsetSideways, double robotTheta, double sensorTheta){ 
  return { 
     0,
     -csc(sensorTheta),
     -((offsetForward * cos(robotTheta) + offsetSideways * sin(robotTheta)) * csc(sensorTheta)) - coordinateResidual * csc(sensorTheta) * cot(sensorTheta)
  };
} 

Eigen::MatrixXd Odometry::getReducedMeasurementNoise(const ValidRead& sensorTrust){  
  Eigen::Matrix4d baseMeasurementNoise = getMeasurementNoise(); 
  vector<int> validIndices;
  validIndices.push_back(0);

  if (sensorTrust.back){
    validIndices.push_back(1); 
  }
  
  if (sensorTrust.left){
    validIndices.push_back(2); 
  }
  
  if (sensorTrust.right){
    validIndices.push_back(3); 
  }
   
  Eigen::MatrixXd reducedNoise(validIndices.size(), validIndices.size()); 

  for (int row = 0; row < validIndices.size(); row++){ 
    for (int col = 0; col < validIndices.size(); col++){ 
       reducedNoise(row, col) = baseMeasurementNoise(validIndices[row], validIndices[col]); 
    }
  } 
   
  return reducedNoise; 
}

void Odometry::measure(const Eigen::Vector3d& predictedState, const Eigen::Matrix3d& predStateCov, Eigen::VectorXd& residual, Eigen::MatrixXd& measureJacob, Eigen::MatrixXd& innovationMatrix, Eigen::MatrixXd& measurementNoise){
  ValidRead validSensors; 
   
  vector<double> realMeasurementValues;
  vector<array<double, 3>> measurementJacobian;   
  vector<double> predictedMeasurements; 
  
  measurementJacobian.push_back({0,0,1}); 
  predictedMeasurements.push_back(predictedState(2));  
  realMeasurementValues.push_back(getInertialHeading());

  validSensors.back = getMeasurementPair(predictedState, backDist, backDistOffset, realMeasurementValues, predictedMeasurements, measurementJacobian); 
  validSensors.left = getMeasurementPair(predictedState, leftDist, leftDistOffset, realMeasurementValues, predictedMeasurements, measurementJacobian);
  validSensors.right = getMeasurementPair(predictedState, rightDist, rightDistOffset, realMeasurementValues, predictedMeasurements, measurementJacobian);
  
  //Before Innovation filtering 

  Eigen::VectorXd predMeasurements = Eigen::Map<const Eigen::VectorXd>( 
    predictedMeasurements.data(), predictedMeasurements.size()
  );
  
  Eigen::VectorXd realMeasurements = Eigen::Map<const Eigen::VectorXd>( 
    realMeasurementValues.data(), realMeasurementValues.size()
  );
  
  Eigen::MatrixXd hJacobian(measurementJacobian.size(), 3); 
  for (int row = 0; row < measurementJacobian.size(); row ++){
    for (int col = 0; col < 3; col++){ 
      hJacobian(row, col) = measurementJacobian.at(row).at(col);
    } 
  } 

  measurementNoise = getReducedMeasurementNoise(validSensors);
  
  //=================Data Plastering======================= 
  
  residual = realMeasurements - predMeasurements;  
  residual(0) = remainder(residual(0), 2 * M_PI); 
  innovationMatrix = hJacobian * predStateCov * hJacobian.transpose() + measurementNoise;    

  cleanMeasurements(validSensors, predictedMeasurements, realMeasurementValues, measurementJacobian, residual, hJacobian, innovationMatrix, measurementNoise, predStateCov);

  measureJacob = hJacobian;
} 

void Odometry::invalidateNextMeasurement(ValidRead& sensorTrust, int ignore){ 
  if (sensorTrust.back && ignore == 0){ 
    sensorTrust.back = false; 
    return; 
  }   

  ignore -= 1;

  if (sensorTrust.left && ignore <= 0){ 
    sensorTrust.left = false;  
    return;
  } 

  if (sensorTrust.right){ 
    sensorTrust.right = false; 
  } 
} 

void Odometry::cleanMeasurements( 
  ValidRead sensorRead,  
  vector<double> predictedMeasurementsVector,  
  vector<double> measurementsVector,  
  vector<array<double, 3>> jacobianVector,  
  Eigen::VectorXd& residual, 
  Eigen::MatrixXd& measurementJacobian, 
  Eigen::MatrixXd& innovationMatrix, 
  Eigen::MatrixXd& measurementNoise, 
  const Eigen::Matrix3d& predStateCov
){

  vector<int> invalidIndices;
  double threshold = 1.5; 

  // Finding bad data sources
  
  for (int i = 1; i < residual.size(); i ++){   
     double ithVariance = innovationMatrix(i, i); 
     if (isfinite(ithVariance) && ithVariance > 0 && fabs(residual(i)) / sqrt(ithVariance) > threshold){ 
       invalidIndices.push_back(i);
       invalidateNextMeasurement(sensorRead, i - 1);
     }
  }

  if (invalidIndices.empty()){ 
    return;
  }
   
  //Cropping to valid data 

  for (int i = invalidIndices.size() - 1; i >= 0; i--){ 
     jacobianVector.erase(jacobianVector.begin() + invalidIndices.at(i)); 
     predictedMeasurementsVector.erase(predictedMeasurementsVector.begin() + invalidIndices.at(i));  
     measurementsVector.erase(measurementsVector.begin() + invalidIndices.at(i));
  }

  Eigen::VectorXd predMeasurements = Eigen::Map<const Eigen::VectorXd>( 
    predictedMeasurementsVector.data(), predictedMeasurementsVector.size()
  );   
  
  Eigen::VectorXd realMeasurements = Eigen::Map<const Eigen::VectorXd>( 
    measurementsVector.data(), measurementsVector.size()
  );
  
  Eigen::MatrixXd measurementJacob(jacobianVector.size(), 3);  

  for (int row = 0; row < jacobianVector.size(); row ++){
    for (int col = 0; col < 3; col++){ 
      measurementJacob(row, col) = jacobianVector.at(row).at(col);
    } 
  }

  measurementNoise = getReducedMeasurementNoise(sensorRead);    
   
  /*
  Brain.Screen.clearScreen();
  Brain.Screen.print("Noise size: %d", measurementNoise.rows());  
  Brain.Screen.newLine();
  Brain.Screen.print("Measurements size %d", realMeasurements.size());  
  Brain.Screen.newLine();
  Brain.Screen.print("Predicted Measurements size %d", predMeasurements.size());   
  Brain.Screen.setCursor(0,0);
  */ 

  residual = realMeasurements - predMeasurements;   
  innovationMatrix = measurementJacob * predStateCov * measurementJacob.transpose() + measurementNoise; 
  measurementJacobian = measurementJacob;  
 
}

//=========================================================================================== 

Eigen::MatrixXd Odometry::calculateKalmanGain(const Eigen::Matrix3d& predStateCov, const Eigen::MatrixXd& hJacobian, const Eigen::MatrixXd& innovationMatrix){ 
  Eigen::MatrixXd PHt = predStateCov * hJacobian.transpose();
  return innovationMatrix.ldlt().solve(PHt.transpose()).transpose();
}

 bool Odometry::isCorrectionValid(const Eigen::VectorXd& predictedState, const Eigen::VectorXd& stateCorrection){
  double alpha = 2.5;
  double baseline = 100;
  
  double predictedTransformation = hypot(predictedState(0) - robotPose(0), predictedState(1) - robotPose(1));//(predictedState - robotPose).head<2>().norm(); 
  double finalTransformation = hypot(stateCorrection(0), stateCorrection(1));//stateCorrection.head<2>().norm();   

  double threshold = baseline + alpha * predictedTransformation; 
   
  return finalTransformation < threshold;
}

void Odometry::correctState(const Eigen::VectorXd& predictedState, const Eigen::VectorXd& residual, const Eigen::MatrixXd& kalmanGain, const Eigen::Matrix3d predStateCov, const Eigen::MatrixXd& measureJacob, const Eigen::MatrixXd& measurementNoise){   
  Eigen::VectorXd stateCorrection = kalmanGain * residual;   

  bool validMeasurement = isCorrectionValid(predictedState, stateCorrection);
  
  if (validMeasurement){
    robotPose = predictedState + stateCorrection;      
    Eigen::Matrix3d correction = Eigen::Matrix3d::Identity() - kalmanGain * measureJacob;
    robotCovariance = (correction * predStateCov * correction.transpose()) + (kalmanGain * measurementNoise * kalmanGain.transpose());  
  } else {  
    robotPose = predictedState; 
    robotCovariance = predStateCov;
  }
  
  robotPose(2) = std::fmod(robotPose(2), 2.0 * M_PI);
  if (robotPose(2) < 0) {
    robotPose(2) += 2.0 * M_PI;
  } 

} 

void Odometry::updateEKF(){  

  Eigen::Vector3d predictedState; 
  Eigen::Matrix3d propagatedCov;  

  predict(predictedState, propagatedCov);  

  Eigen::VectorXd residual; 
  Eigen::MatrixXd measurementJacobian;
  Eigen::MatrixXd innovationMatrix;
  Eigen::MatrixXd measurementNoise;   

  measure(predictedState, propagatedCov, residual, measurementJacobian, innovationMatrix, measurementNoise); 

  Eigen::MatrixXd kalmanGain = calculateKalmanGain(propagatedCov, measurementJacobian, innovationMatrix); 
  
  correctState(predictedState, residual, kalmanGain, propagatedCov, measurementJacobian, measurementNoise); 
  

}
