#ifndef __ODOM_H__ 
#define __ODOM_H__ 

#include "../architecture/dataStream.h"  
#include "../utilities/location.h"   

#define EIGEN_MAX_CPP_VER 11 

#undef __ARM_NEON__
#undef __ARM_NEON

#include <Eigen/Dense>


typedef enum { 
  ALL_NAT_NEU = 0, 
  ALL_NAT_ALL, 
  ALL_FOR_ALL, 
  ALL_FOR_NEU, 
  OPP_NAT_NEU, 
  OPP_NAT_ALL, 
  OPP_FOR_ALL, 
  OPP_FOR_NEU, 
  CENTRAL_GOAL, 
  ML_BL, 
  ML_BR, 
  ML_TL, 
  ML_TR
} Setpoint; 

typedef enum { 
  RIGHT,
  LEFT,
  FRONT, 
  BACK,
} ResetFace;

class Odometry : public DataStream {  

    public: 
       
       static Location* getLocation(int index);  

       Odometry();
       Odometry(bool usingTendy);

       void refreshData() override; // Calls every telemetry frame
       void init() override; // Sets up sensors for data-collection 

    private:
       
       static const double INERTIAL_WHEEL_RADIUS;
       static const double GOAL_WIDTH;
       static const double GOAL_CLEARANCE_MM; 
       static const double TRACK_WIDTH_MM;
       static const double INERTIAL_ANGLE_CONSTANT;  

       //===============----STATES----=================== 

       double xCenterOfRot;
       double yCenterOfRot;  
       double heading; 

       double lastFwdPos = 0;
       double lastStrafePos = 0;  

       //----------------------------------------------- 

       Eigen::Vector3d robotPose; 
       Eigen::Matrix3d robotUncertainty; 
       Eigen::Matrix3d defaultProcessNoise; 

       //-------------------------------- 

       void initializeState(); //Set initial pose and sets the initial state covariance 
       void initializeProcessNoise();   

       //=============----PREDICTION----==================
        
       Eigen::Matrix3d deriveAdaptiveQU(); 

       Eigen::Matrix3d getStateJacobian(double relXDelta, double relYDelta, double prevTheta);
       
       Eigen::Matrix3d getInputJacobianLinear(double theta); 
       Eigen::Matrix3d getInputJacobianArc(double fwdDisp, double strDisp, double theta, double thetaTrans);

       Eigen::Matrix3d getProcessNoise(Eigen::Matrix3d inpJacobian, Eigen::Matrix3d rawProcessNoise); 

       getPredictedState(Eigen::Vector3d& prediction, Eigen::Matrix3d stateCov);  
       
       //===========================================================================

       bool initialized = false; 
       bool distCapped = false; 
  
       double INITIAL_ROTATION;

       static const double OFFSET_COR_X; 
       static const double OFFSET_COR_Y; 

       static Location* locations[];

       double getApplicableWallHeading(double currentHeading); 
      
       //-------------------------------------------------------  

       double getInertialHeading();
      
       double getStrafeTrans(); //Side to side Displacement (make up for drift)

       double getForwardTrans(); //Forward Displacement

       double getTheta(); //The angular displacement from last frame 

       double getProcessedHeading(); 
       
       //-------------------------------------------------------- 

       void generateReckoningTranslations(double& xTrans, double& yTrans, double delta); 

       //-------------------------------------------------------- 
       void deriveSimpleTranslations(double& xTrans, double &yTrans, double forwardDist, double strafeDist, double heading); 
        
       void deriveArcTranslations(double& xTrans, double& yTrans, double forwardDist, double strafeDist, double thetaTrans, double heading); 
      
       //-------------------------------------------------------
       void findTranslations(double& xCoords, double& yCoords, int& xCount, int& yCount, vex::distance& sensor, double angleOffset, double xOffset, double yOffset);  
       
       void laserCalibrate(double& resX, double& resY); 

       void snapHeading();

       
       vex::inertial gyro; 
       vex::rotation linRot;   
       vex::rotation angRot; 
      
       vex::distance frontDist; 
       vex::distance leftDist; 
       vex::distance rightDist;  
       vex::distance backDist; 

       double lastTimestamp = 0; 
       
}; 



#endif