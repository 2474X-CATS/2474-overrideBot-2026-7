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

typedef struct { 
  bool right = true; 
  bool left = true; 
  bool back = true;
} ValidRead; 

typedef struct { 
  double horizontalOffset; 
  double verticalOffset;  
  double angleOffset; 
} SensorOffset;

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
       
       //================================================ 

       SensorOffset rightDistOffset; 
       SensorOffset leftDistOffset; 
       SensorOffset backDistOffset;

       //===============----STATES----=================== 

       double xCenterOfRot;
       double yCenterOfRot;  

       double lastFwdPos = 0;
       double lastStrafePos = 0;   
       double lastHeading = 0; 


       //---VV---COMMENT OUT IF NO TIME (Remember to change findTranslations)---------

       Eigen::Vector3d robotPose; 
       Eigen::Matrix3d robotCovariance; 
       Eigen::Matrix3d defaultProcessNoise;  

       //-------------------------------- 

       void initializeState(); //Set initial pose and sets the initial state covariance 
       void initializeProcessNoise();   
       void initializeOffsets(); 

       Eigen::Matrix4d getMeasurementNoise();
    
       //=============----PREDICTION----==================
        
       Eigen::Matrix3d deriveAdaptiveQU(); 

       Eigen::Matrix3d getStateJacobian(double relXDelta, double relYDelta, double prevTheta);
       
       void calculateMotion(double fwdDist, double strDist, double theta, double thetaTrans, double& xDisp, double& yDisp, Eigen::Matrix3d& stateJacobian, Eigen::Matrix3d& inpJacobian);

       Eigen::Matrix3d getInputJacobianLinear(double theta); 
       Eigen::Matrix3d getInputJacobianArc(double fwdDisp, double strDisp, double theta, double thetaTrans);
       Eigen::Matrix3d calculateProcessNoise(const Eigen::Matrix3d& inpJacobian, const Eigen::Matrix3d& rawNoise); 
       
       void predict(Eigen::Vector3d& prediction, Eigen::Matrix3d& stateCov);  
       
       //=============----MEASUREMENT---==================  
       
       //vector<double> getMeasurements(ValidRead& sensorTrust); 

       bool getMeasurementPair(Eigen::Vector3d predictedState, vex::distance& sensor, const SensorOffset& offset, vector<double>& realDistances, vector<double>& predictedDistances, vector<array<double,3>>& cumulativeJacobian);   

       array<double, 3> getVertWallJacobian(double coordinateResidual, double offsetForward, double offsetSideways, double robotTheta, double sensorTheta); 
       array<double, 3> getHoriWallJacobian(double coordinateResidual, double offsetForward, double offsetSideways, double robotTheta, double sensorTheta);
       
       Eigen::MatrixXd getReducedMeasurementNoise(const ValidRead& sensorTrust);

       void measure(const Eigen::Vector3d& predictedState, const Eigen::Matrix3d& predStateCov, Eigen::VectorXd& residual, Eigen::MatrixXd& measureJacob, Eigen::MatrixXd& innovationMatrix, Eigen::MatrixXd& measurementNoise);  
       
       void invalidateNextMeasurement(ValidRead& sensorTrust, int ignore); 

       void cleanMeasurements(ValidRead sensorRead, vector<double> predictedMeasurementsVector, vector<double> measurementsVector, vector<array<double, 3>> jacobianVector, Eigen::VectorXd& residual, Eigen::MatrixXd& measurementJacobian, Eigen::MatrixXd& innovationMatrix, Eigen::MatrixXd& measurementNoise, const Eigen::Matrix3d& predStateCov);  
       
       //==================CORRECTION======================== 

       Eigen::MatrixXd calculateKalmanGain(const Eigen::Matrix3d& predStateCov, const Eigen::MatrixXd& hJacobian, const Eigen::MatrixXd& innovationMatrix);
        
       bool isCorrectionValid(const Eigen::VectorXd& predictedState, const Eigen::VectorXd& stateCorrection); 

       void correctState(const Eigen::VectorXd& predictedState, const Eigen::VectorXd& residual, const Eigen::MatrixXd& kalmanGain, const Eigen::Matrix3d predStateCov, const Eigen::MatrixXd& measureJacob, const Eigen::MatrixXd& measurementNoise);
       
       void updateEKF(); 

       //==================================================== 
      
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
    
       double getThetaTrans(); //The angular displacement from last frame 

       double getProcessedHeading(); 
       
       //-------------------------------------------------------- 

       void generateReckoningTranslations(double& xTrans, double& yTrans, double delta); 

       //-------------------------------------------------------- 
       void deriveSimpleTranslations(double& xTrans, double &yTrans, double forwardDist, double strafeDist, double heading); 
        
       void deriveArcTranslations(double& xTrans, double& yTrans, double forwardDist, double strafeDist, double thetaTrans, double heading); 
      
       //------------------------------------------------------- 

       void findTranslations(double& xCoords, double& yCoords, double& xCovs, double& yCovs, int& xCount, int& yCount, vex::distance& sensor, double angleOffset, double xOffset, double yOffset);  
       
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