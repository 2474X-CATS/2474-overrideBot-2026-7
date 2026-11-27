#include "slewlimit.h" 
#include "../architecture/robotConfig.h" 

void SRLimiter::limit(double& output){  
    double delta = Brain.Timer.time() - lastTimestamp; //Millis 

    double maxVal = previousOutput + (maxJ * (delta/1000.0)); 
    double minVal = previousOutput - (maxJ * (delta/1000.0));
    
    output = maxVal < output ? maxVal : (minVal > output ? minVal : output); 
    
    previousOutput = output;
    lastTimestamp = Brain.Timer.time();
} 

void SRLimiter::setPreviousOutput(double output){ 
     previousOutput = output;
} 

void SRLimiter::setTimestamp(double timestamp){ 
     lastTimestamp = timestamp;
}