#ifndef __BLOCKER_H__ 
#define __BLOCKER_H__ 

#include "../architecture/subsystem.h" 

#include "vex.h" 


class Blocker : public Subsystem {  
    
    private: 

       vex::pneumatics piston;

    public:
       using Subsystem::get; 
       
       Blocker();
       
       void init() override; 
       void periodic() override; 
       void updateTelemetry() override; 
       void stop() override;
       
    protected:
       using Subsystem::set;
};  

#endif