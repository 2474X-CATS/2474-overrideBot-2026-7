#ifndef __TOGGLE_H__ 
#define __TOGGLE_H__ 

#include "../architecture/subsystem.h"

class Toggle : public Subsystem { 

    private:

      vex::optical colorSensor;    
      vex::pneumatics frontToggle;

      vex::color desiredColor; 
      vex::color unwantedColor; 
      const vex::color neutral = vex::color::yellow;  

      void initializeGrid();  
   
      int getColorCode(vex::color color);  
      int findFastCode(); 

      bool initialized = false;
      
      int leftFast; 
      int rightFast;

    public:
      
      Toggle();
      
      void init() override; 
      void periodic() override;  
      void updateTelemetry() override;
      void stop() override;
}; 



#endif