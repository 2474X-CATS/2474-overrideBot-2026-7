#ifndef __TOGGLE_H__ 
#define __TOGGLE_H__ 

#include "../architecture/dataStream.h"

class Toggle : public DataStream { 

    private:

      vex::optical colorSensor;   

      vex::color desiredColor; 
      vex::color unwantedColor; 
      
      const vex::color neutral = vex::color::yellow; 

      void initializeGrid();  
      int findQuadrant(); 

      bool initialized = false;
      
      int speedyGrid[]; 

    public:
      
      Toggle();
      
      void init() override; 
      void refreshData() override; 
      
}; 



#endif