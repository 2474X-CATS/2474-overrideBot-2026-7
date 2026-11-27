#ifndef __TOGGLE_H__ 
#define __TOGGLE_H__ 

#include "../architecture/dataStream.h"

class Toggle : public DataStream { 

    private:

      //vex::motor toggle;
      vex::optical colorSensor; 

    public:

      //static Toggle& getObject(); 

      Toggle();
      
      void init() override; 
      void refreshData() override; 
      
}; 



#endif