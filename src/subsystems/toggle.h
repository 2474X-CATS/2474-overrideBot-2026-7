#ifndef __TOGGLE_H__ 
#define __TOGGLE_H__ 

#include "../architecture/dataStream.h"

class Toggle : public DataStream { 

    private:

      vex::optical colorSensor; 

    public:

      Toggle();
      
      void init() override; 
      void refreshData() override; 
      
}; 



#endif