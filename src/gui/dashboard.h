#ifndef __DASH_H__ 
#define __DASH_H__ 

#include "graphics.h" 

class Dashboard : public Sprite {  
   
   public:
  
     Dashboard(): 
       Sprite(0, 0, 480, 240) 
       {};
    
     void draw() override; 
     void update() override; 
     void mousePressed(int mx, int my) override; 
     void mouseReleased() override; 
    
   private:

     void drawField(); 
     void drawTelemetry();   

     void drawVex(); 
     void drawRecf();  

     void drawBot(); 

     int normalizeMag(double rawVal);  
     int normalizeCoord(double rawCoord);

}; 


#endif 