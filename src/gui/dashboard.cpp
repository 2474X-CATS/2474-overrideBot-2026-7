#include "dashboard.h"  
#include "../architecture/robotConfig.h" 
#include "../architecture/telemetry.h" 
#include "../streams/odometry.h" 
#include <sstream> 

void Dashboard::draw(){
   drawRectangle(x,y,width,height, vex::color::black); 
   drawField();
   drawTelemetry(); 
}

void Dashboard::update(){
   
}

void Dashboard::mousePressed(int mx, int my){  
  if (my >= height*0.85 && my <= height * 0.95 && mx >= (x + width * 0.5) && mx <= (x + width * 0.5) + width * 0.49){ 
      RobotState::manuallyModifyState("field_type_is_vex", !RobotState::getStateOf("field_type_is_vex"));
  }
}

void Dashboard::mouseReleased(){  
  
}
 
void Dashboard::drawField(){  
  Brain.Screen.setPenWidth(0);
  for (int i = 0; i < 6; i ++){ 
    for (int j = 0; j < 6; j++){  
      uint32_t col; 
      if ((i + j) % 2 == 0){ 
         col = globalColor.rgb(100,100,100);
      } else { 
         col = globalColor.rgb(150,150,150);
      }  
      drawRectangle(normalizeCoord(TILE_SIZE_MM * i), normalizeCoord(TILE_SIZE_MM * j), normalizeMag(TILE_SIZE_MM), normalizeMag(TILE_SIZE_MM), col); 
    }
  }   
  if (RobotState::getStateOf("field_type_is_vex")){
    drawVex();
  } else {
    drawRecf();
  } 
  drawBot();
}

void Dashboard::drawTelemetry(){     
  int leftX = x + width * 0.5; 
  int topY = height * 0.03;
  drawRectangle(leftX, topY - 15, width * 0.49, height / 5, globalColor.rgb(0, 0, 0));  
  drawRectangle(leftX, topY + height * 1.0/5, width * 0.49, height / 5, globalColor.rgb(34, 34, 65)); 
  drawRectangle(leftX, topY + height * 2.0/5, width * 0.49, height / 5, globalColor.rgb(34, 34, 65));  
  drawRectangle(leftX, topY + height * 3.0/5, width * 0.49, height / 5, globalColor.rgb(34, 34, 65)); 
  
  char xStr[40];
  char yStr[40];
  char hStr[40];

  char head[20] = "Odometry Data"; 

  sprintf(xStr, "X Position (mm): %.2f", Telemetry::inst.getValueAt<double>("odometry", "x_position_mm"));  
  sprintf(yStr, "Y Position (mm): %.2f", Telemetry::inst.getValueAt<double>("odometry", "y_position_mm")); 
  sprintf(hStr, "Heading (deg): %.2f", Telemetry::inst.getValueAt<double>("odometry", "heading_deg")); 

  renderText(xStr, leftX + 15, topY + height * 1.0/5 + 30, globalColor.white, globalColor.rgb(34, 34, 65), vex::fontType::mono15); 
  renderText(yStr, leftX + 15, topY + height * 2.0/5 + 30, globalColor.white, globalColor.rgb(34, 34, 65), vex::fontType::mono15); 
  renderText(hStr, leftX + 15, topY + height * 3.0/5 + 30, globalColor.white, globalColor.rgb(34, 34, 65), vex::fontType::mono15);   
  renderText(head, leftX + 15, topY + 32, globalColor.white, globalColor.rgb(0, 0, 0), vex::fontType::mono30);  
  
  drawRectangle(leftX, height * 0.85, width * 0.49, height * 0.1, globalColor.rgb(100,100,100)); 
  renderText("--Switch field type--", leftX + 30, height * 0.85 + 15, globalColor.black, globalColor.rgb(100,100,100), vex::fontType::mono15); 
}  

void Dashboard::drawBot(){  

  int l = normalizeMag(ROBOT_WIDTH_MM/2);
  int w = normalizeMag(ROBOT_LENGTH_MM/2);

  int currentX = normalizeCoord(Telemetry::inst.getValueAt<double>("odometry", "x_position_mm")); 
  int currentY = normalizeCoord(TILE_SIZE_MM * 6 - Telemetry::inst.getValueAt<double>("odometry", "y_position_mm"));   

  double heading = toRadians(Telemetry::inst.getValueAt<double>("odometry", "heading_deg"));  
  
  Brain.Screen.setPenWidth(1.25); 
  
  drawEllipse(currentX, currentY, 2, globalColor.black); 
   
  drawLine(
    currentX + (cos(heading) * w + sin(heading) * l),  
    currentY + (sin(heading) * w + cos(heading) * l),
    currentX + (cos(heading) * w + sin(heading) * l),  
    currentY - (sin(heading) * w + cos(heading) * l),  
    globalColor.black);

  drawLine(
    currentX + (cos(heading) * w + sin(heading) * l),  
    currentY + (sin(heading) * w + cos(heading) * l),
    currentX - (cos(heading) * w + sin(heading) * l),  
    currentY + (sin(heading) * w + cos(heading) * l),  
    globalColor.black);
  
  drawLine(
    currentX - (cos(heading) * w + sin(heading) * l),  
    currentY - (sin(heading) * w + cos(heading) * l),
    currentX + (cos(heading) * w + sin(heading) * l),  
    currentY - (sin(heading) * w + cos(heading) * l),  
    globalColor.black); 
  
  drawLine(
    currentX - (cos(heading) * w + sin(heading) * l),  
    currentY - (sin(heading) * w + cos(heading) * l),
    currentX - (cos(heading) * w + sin(heading) * l),  
    currentY + (sin(heading) * w + cos(heading) * l),  
    globalColor.black); 

}

void Dashboard::drawVex(){ 
  for (int i = 0; i < 8; i ++){ 
     Location* currentLoc = Odometry::getLocation(i);  
     char goalOwner = currentLoc->getName()[0]; 
     char goalType = currentLoc->getName()[8]; 
     uint32_t col;
     if (goalType == 'a'){
        if (goalOwner == 'a'){ 
           col = globalColor.red;
        } else { 
           col = globalColor.blue; 
        }
     } else { 
        col = globalColor.black;
     }
     drawEllipse(normalizeCoord(currentLoc->getX()), normalizeCoord(TILE_SIZE_MM * 6 - currentLoc->getY()), normalizeMag(currentLoc->getRadius()), col); 
  }
  drawEllipse(normalizeMag(TILE_SIZE_MM * 3) + (height*0.05), normalizeMag(TILE_SIZE_MM * 3) + (height*0.05), normalizeMag(3*25.4), globalColor.black); //central 
  
  drawRectangle(normalizeCoord(0), normalizeCoord(0), normalizeMag(TILE_SIZE_MM*0.4), normalizeMag(TILE_SIZE_MM), globalColor.rgb(255, 0, 0)); 
  drawRectangle(normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 5), normalizeMag(TILE_SIZE_MM*0.4), normalizeMag(TILE_SIZE_MM), globalColor.rgb(255, 0, 0));   
  
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 5.6), normalizeCoord(0), normalizeMag(TILE_SIZE_MM*0.4), normalizeMag(TILE_SIZE_MM), globalColor.rgb(0, 0, 255)); 
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 5.6), normalizeCoord(TILE_SIZE_MM * 5), normalizeMag(TILE_SIZE_MM*0.4), normalizeMag(TILE_SIZE_MM), globalColor.rgb(0, 0, 255));  
  
  Brain.Screen.setPenWidth(2); //Tape

  drawLine(normalizeCoord(TILE_SIZE_MM * 3), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM *3), globalColor.white); 
  drawLine(normalizeCoord(TILE_SIZE_MM * 3), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM *3), globalColor.white); 
  drawLine(normalizeCoord(TILE_SIZE_MM * 3), normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM *3), globalColor.white); 
  drawLine(normalizeCoord(TILE_SIZE_MM * 3), normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM *3), globalColor.white);
  
  drawLine(normalizeCoord(0), normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 2.5), normalizeCoord(TILE_SIZE_MM * 2.5), globalColor.white);  
  drawLine(normalizeCoord(TILE_SIZE_MM * 3.5), normalizeMag(TILE_SIZE_MM * 3.9), normalizeCoord(TILE_SIZE_MM * 6), normalizeCoord(TILE_SIZE_MM * 6), globalColor.white); 
  
  drawLine(normalizeCoord(TILE_SIZE_MM * 6), normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 3.5), normalizeCoord(TILE_SIZE_MM * 2.5), globalColor.white);  
  drawLine(normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 6), normalizeCoord(TILE_SIZE_MM * 2.5), normalizeCoord(TILE_SIZE_MM * 3.5), globalColor.white);   

  Brain.Screen.setPenWidth(1);  

  drawRectangle(normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeCoord(0), normalizeMag(TILE_SIZE_MM), normalizeMag(4*25.4), globalColor.yellow); 
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeCoord(TILE_SIZE_MM * 6 - 4*25.4), normalizeMag(TILE_SIZE_MM), normalizeMag(4*25.4), globalColor.yellow); 
  
  drawRectangle(normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeMag(4*25.4), normalizeMag(TILE_SIZE_MM),  globalColor.yellow); 
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 6 - 4*25.4), normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeMag(4*25.4), normalizeMag(TILE_SIZE_MM),  globalColor.yellow); 
}

void Dashboard::drawRecf(){  
  Brain.Screen.setPenWidth(2); 

  drawLine(normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 6), normalizeCoord(TILE_SIZE_MM * 2), globalColor.white); 
  drawLine(normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM * 6), normalizeCoord(TILE_SIZE_MM * 4), globalColor.white); 
  drawLine(normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 4), globalColor.white);  
  drawLine(normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM * 4), globalColor.white);  
  
  Brain.Screen.setPenWidth(0); 

  drawEllipse(normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM * 5), normalizeMag(3*25.4), globalColor.red); 
  drawEllipse(normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM * 5), normalizeMag(3*25.4), globalColor.red); 
  
  drawEllipse(normalizeCoord(TILE_SIZE_MM * 2), normalizeCoord(TILE_SIZE_MM), normalizeMag(3*25.4), globalColor.blue); 
  drawEllipse(normalizeCoord(TILE_SIZE_MM * 4), normalizeCoord(TILE_SIZE_MM), normalizeMag(3*25.4), globalColor.blue);
  
  drawEllipse(normalizeCoord(TILE_SIZE_MM), normalizeCoord(TILE_SIZE_MM * 3), normalizeMag(3 * 25.4), globalColor.black);  
  drawEllipse(normalizeCoord(TILE_SIZE_MM * 3), normalizeCoord(TILE_SIZE_MM * 3), normalizeMag(3 * 25.4), globalColor.black);  
  drawEllipse(normalizeCoord(TILE_SIZE_MM * 3), normalizeCoord(TILE_SIZE_MM * 3), normalizeMag(1.5 * 25.4), globalColor.yellow);  
  drawEllipse(normalizeCoord(TILE_SIZE_MM * 5), normalizeCoord(TILE_SIZE_MM * 3), normalizeMag(3 * 25.4), globalColor.black); 
  
  Brain.Screen.setPenWidth(1);  

  drawRectangle(normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeCoord(0), normalizeMag(TILE_SIZE_MM), normalizeMag(4*25.4), globalColor.yellow); 
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeCoord(TILE_SIZE_MM * 6 - 4*25.4), normalizeMag(TILE_SIZE_MM), normalizeMag(4*25.4), globalColor.yellow); 
  
  drawRectangle(normalizeCoord(0), normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeMag(4*25.4), normalizeMag(TILE_SIZE_MM),  globalColor.yellow); 
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 6 - 4*25.4), normalizeCoord(TILE_SIZE_MM * 3 - TILE_SIZE_MM * 0.5), normalizeMag(4*25.4), normalizeMag(TILE_SIZE_MM),  globalColor.yellow); 
  
  Brain.Screen.setPenWidth(0); 

  drawRectangle(normalizeCoord(TILE_SIZE_MM * 0.35), normalizeCoord(TILE_SIZE_MM * 5.75), normalizeMag(TILE_SIZE_MM * 0.25), normalizeMag(TILE_SIZE_MM * 0.25), globalColor.blue); 
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 5.35), normalizeCoord(TILE_SIZE_MM * 5.75), normalizeMag(TILE_SIZE_MM * 0.25), normalizeMag(TILE_SIZE_MM * 0.25), globalColor.blue);  

  drawRectangle(normalizeCoord(TILE_SIZE_MM * 0.35), normalizeCoord(0), normalizeMag(TILE_SIZE_MM * 0.25), normalizeMag(TILE_SIZE_MM * 0.25), globalColor.red); 
  drawRectangle(normalizeCoord(TILE_SIZE_MM * 5.35), normalizeCoord(0), normalizeMag(TILE_SIZE_MM * 0.25), normalizeMag(TILE_SIZE_MM * 0.25), globalColor.red); 
}

int Dashboard::normalizeMag(double rawVal){
  return static_cast<int>(rawVal / (TILE_SIZE_MM * 6) * (height * 0.9));
} 

int Dashboard::normalizeCoord(double rawCoord){ 
  return (height * 0.05) + normalizeMag(rawCoord);
}

