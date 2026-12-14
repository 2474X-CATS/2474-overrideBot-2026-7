#ifndef __AUTOS_H__
#define __AUTOS_H__

#include "commands.h" 

#include <vector>  
#include <string> 
#include <array>

using std::vector;  
using std::string;  
using std::array;


typedef struct { 
  string name; 
  string description; 
  int index; 
  bool hasLeftSide; 
  bool hasRightSide; 
} AutonOption; 


typedef struct
{
  string name;
  string desc;
  array<vector<CommandInterface*>, 2> autos;
} Routine;  


AutonOption convertRoutineToOption(Routine routine, int index);  
vector<AutonOption> getOptionVector(vector<Routine> routines);
vector<Routine> generateRoutinePool(); 
 
//------------------------------------------------------------------------------- 

vector<CommandInterface*> three_pin_alliance_left();  

vector<CommandInterface*> three_pin_alliance_right();  
 
//-------------------------------------------------------------------------------  

vector<CommandInterface*> four_pin_alliance_left(); 

vector<CommandInterface*> four_pin_alliance_right();  

//-------------------------------------------------------------------------------  

vector<CommandInterface*> alliance_split_right(); 

vector<CommandInterface*> alliance_split_left();  

//-------------------------------------------------------------------------------  

vector<CommandInterface*> elim_wall_run_left();  

vector<CommandInterface*> elim_wall_run_right();   

//-------------------------------------------------------------------------------  

vector<CommandInterface*> toggle_left(); 

vector<CommandInterface*> toggle_right();   

//------------------------------------------------------------------------------

vector<CommandInterface*> vex_auto_skills(); 

//-------------------------------------------------------------------------------

/* 
RECF AUTOS
*/ 

vector<CommandInterface*> fill_er_up_right(); 

vector<CommandInterface*> fill_er_up_left(); 

vector<CommandInterface*> recf_auto_skills();  


#endif