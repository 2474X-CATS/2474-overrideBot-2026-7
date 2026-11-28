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

vector<CommandInterface*> two_pin_alliance_left();  

vector<CommandInterface*> two_pin_alliance_right(); 

vector<CommandInterface*> alliance_split_right(); 

vector<CommandInterface*> elim_wall_run_right();  

vector<CommandInterface*> alliance_split_left(); 

vector<CommandInterface*> elim_wall_run_left(); 

vector<CommandInterface*> toggle_left(); 

vector<CommandInterface*> toggle_right(); 

vector<CommandInterface*> auto_skills(); 

//-------------------------------------------------------------------------------

#endif