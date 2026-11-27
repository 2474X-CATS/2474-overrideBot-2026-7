#include "robot.h"

#include "command.h"
#include "subsystem.h"
#include "dataStream.h"

using namespace vex;

Robot::Robot() {

};

void Robot::initialize()
{
  RobotState::initializeState();
  Subsystem::initSystems();
  DataStream::initializeAll(); 
};

void Robot::driverControl(bool odometryEnabled)
{   
  RobotState::setMode(ControlType::DRIVER);
  RobotState::manuallyModifyState("in_autonomous", false); //Turn back to false later
  RobotState::manuallyModifyState("inverted", false);
  while (true)
  {
    Subsystem::updateSystems();
    wait(20, vex::msec);
  }
};

void Robot::runTelemetryThread()
{
  while (true)
  {
    RobotState::updateState(); 
    DataStream::refreshAll();
    Subsystem::refreshTelemetry();
    RobotState::vibrate();
    wait(20, vex::msec);
  }
};

void Robot::stopEverything()
{
  RobotState::setMode(ControlType::STOPPED);
  Subsystem::stopAll();
}

void Robot::setAutonomousCommand(std::vector<CommandInterface *> comm)
{
  autonomousCommand = comm;
};

void Robot::autonControl()
{ 
  RobotState::setMode(ControlType::MANUAL);
  RobotState::manuallyModifyState("in_autonomous", true);
  vex::wait(20, msec);
  for (CommandInterface *command : Robot::autonomousCommand)
  {
    command->run();
  }
};

void Robot::configurateAutonomous()
{

  vector<Routine> routines = generateRoutinePool();

  ColorPicker colorChooser = ColorPicker(135 + 115, 200);
  SidePicker sidePicker = SidePicker(235 + 115, 200);
  RoutineCatalog catalog = RoutineCatalog(10, 10, getOptionVector(routines));

  AutonDisplay(250, 80, &catalog, &sidePicker);
  ExitBlock(250, 10);

  Sprite::frameLoop();
  
  setAutonomousCommand(routines.at(catalog.getCurrentAuto().index).autos.at(sidePicker.getIsLeft()));
  RobotState::manuallyModifyState("is_team_color_blue", colorChooser.getIsBlue());  
  RobotState::manuallyModifyState("starting_left", sidePicker.getIsLeft()); 


}
