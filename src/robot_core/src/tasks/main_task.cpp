#include "robot_core/utils/core.hpp"

void Core::main_task(){
    position_driver( 50,  0, 0 );
    position_driver( 50, 50, 0 );
    oms_reset( -1 );
    oms_driver( 30 );
}