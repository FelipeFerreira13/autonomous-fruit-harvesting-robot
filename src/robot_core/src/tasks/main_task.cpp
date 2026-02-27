#include "robot_core/utils/core.hpp"

void Core::main_task(){
    // position_driver( 50,  0, 0 );
    // position_driver( 50, 50, 0 );
    // oms_reset( -1 );
    // oms_driver( 30 );

    get_sensor("sharp_right");

    // start_button();
    linear_align( 0.15, "front" );
    // set_position( 100, 0, 90 );

}