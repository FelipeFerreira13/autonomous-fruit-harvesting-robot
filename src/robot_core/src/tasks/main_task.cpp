#include "robot_core/utils/core.hpp"

void Core::main_task(){

    delay(2000);

    // set_servo( "arm", 300 );
    set_servo( "base", 150 );

    oms_reset( 1 );
    oms_driver( 30 );

    set_position( 0.5, 0.5, 0 );

    // linear_align( 0.30, "left" );
    // linear_align( 0.30, "back" );

    // SB();
    // SBL();

    // set_position( 1, 0, 90 );
    // position_driver( 1.5, 0.5, 90 );

    navigate_to_pose( 1.5, 0.5, 90 );

}