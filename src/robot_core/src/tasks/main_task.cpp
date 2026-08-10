#include "robot_core/utils/core.hpp"

void Core::main_task(){

    delay(2000);

    move_arm_to_pose(-0.056443, -0.169606, 0.447438, -2.471858, -0.031533, 3.113788);

    // set_servo( "arm", 300 );
    set_servo( "base", 150 );

    oms_reset( 1 );
    oms_driver( 30 );

    // set_position( 0.5, 0.5, 0 );

    // linear_align( 0.30, "left" );
    // linear_align( 0.30, "back" );

    // SB();
    // SBL();

    // set_position( 1, 0, 90 );
    position_driver( 0.35, 2.0, 90 );

    navigate_to_pose( 1.5, 0.5, 90 );

}
