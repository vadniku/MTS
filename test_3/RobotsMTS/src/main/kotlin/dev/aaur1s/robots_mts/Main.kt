package dev.aaur1s.robots_mts

import dev.aaur1s.robots_mts.robot.Robot
import kotlinx.coroutines.delay

/* $env:TELEMETRY_PROTO="udp"
webots "./worlds/cobra_flex_demo.wbt" */

suspend fun main(args: Array<String>) {
    Robot.initialize()
    Robot.setGoalRelative(0.0f, 2f)

    // Or use absolute coordinates
    // Robot.setGoalAbsolute(5.0f, 3.0f)

    // Process data (this would be in your data reception loop)
    while (!Robot.reachedGoal) {
        delay(50)
    }
}