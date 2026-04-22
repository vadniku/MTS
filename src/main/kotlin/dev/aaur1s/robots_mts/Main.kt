package dev.aaur1s.robots_mts

import dev.aaur1s.robots_mts.math.Grid
import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.robot.startTelemetryListener
import dev.aaur1s.robots_mts.utils.ImageWrapper
import kotlinx.coroutines.delay

// $env:TELEMETRY_PROTO="udp"
// webots "C:/Users/demid/OneDrive/Desktop/Task1/worlds/cobra_flex_demo.wbt"

const val TASK = 2

suspend fun main(args: Array<String>) {
    Robot.startTelemetryListener()
    while (!Robot.isDataInitialized) { delay(1) }

    if (TASK == 1) {
        Robot.startTask(0f, 15f)
    } else if (TASK == 2) {
        Robot.startTask(3.75f, 3.75f)
    }

    val map = ImageWrapper(display = true)
    while(!Robot.reachedGoal && Robot.running) {
        map.image = Robot.render()
        delay(5000)
    }
}
