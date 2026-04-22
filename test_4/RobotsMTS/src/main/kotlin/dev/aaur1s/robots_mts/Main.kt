package dev.aaur1s.robots_mts

import dev.aaur1s.robots_mts.math.Grid
import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.robot.startTelemetryListener
import dev.aaur1s.robots_mts.utils.ImageWrapper
import kotlinx.coroutines.delay


suspend fun main(args: Array<String>) {
    Robot.startTelemetryListener()
    val map = ImageWrapper(display = true)
    Robot.startTask(0f, -15f)
    while (!Robot.reachedGoal) {
        map.image = Grid.render()
        delay(5000)
    }
}
