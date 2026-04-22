package dev.aaur1s.robots_mts.robot

object Robot {
    const val IP = "127.0.0.1"
    const val CONTROL_PORT = 5555
    const val TELEMETRY_PORT = 5600
    
    var reachedGoal = false
    lateinit var data: RobotData
}