package dev.aaur1s.robots_mts.robot


suspend fun Robot.move(velocity: Float) {
    sendControlCommand(velocity, 0f)
}

suspend fun Robot.turn(velocity: Float) {
    sendControlCommand(0f, -velocity) // Inverted
}