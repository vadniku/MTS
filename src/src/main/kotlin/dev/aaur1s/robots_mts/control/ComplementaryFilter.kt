package control

class ComplementaryFilter(private val alpha: Double = 0.98) {
    fun filter(gyroRate: Double, accAngle: Double, dt: Double, prevAngle: Double): Double {
        return alpha * (prevAngle + gyroRate * dt) + (1 - alpha) * accAngle
    }

}