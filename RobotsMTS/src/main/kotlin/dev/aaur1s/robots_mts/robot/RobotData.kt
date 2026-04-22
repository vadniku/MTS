package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.math.geometry.Angle
import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import io.ktor.utils.io.core.readBytes
import kotlinx.io.Buffer
import kotlinx.io.readFloat
import kotlinx.io.readFloatLe
import kotlinx.io.readIntLe
import kotlinx.io.readString
import kotlin.math.PI

const val LIDAR_FOV = 90 * PI / 180 // radians

data class RobotData(
    val telemetry: TelemetryData,
    val lidar: LidarData,
) {
    data class TelemetryData(
        // одометрия X (м)
        val odometryX: Float,

        // одометрия Y (м)
        val odometryY: Float,

        // угол робота (рад)
        val odometryTh: Angle,

        // скорость по X (м/с)
        val velocityX: Float,

        // скорость по Y (м/с)
        val velocityY: Float,

        // угловая скорость (рад/с)
        val velocityTh: Float,

        // угловая скорость по оси X (roll rate, рад/с)
        val angularVelocityX: Float,

        // угловая скорость по оси Y (pitch rate, рад/с)
        val angularVelocityY: Float,

        // угловая скорость по оси Z (yaw rate, рад/с)
        val angularVelocityZ: Float,
    )

    data class LidarData(
        val n: Int,
        // N значений float32 — массив дистанций лидара (м). (8 max)
        val distances: List<Float>,
    ) {
        val angleIncrement get() = ((2 * Math.PI) / n).radians

        operator fun get(angle: Int): Float = distances[angle]
    }

    companion object {
        fun parse(buffer: Buffer): RobotData {
            val header = buffer.readBytes(4)

            val telemetry = TelemetryData(
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe().radians,
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
            )

            val lidarN = buffer.readIntLe()

            val lidar = LidarData(
                lidarN,
                List(lidarN) { buffer.readFloatLe() }
            )

            return RobotData(telemetry, lidar)
        }
    }
}