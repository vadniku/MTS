package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.utils.logError
import io.ktor.utils.io.core.isNotEmpty
import io.ktor.utils.io.core.readBytes
import kotlinx.io.Buffer
import kotlinx.io.readFloat
import kotlinx.io.readFloatLe
import kotlinx.io.readIntLe
import kotlinx.io.readString
import kotlin.math.cos
import kotlin.math.sin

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
        val odometryTh: Float,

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
        // N значений float32 — массив дистанций лидара (м). (8 meters max)
        val distances: List<Float>,
    ) {
        operator fun get(angle: Int): Float = distances[angle]
    }

    companion object {
        fun parse(buffer: Buffer): RobotData {
            val header = buffer.readBytes(4)

            val telemetry = TelemetryData(
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
            )

            val lidar = LidarData(
                List(buffer.readIntLe()) { buffer.readFloatLe() }
            )
            if(!buffer.exhausted()) {
                logError("Buffer not exhausted! ${buffer.readString()}")
            }

            return RobotData(telemetry, lidar)
        }
    }
}