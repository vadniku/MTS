package dev.aaur1s.geometry

import dev.aaur1s.robots_mts.math.geometry.Angle
import dev.aaur1s.robots_mts.math.geometry.Vector3
import dev.aaur1s.robots_mts.math.geometry.Vector3.Companion.toAxisVector
import kotlin.jvm.JvmInline
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Quaternion private constructor(private val data: FloatArray) {
    val w: Float get() = data[0]
    val x: Float get() = data[1]
    val y: Float get() = data[2]
    val z: Float get() = data[3]

    constructor(w: Number, x: Number = 0f, y: Number = 0f, z: Number = 0f) : this(floatArrayOf(w.toFloat(), x.toFloat(), y.toFloat(), z.toFloat()))

    inline operator fun plus(other: Number) = Quaternion(w + other.toFloat(), x, y, z)
    inline operator fun minus(other: Number) = Quaternion(w - other.toFloat(), x, y, z)
    inline operator fun plus(other: Quaternion) = Quaternion(w + other.w, x + other.x, y + other.y, z + other.z)
    inline operator fun minus(other: Quaternion) = Quaternion(w - other.w, x - other.x, y - other.y, z - other.z)
    inline operator fun times(scalar: Number) = scalar.toFloat().let { Quaternion(w * it, x * it, y * it, z * it) }
    inline operator fun div(scalar: Number) = scalar.toFloat().let { Quaternion(w / it, x / it, y / it, z / it) }

    inline operator fun times(other: Quaternion) = Quaternion(
        this.w * other.w - this.x * other.x - this.y * other.y - this.z * other.z,
        this.w * other.x + this.x * other.w + this.y * other.z - this.z * other.y,
        this.w * other.y - this.x * other.z + this.y * other.w + this.z * other.x,
        this.w * other.z + this.x * other.y - this.y * other.x + this.z * other.w,
    )

    inline operator fun div(other: Quaternion) = other.lengthSquared().let { Quaternion(
        (other.w * this.w + other.x * this.x + other.y * this.y + other.z * this.z) / it,
        (other.w * this.x - other.x * this.w - other.y * this.z + other.z * this.y) / it,
        (other.w * this.y + other.x * this.z - other.y * this.w - other.z * this.x) / it,
        (other.w * this.z - other.x * this.y + other.y * this.x - other.z * this.w) / it,
    ) }

    inline infix fun eq(other: Quaternion) = w == other.w && x == other.x && y == other.y && z == other.z
    inline operator fun get(index: Int) = when (index) {
        0 -> w; 1 -> x; 2 -> y; 3 -> z
        else -> throw IndexOutOfBoundsException("Quaternion has only 4 components")
    }

    inline fun rotatedYaw(yaw: Angle) = this * fromEuler(yaw, Angle.Zero, Angle.Zero)
    inline fun rotatedPitch(pitch: Angle) = this * fromEuler(Angle.Zero, pitch, Angle.Zero)
    inline fun rotatedRoll(roll: Angle) = this * fromEuler(Angle.Zero, Angle.Zero, roll)

    inline fun conjugate() = Quaternion(w, -x, -y, -z)
    inline fun reciprocal() = lengthSquared().let { Quaternion(w / it, -x / it, -y / it, -z / it) }
    inline fun length(): Float = sqrt(lengthSquared())
    inline fun lengthSquared(): Float = w * w + x * x + y * y + z * z
    inline fun normalized(): Quaternion {
        val len = length()
        require(len > 0) { "Cannot normalize a zero vector" }
        return this / len
    }

    override fun toString() = "Quaternion($w, $x, $y, $z)"

    companion object {
        val Zero = Quaternion(0)
        val One = Quaternion(1)
        val I = Quaternion(0, 1, 0, 0)
        val J = Quaternion(0, 0, 1, 0)
        val K = Quaternion(0, 0, 0, 1)

        inline operator fun Number.plus(other: Quaternion) = Quaternion(toFloat() + other.w, other.x, other.y, other.z)
        inline operator fun Number.minus(other: Quaternion) = Quaternion(toFloat() - other.w, -other.x, -other.y, -other.z)
        inline operator fun Number.times(other: Quaternion) = toFloat().let { Quaternion(it * other.w, it * other.x, it * other.y, it * other.z) }
        inline fun Vector3.rotated(quat: Quaternion) = (quat * Quaternion(0f, x, y, z) * quat.reciprocal()).toAxisVector()

        fun fromEuler(yaw: Angle, pitch: Angle, roll: Angle): Quaternion {
            val halfYaw = (yaw.radians / 2).toFloat()
            val halfPitch = (pitch.radians / 2).toFloat()
            val halfRoll = (roll.radians / 2).toFloat()
            val cy = cos(halfYaw)
            val sy = sin(halfYaw)
            val cp = cos(halfPitch)
            val sp = sin(halfPitch)
            val cr = cos(halfRoll)
            val sr = sin(halfRoll)
            return Quaternion(
                w = cy * cp * cr + sy * sp * sr,
                x = cy * sp * cr + sy * cp * sr,
                y = sy * cp * cr - cy * sp * sr,
                z = cy * cp * sr - sy * sp * cr
            )
        }
    }
}