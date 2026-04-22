package dev.aaur1s.robots_mts.math.geometry

import kotlin.jvm.JvmInline
import kotlin.math.round

@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Matrix4 private constructor(private val data: FloatArray) {
    // Data order: [ m11, m21, m31, m41, m12, m22, m32, m42, m13, m23, m33, m43, m14, m24, m34, m44 ]
    val m11: Float get() = data[0]
    val m21: Float get() = data[1]
    val m31: Float get() = data[2]
    val m41: Float get() = data[3]

    val m12: Float get() = data[4]
    val m22: Float get() = data[5]
    val m32: Float get() = data[6]
    val m42: Float get() = data[7]

    val m13: Float get() = data[8]
    val m23: Float get() = data[9]
    val m33: Float get() = data[10]
    val m43: Float get() = data[11]

    val m14: Float get() = data[12]
    val m24: Float get() = data[13]
    val m34: Float get() = data[14]
    val m44: Float get() = data[15]

    constructor(column1: Vector4, column2: Vector4, column3: Vector4, column4: Vector4) : this(floatArrayOf(
        column1.x, column2.x, column3.x, column4.x,
        column1.y, column2.y, column3.y, column4.y,
        column1.z, column2.z, column3.z, column4.z,
        column1.w, column2.w, column3.w, column4.w,
    ))

    constructor(
        m11: Float, m21: Float, m31: Float, m41: Float,
        m12: Float, m22: Float, m32: Float, m42: Float,
        m13: Float, m23: Float, m33: Float, m43: Float,
        m14: Float, m24: Float, m34: Float, m44: Float,
    ) : this(floatArrayOf(
        m11, m21, m31, m41,
        m12, m22, m32, m42,
        m13, m23, m33, m43,
        m14, m24, m34, m44,
    ))

    constructor(
        m11: Number, m21: Number, m31: Number, m41: Number,
        m12: Number, m22: Number, m32: Number, m42: Number,
        m13: Number, m23: Number, m33: Number, m43: Number,
        m14: Number, m24: Number, m34: Number, m44: Number,
    ) : this(floatArrayOf(
        m11.toFloat(), m21.toFloat(), m31.toFloat(), m41.toFloat(),
        m12.toFloat(), m22.toFloat(), m32.toFloat(), m42.toFloat(),
        m13.toFloat(), m23.toFloat(), m33.toFloat(), m43.toFloat(),
        m14.toFloat(), m24.toFloat(), m34.toFloat(), m44.toFloat(),
    ))

    inline operator fun plus(other: Matrix4) = Matrix4(
        m11 + other.m11, m21 + other.m21, m31 + other.m31, m41 + other.m41,
        m12 + other.m12, m22 + other.m22, m32 + other.m32, m42 + other.m42,
        m13 + other.m13, m23 + other.m23, m33 + other.m33, m43 + other.m43,
        m14 + other.m14, m24 + other.m24, m34 + other.m34, m44 + other.m44,
    )

    inline operator fun minus(other: Matrix4) = Matrix4(
        m11 - other.m11, m21 - other.m21, m31 - other.m31, m41 - other.m41,
        m12 - other.m12, m22 - other.m22, m32 - other.m32, m42 - other.m42,
        m13 - other.m13, m23 - other.m23, m33 - other.m33, m43 - other.m43,
        m14 - other.m14, m24 - other.m24, m34 - other.m34, m44 - other.m44,
    )

    inline operator fun times(scalar: Number) = scalar.toFloat().let {
        Matrix4(
            m11 * it, m21 * it, m31 * it, m41 * it,
            m12 * it, m22 * it, m32 * it, m42 * it,
            m13 * it, m23 * it, m33 * it, m43 * it,
            m14 * it, m24 * it, m34 * it, m44 * it,
        )
    }

    inline operator fun div(scalar: Number) = scalar.toFloat().let {
        Matrix4(
            m11 / it, m21 / it, m31 / it, m41 / it,
            m12 / it, m22 / it, m32 / it, m42 / it,
            m13 / it, m23 / it, m33 / it, m43 / it,
            m14 / it, m24 / it, m34 / it, m44 / it,
        )
    }

    inline operator fun times(other: Matrix4): Matrix4 {
        val r11 = m11 * other.m11 + m21 * other.m12 + m31 * other.m13 + m41 * other.m14
        val r12 = m12 * other.m11 + m22 * other.m12 + m32 * other.m13 + m42 * other.m14
        val r13 = m13 * other.m11 + m23 * other.m12 + m33 * other.m13 + m43 * other.m14
        val r14 = m14 * other.m11 + m24 * other.m12 + m34 * other.m13 + m44 * other.m14

        val r21 = m11 * other.m21 + m21 * other.m22 + m31 * other.m23 + m41 * other.m24
        val r22 = m12 * other.m21 + m22 * other.m22 + m32 * other.m23 + m42 * other.m24
        val r23 = m13 * other.m21 + m23 * other.m22 + m33 * other.m23 + m43 * other.m24
        val r24 = m14 * other.m21 + m24 * other.m22 + m34 * other.m23 + m44 * other.m24

        val r31 = m11 * other.m31 + m21 * other.m32 + m31 * other.m33 + m41 * other.m34
        val r32 = m12 * other.m31 + m22 * other.m32 + m32 * other.m33 + m42 * other.m34
        val r33 = m13 * other.m31 + m23 * other.m32 + m33 * other.m33 + m43 * other.m34
        val r34 = m14 * other.m31 + m24 * other.m32 + m34 * other.m33 + m44 * other.m34

        val r41 = m11 * other.m41 + m21 * other.m42 + m31 * other.m43 + m41 * other.m44
        val r42 = m12 * other.m41 + m22 * other.m42 + m32 * other.m43 + m42 * other.m44
        val r43 = m13 * other.m41 + m23 * other.m42 + m33 * other.m43 + m43 * other.m44
        val r44 = m14 * other.m41 + m24 * other.m42 + m34 * other.m43 + m44 * other.m44

        return Matrix4(
            r11, r21, r31, r41,
            r12, r22, r32, r42,
            r13, r23, r33, r43,
            r14, r24, r34, r44
        )
    }

    inline operator fun times(vector: Vector4) = Vector4(
        m11 * vector.x + m21 * vector.y + m31 * vector.z + m41 * vector.w,
        m12 * vector.x + m22 * vector.y + m32 * vector.z + m42 * vector.w,
        m13 * vector.x + m23 * vector.y + m33 * vector.z + m43 * vector.w,
        m14 * vector.x + m24 * vector.y + m34 * vector.z + m44 * vector.w,
    )

    inline fun transposed() = Matrix4(
        m11, m12, m13, m14,
        m21, m22, m23, m24,
        m31, m32, m33, m34,
        m41, m42, m43, m44,
    )

    inline fun approximatedToInts() = Matrix4(
        round(m11), round(m21), round(m31), round(m41),
        round(m12), round(m22), round(m32), round(m42),
        round(m13), round(m23), round(m33), round(m43),
        round(m14), round(m24), round(m34), round(m44),
    )

    inline val determinant: Float inline get() {
        val subFactor1 = m33 * m44 - m34 * m43
        val subFactor2 = m32 * m44 - m34 * m42
        val subFactor3 = m32 * m43 - m33 * m42
        val subFactor4 = m31 * m44 - m34 * m41
        val subFactor5 = m31 * m43 - m33 * m41
        val subFactor6 = m31 * m42 - m32 * m41
        return m11 * (m22 * subFactor1 - m23 * subFactor2 + m24 * subFactor3) -
               m12 * (m21 * subFactor1 - m23 * subFactor4 + m24 * subFactor5) +
               m13 * (m21 * subFactor2 - m22 * subFactor4 + m24 * subFactor6) -
               m14 * (m21 * subFactor3 - m22 * subFactor5 + m23 * subFactor6)
    }

    inline val isIdentity: Boolean inline get() = (this - Identity).approximatedToInts() eq Zero

    inline val isInvertible: Boolean inline get() = determinant != 0f

    inline fun inverted(): Matrix4? {
        val inv0 =  m22 * (m33 * m44 - m34 * m43) - m23 * (m32 * m44 - m34 * m42) + m24 * (m32 * m43 - m33 * m42)
        val inv1 = -m12 * (m33 * m44 - m34 * m43) + m13 * (m32 * m44 - m34 * m42) - m14 * (m32 * m43 - m33 * m42)
        val inv2 =  m42 * (m13 * m24 - m14 * m23) - m43 * (m12 * m24 - m14 * m22) + m44 * (m12 * m23 - m13 * m22)
        val inv3 = -m32 * (m13 * m24 - m14 * m23) + m33 * (m12 * m24 - m14 * m22) - m34 * (m12 * m23 - m13 * m22)

        val inv4 = -m21 * (m33 * m44 - m34 * m43) + m23 * (m31 * m44 - m34 * m41) - m24 * (m31 * m43 - m33 * m41)
        val inv5 =  m11 * (m33 * m44 - m34 * m43) - m13 * (m31 * m44 - m34 * m41) + m14 * (m31 * m43 - m33 * m41)
        val inv6 = -m41 * (m13 * m24 - m14 * m23) + m43 * (m11 * m24 - m14 * m21) - m44 * (m11 * m23 - m13 * m21)
        val inv7 =  m31 * (m13 * m24 - m14 * m23) - m33 * (m11 * m24 - m14 * m21) + m34 * (m11 * m23 - m13 * m21)

        val inv8 =  m21 * (m32 * m44 - m34 * m42) - m22 * (m31 * m44 - m34 * m41) + m24 * (m31 * m42 - m32 * m41)
        val inv9 = -m11 * (m32 * m44 - m34 * m42) + m12 * (m31 * m44 - m34 * m41) - m14 * (m31 * m42 - m32 * m41)
        val inv10 =  m41 * (m12 * m24 - m14 * m22) - m42 * (m11 * m24 - m14 * m21) + m44 * (m11 * m22 - m12 * m21)
        val inv11 = -m31 * (m12 * m24 - m14 * m22) + m32 * (m11 * m24 - m14 * m21) - m34 * (m11 * m22 - m12 * m21)

        val inv12 = -m21 * (m32 * m43 - m33 * m42) + m22 * (m31 * m43 - m33 * m41) - m23 * (m31 * m42 - m32 * m41)
        val inv13 =  m11 * (m32 * m43 - m33 * m42) - m12 * (m31 * m43 - m33 * m41) + m13 * (m31 * m42 - m32 * m41)
        val inv14 = -m41 * (m12 * m23 - m13 * m22) + m42 * (m11 * m23 - m13 * m21) - m43 * (m11 * m22 - m12 * m21)
        val inv15 =  m31 * (m12 * m23 - m13 * m22) - m32 * (m11 * m23 - m13 * m21) + m33 * (m11 * m22 - m12 * m21)

        val det = m11 * inv0 + m12 * inv4 + m13 * inv8 + m14 * inv12
        if (det == 0f) return null
        val invDet = 1f / det

        return Matrix4(
            inv0 * invDet, inv4 * invDet, inv8 * invDet, inv12 * invDet,
            inv1 * invDet, inv5 * invDet, inv9 * invDet, inv13 * invDet,
            inv2 * invDet, inv6 * invDet, inv10 * invDet, inv14 * invDet,
            inv3 * invDet, inv7 * invDet, inv11 * invDet, inv15 * invDet
        )
    }

    inline infix fun eq(other: Matrix4) =
        m11 == other.m11 && m21 == other.m21 && m31 == other.m31 && m41 == other.m41 &&
        m12 == other.m12 && m22 == other.m22 && m32 == other.m32 && m42 == other.m42 &&
        m13 == other.m13 && m23 == other.m23 && m33 == other.m33 && m43 == other.m43 &&
        m14 == other.m14 && m24 == other.m24 && m34 == other.m34 && m44 == other.m44

    inline operator fun get(index: Int) = when (index) {
        0 -> Vector4(m11, m12, m13, m14)
        1 -> Vector4(m21, m22, m23, m24)
        2 -> Vector4(m31, m32, m33, m34)
        3 -> Vector4(m41, m42, m43, m44)
        else -> throw IndexOutOfBoundsException("Matrix4 has only 4 columns")
    }

    override fun toString(): String = "Matrix4[\n\t$m11\t$m21\t$m31\t$m41\n\t$m12\t$m22\t$m32\t$m42\n\t$m13\t$m23\t$m33\t$m43\n\t$m14\t$m24\t$m34\t$m44\n]"

    companion object {
        val Zero = Matrix4(
            0f, 0f, 0f, 0f,
            0f, 0f, 0f, 0f,
            0f, 0f, 0f, 0f,
            0f, 0f, 0f, 0f,
        )
        val Identity = Matrix4(
            1f, 0f, 0f, 0f,
            0f, 1f, 0f, 0f,
            0f, 0f, 1f, 0f,
            0f, 0f, 0f, 1f,
        )
    }
}