package dev.aaur1s.robots_mts.utils

import dev.aaur1s.robots_mts.math.geometry.Angle
import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import kotlin.math.PI

fun normalizeToPI(angle: Angle): Angle {
    var ang = angle
    while (ang >= PI.radians) ang -= (2 * PI).radians
    while (ang <= -PI.radians) ang += (2 * PI).radians
    return ang
}