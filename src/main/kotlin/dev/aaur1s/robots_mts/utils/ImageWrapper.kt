package dev.aaur1s.robots_mts.utils

import java.awt.BorderLayout
import java.awt.image.BufferedImage
import java.io.File
import javax.imageio.ImageIO
import javax.swing.ImageIcon
import javax.swing.JFrame
import javax.swing.JLabel

class ImageWrapper {
    private val frame = JFrame("Image Display")

    var image: BufferedImage? = null
    set(img) {
        img?.let {
            frame.contentPane.removeAll()
            frame.contentPane.add(JLabel(ImageIcon(it)), BorderLayout.CENTER)
            frame.setSize(it.width, it.height)
        }
        field = img
    }

    constructor(image: BufferedImage? = null, display: Boolean = false) {
        this.image = image
        if (display) displayImage()
    }

    init {
        frame.defaultCloseOperation = JFrame.EXIT_ON_CLOSE
        frame.setLocationRelativeTo(null)
    }

    fun displayImage() {
        frame.isVisible = true
    }

    fun closeImage() {
        frame.isVisible = false
    }

    fun saveImage(path: String, formatName: String = "png") {
        image?.let {
            try {
                ImageIO.write(it, formatName, File(path))
            } catch (e: Exception) {
                logError("Error writing $formatName image to $path", e)
            }
        } ?: logWarn("Attempted to save null image")
    }
}



