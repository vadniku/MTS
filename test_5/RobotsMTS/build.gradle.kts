plugins {
    alias(libs.plugins.kotlinJvm)
    alias(libs.plugins.kotlinSerialization)
    application
}

group = "dev.aaur1s"
version = "2.0"

application.mainClass = "dev.aaur1s.robots_mts.MainKt"

kotlin {
    jvmToolchain(17)

    sourceSets.all {
        languageSettings {
            optIn("kotlinx.io.InternalIoApi")
        }
    }
}

repositories {
    mavenCentral()
}

dependencies {
    implementation(libs.kotlin.stdlib)
    implementation(libs.kotlin.reflect)
    implementation(libs.kotlinx.io)
    implementation(libs.kotlinx.coroutines)
    implementation(libs.kotlinx.serialization.json)
    implementation(libs.ktor.client.core)
    implementation(libs.ktor.client.engines.cio)
    implementation(libs.ktor.client.contentNegotiation)
    implementation(libs.ktor.serialization.kotlinx.json)
    implementation(libs.logback)
    implementation(files("C:/Webots/lib/controller/java/Controller.jar"))
}
application {
    mainClass.set("dev.aaur1s.robots_mts.MainKt")
}

tasks.named<JavaExec>("run") {
    systemProperty("java.library.path", "C:/Webots/lib/controller/java")

    environment("PATH", System.getenv("PATH") +
        ";C:/Webots/msys64/mingw64/bin" +
        ";C:/Webots/lib/controller")
}