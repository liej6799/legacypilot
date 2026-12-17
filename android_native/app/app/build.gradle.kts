import java.net.URI
import java.security.MessageDigest

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "com.legacypilot.nativeapp"
    compileSdk = 34
    ndkVersion = "28.2.13676358"

    defaultConfig {
        applicationId = "com.legacypilot.nativeapp"
        minSdk = 30
        targetSdk = 34
        versionCode = 1
        versionName = "1.0.0"

        ndk {
            abiFilters += listOf("arm64-v8a")
        }

        externalNativeBuild {
            cmake {
                arguments += listOf(
                    "-DANDROID_STL=c++_shared",
                    "-DCMAKE_BUILD_TYPE=Release"
                )
            }
        }
    }

    externalNativeBuild {
        cmake {
            path = file("../../cpp/android/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    androidResources {
        // Keep supercombo.thneed uncompressed in APK for instant mmap via AAssetManager
        noCompress += listOf("thneed", "onnx")
    }

    packaging {
        jniLibs {
            useLegacyPackaging = false
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }
}

dependencies {
    implementation("org.apache.commons:commons-compress:1.28.0")
}

val driverModelAssets = layout.buildDirectory.dir("generated/driverModelAssets")
val driverModel = driverModelAssets.map { it.file("dmonitoring_model.onnx") }
val prepareDriverModel by tasks.registering {
    val modelUrl = "https://media.githubusercontent.com/media/commaai/openpilot/v0.8.14/selfdrive/modeld/models/dmonitoring_model.onnx"
    val modelSha256 = "00731ebd06fcff7e5837607b91bc56cad3bed5d7ee89052c911c981e8f665308"
    inputs.property("modelUrl", modelUrl)
    inputs.property("modelSha256", modelSha256)
    outputs.file(driverModel)
    doLast {
        val output = driverModel.get().asFile
        val localModel = rootProject.file("../../selfdrive/hybrid_modeld/models/dmonitoring_model.onnx")
        val model = if (localModel.length() == 3679940L) {
            localModel.readBytes()
        } else {
            URI(modelUrl).toURL().openConnection().apply {
                connectTimeout = 15000
                readTimeout = 30000
            }.getInputStream().use { it.readBytes() }
        }
        val sha256 = MessageDigest.getInstance("SHA-256").digest(model).joinToString("") { "%02x".format(it) }
        check(sha256 == modelSha256) { "Driver monitoring model SHA-256 mismatch" }
        output.parentFile.mkdirs()
        output.writeBytes(model)
    }
}
android.sourceSets.getByName("main").assets.srcDir(driverModelAssets)
tasks.named("preBuild") { dependsOn(prepareDriverModel) }
