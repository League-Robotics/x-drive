plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "org.jointheleague.xdrive"
    compileSdk = 34

    defaultConfig {
        applicationId = "org.jointheleague.xdrive"
        minSdk = 24          // Android 7: covers the Pixel 2 and older Moto G Plays
        targetSdk = 34
        versionCode = 1
        versionName = "0.1"
    }

    buildTypes {
        release { isMinifyEnabled = false }
    }
    compileOptions {
        isCoreLibraryDesugaringEnabled = true      // java.time etc. for the Anthropic SDK on Android 7
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions { jvmTarget = "17" }
    packaging {
        resources { excludes += setOf("META-INF/*.kotlin_module", "META-INF/versions/**", "META-INF/DEPENDENCIES",
                                      "META-INF/LICENSE*", "META-INF/NOTICE*", "META-INF/INDEX.LIST") }
    }
}

dependencies {
    // The phone's own line to Claude (PhoneBrain.kt), for when the robot's agent is not there.
    implementation("com.anthropic:anthropic-java:3.8.0")
    coreLibraryDesugaring("com.android.tools:desugar_jdk_libs:2.1.4")
}
