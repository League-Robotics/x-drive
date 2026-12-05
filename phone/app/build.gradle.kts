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
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions { jvmTarget = "17" }
}
