plugins {
    id("com.android.library")
}

android {
    namespace = "org.firstinspires.ftc.tecam"
    compileSdk = 33

    defaultConfig {
        minSdk = 24
        targetSdk = 33

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
        consumerProguardFiles("consumer-rules.pro")
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
            )
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_1_8
        targetCompatibility = JavaVersion.VERSION_1_8
    }
}

dependencies {
    implementation("org.firstinspires.ftc:RobotCore:12.0.0")
    implementation("org.firstinspires.ftc:RobotServer:12.0.0")
    implementation("org.firstinspires.ftc:Vision:12.0.0")
    implementation("org.firstinspires.ftc:FtcCommon:12.0.0")
    implementation("com.acmerobotics.dashboard:dashboard:0.4.16")
    implementation("androidx.appcompat:appcompat:1.2.0")

}
repositories {
    google()
    mavenCentral()
    maven { url = uri("https://maven.brott.dev/") }
    maven { url = uri("https://maven.jitpack.io") }
}

